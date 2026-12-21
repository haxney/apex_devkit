"""Bring up a new payload board: flash it, check its APEX connector against the
host emulator, run the conformance walk, and leave its flight log empty.

Plug in the new NUCLEO-H533RE (ST-Link USB) beside the host emulator, wire
its APEX connector to the host's, then:

    bazel run //reference_device/tools:apex_bringup

Steps (each prints PASS / FAIL / WARN / SKIP; a summary closes the run):

  1. flash      the reference-device firmware over the ROM bootloader; it
                asks you to jumper BOOT0 (CN7 pin 5 to pin 7) and press
                RESET, then to remove the jumper and press RESET again.
                Skipped when the board already runs this build: its `fwcrc`
                CRC of program flash matches the image's (--force-flash
                flashes anyway)
  2. board      the firmware answers on the VCP as an H533 reference device
                (rebooted, so every run starts from a fresh device state)
  3. uart       the APEX link comes up (host TX -> device RX and back); if
                not, says which direction is silent and whether TX/RX are
                reversed
  4. pins       the host drives connector Pin 3 and Pin 4 one at a time and
                together; the device must read each level (open, stuck,
                crossed and shorted lines are named)
  5. analog     the host's motor-current DAC at two levels; the device's ADC
                must read them
  6. walk       the host emulator's conformance walk (example_conformance)
                against the board, end to end
  7. flight log the walk was recorded: dumped, CRC-checked and decoded
  8. erase      the flight log is erased and recording paused until the next
                power-up, so the board ships empty (only when nothing failed)

Options: --no-flash (never flash), --force-flash (flash even when this
build is already on the board), --skip pins,analog,walk (lines
this board does not have), --port / --host-port (if ports are not found).

Exit status: 0 nothing failed, 1 a check failed, 2 usage / no boards.
"""

from __future__ import annotations

import argparse
import os
import re
import sys
import time
import zlib
from typing import List, Optional, Tuple

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import flight_log as fl  # noqa: E402
import serial_link  # noqa: E402  (//host_emulator/tools)
import stm32_uart_flash as uf  # noqa: E402

serial = serial_link.serial

LINK_S = 20.0          # the link must come up within this after boot
SWAP_TRY_S = 12.0      # ... and with TX/RX swapped, when diagnosing
PIN_SETTLE_S = 0.15
PIN_WAIT_S = 1.0       # a level must show within this
AOUT_LEVELS_MV = (500, 2000)
AOUT_TOL_MV = 80       # or AOUT_TOL_FRAC, whichever is larger
AOUT_TOL_FRAC = 0.06
WALK = "example_conformance"

PASS, FAIL, WARN, SKIP = "PASS", "FAIL", "WARN", "SKIP"


# ---------------------------------------------------------------------------
# REPL access
# ---------------------------------------------------------------------------

class Repl:
    """One board's REPL on its ST-Link VCP (115200 8N1)."""

    def __init__(self, port: str):
        self.port = port
        self.s = serial.Serial(port, 115200, timeout=0.05, write_timeout=1.0)

    def close(self) -> None:
        self.s.close()

    def raw(self, seconds: float) -> bytes:
        out = b""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            out += self.s.read(4096)
        return out

    def cmd(self, line: str, until: Optional[str] = None, timeout: float = 1.5, quiet: float = 0.25) -> str:
        """Send `line`; return what came back. Stops at the `until` regex, or
        after `quiet` s of silence once something arrived, or at `timeout`."""
        self.s.reset_input_buffer()
        self.s.write(line.encode() + b"\r")
        buf = b""
        end = time.monotonic() + timeout
        last = time.monotonic()
        while time.monotonic() < end:
            chunk = self.s.read(4096)
            now = time.monotonic()
            if chunk:
                buf += chunk
                last = now
                if until and re.search(until, buf.decode("ascii", "replace")):
                    break
            elif buf and not until and now - last > quiet and buf.rstrip().endswith(b">"):
                break
        return buf.decode("ascii", "replace").replace("\r", "")


def device_status(dev: Repl) -> dict:
    out = dev.cmd("status", until=r"flog:.*\n", timeout=2.0)
    st = {"raw": out}
    m = re.search(r"device: board=(\S+) link=(\S+)", out)
    if m:
        st["board"], st["link"] = m.group(1), m.group(2)
    m = re.search(r"pin3=(\d) pin4=(\d)\s+motor-current=(\d+) mV \(adc (\w+)\)", out)
    if m:
        st["pin3"], st["pin4"], st["mv"], st["adc"] = int(m.group(1)), int(m.group(2)), int(m.group(3)), m.group(4)
    return st


def device_diag(dev: Repl) -> dict:
    out = dev.cmd("diag", until=r"\[diag\].*\n", timeout=1.5)
    m = re.search(r"apex_rx=(\d+) rx_err=(\d+) apex_tx=(\d+)", out)
    return {"rx": int(m.group(1)), "rx_err": int(m.group(2)), "tx": int(m.group(3))} if m else {}


# ---------------------------------------------------------------------------
# Diagnosis (pure: tested in test_apex_bringup.py)
# ---------------------------------------------------------------------------

def diagnose_pins(vectors, seen) -> List[str]:
    """What is wrong with Pin 3 / Pin 4, from the (pin3, pin4) levels the host
    drove and the device read for each; [] if both follow."""
    problems = []
    for k, name, other in ((0, "Pin 3", "Pin 4"), (1, "Pin 4", "Pin 3")):
        got = [s[k] for s in seen]
        want = [v[k] for v in vectors]
        if got == want:
            continue
        if got == [v[1 - k] for v in vectors]:
            problems.append(f"{name} reads what the host drives on {other} (Pin 3 / Pin 4 crossed)")
        elif got == [v[0] | v[1] for v in vectors]:
            problems.append(f"{name} goes high with either pin ({name} shorted to {other})")
        elif not any(got):
            problems.append(f"{name} always reads 0 (open: wire or joint missing)")
        elif all(got):
            problems.append(f"{name} always reads 1 (stuck high: shorted to 3V3?)")
        else:
            problems.append(f"{name} reads {got} for host levels {want}")
    return problems


def diagnose_analog(reads) -> Tuple[str, str]:
    """(verdict, text) from [(host mV, device mV), ...]."""
    text = ", ".join(f"host {mv} mV -> device {got} mV" for mv, got in reads)
    bad = [(mv, got) for mv, got in reads if abs(got - mv) > max(AOUT_TOL_MV, AOUT_TOL_FRAC * mv)]
    if not bad:
        return PASS, text
    if all(got < 100 for _, got in reads):
        return FAIL, f"{text}: reads ~0, the motor-current wire is open"
    if max(got for _, got in reads) - min(got for _, got in reads) < 100:
        return FAIL, (f"{text}: the same whatever the host sets, so the input floats: the "
                      "motor-current wire does not join the host's DAC pin to the device's "
                      "ADC pin (H533: host D13 -> device A2; G071: host A2 -> device A2)")
    return FAIL, f"{text}: does not track the host (bad joint, or wired to the wrong pin)"


def flash_verdict(image: bytes, reply: str) -> Tuple[bool, str]:
    """Is `image` already the board's firmware? `reply` is what the board's
    REPL answered to `fwcrc <len(image)>` ("" if nothing). Anything but a
    matching CRC means flash: no answer, the ROM bootloader, firmware older
    than the command, or another build."""
    want = zlib.crc32(image) & 0xFFFFFFFF
    m = re.search(r"#FWCRC len=(\d+) crc=([0-9a-fA-F]{8})", reply)
    if m and int(m.group(1)) == len(image):
        got = int(m.group(2), 16)
        if got == want:
            return True, f"already runs this build (CRC-32 {want:08x} over {len(image)} bytes)"
        return False, f"runs another build (CRC-32 {got:08x}, image {want:08x})"
    if "unknown command 'fwcrc'" in reply:
        return False, "runs older firmware (no `fwcrc` command)"
    if "apex>" in reply or "??" in reply:
        return False, "its firmware did not report a flash CRC"
    return False, "no answer from a reference-device REPL"


def diagnose_host_dac(board: Optional[str], aout_line: str) -> Tuple[Optional[str], str]:
    """Whether the host emulator's motor-current DAC reaches a header pin.

    (None, where) when it does, (FAIL, why) when it cannot. `board` is the tag
    from the host's `#MON ... board=` line, `aout_line` its `status` aout line.
    The NUCLEO-H533RE routes PA4 (DAC1_OUT1) to no header, so an H533 host must
    run firmware that drives DAC1_OUT2 on PA5 (Arduino D13); older H533 host
    firmware says "PA4 DAC" and puts nothing on any pin.
    """
    if "PA5/D13" in aout_line:
        return None, "host D13"
    if board == "H533":
        return FAIL, ("the host emulator's firmware is out of date: it drives motor current on "
                      "PA4, which is on no header of the H533 board, so the payload cannot see it "
                      "(not a payload fault). Flash //host_emulator:host_emulator_h533_bin to the "
                      "host, wire host D13 -> payload A2, and rerun (or --skip analog)")
    if board in ("G071", "G491"):
        return None, "host A2 (PA4)"
    return None, "the host's DAC pin"


# ---------------------------------------------------------------------------
# The run
# ---------------------------------------------------------------------------

class Bringup:
    def __init__(self, args):
        self.args = args
        self.results: List[Tuple[str, str, str]] = []
        self.dev: Optional[Repl] = None
        self.host: Optional[Repl] = None

    def report(self, step: str, verdict: str, text: str) -> None:
        self.results.append((step, verdict, text))
        print(f"[{verdict}] {step}: {text}", flush=True)

    def failed(self) -> bool:
        return any(v == FAIL for _, v, _ in self.results)

    def host_cmd(self, line: str, expect: str) -> bool:
        """A host REPL command, confirmed by its reply; resent if a byte was
        lost on the way (the host's VCP occasionally drops one)."""
        for _ in range(3):
            if re.search(expect, self.host.cmd(line, until=expect, timeout=1.0)):
                return True
        return False

    def ask(self, prompt: str) -> None:
        if self.args.yes:
            return
        try:
            input(f"\n>>> {prompt}\n    press Enter when done (Ctrl-C to stop) ")
        except EOFError:
            pass

    # -- ports ---------------------------------------------------------------

    def find_ports(self) -> Tuple[str, str]:
        cands = serial_link.candidate_ports()
        roles = {c: serial_link.probe_role(c) for c in cands}
        hosts = [c for c in cands if roles.get(c) == "host"]
        host = self.args.host_port or (hosts[0] if len(hosts) == 1 else None)
        if host is None:
            raise SystemExit(self._port_help("could not tell which port is the host emulator", roles))
        others = [c for c in cands if c != host]
        if self.args.port:
            payload = self.args.port
        elif len(others) == 1:
            payload = others[0]
        else:
            raise SystemExit(self._port_help("expected exactly one other ST-Link (the new board)", roles))
        sn = {}
        if serial_link.list_ports is not None:
            sn = {p.device: p.serial_number for p in serial_link.list_ports.comports()}
        print(f"host emulator: {host}  (ST-Link {sn.get(host) or '?'})")
        print(f"new board:     {payload}  (ST-Link {sn.get(payload) or '?'}, "
              f"answers as {roles.get(payload) or 'nothing yet'})", flush=True)
        return host, payload

    @staticmethod
    def _port_help(why: str, roles: dict) -> str:
        lines = [f"{why}; pass --port (new board) and/or --host-port. ST-Link ports:"]
        lines += [f"  {c}  ({r or 'no answer'})" for c, r in roles.items()] or ["  (none found)"]
        return "\n".join(lines)

    # -- 1. flash -----------------------------------------------------------

    def flash(self, port: str) -> bool:
        if self.args.no_flash:
            self.report("flash", SKIP, "--no-flash")
            return True
        image_path = self.args.image or uf.default_image()
        if not image_path:
            self.report("flash", FAIL, "no firmware image (build //reference_device:reference_device_h533_bin)")
            return False
        image = open(image_path, "rb").read()
        if self.args.force_flash:
            print("    --force-flash: flashing without checking the board's build", flush=True)
        else:
            same, why = flash_verdict(image, self.probe_fwcrc(port, len(image)))
            print(f"    the board {why}", flush=True)
            if same:
                self.report("flash", SKIP, why)
                return True
        self.ask("Put the BOOT0 jumper on the NEW board (CN7 pin 5 to CN7 pin 7), then press its RESET.")
        for attempt in range(3):
            try:
                uf.flash_image(port, image, say=lambda t: print(f"    {t}", flush=True))
                break
            except (uf.BootloaderError, OSError) as e:
                print(f"    {e}", flush=True)
                if attempt == 2 or self.args.yes:
                    self.report("flash", FAIL, str(e))
                    return False
                self.ask("Check the jumper is seated on CN7 pins 5 and 7, then press RESET again.")
        self.report("flash", PASS, f"{len(image)} bytes written and read back")
        self.ask("Remove the BOOT0 jumper, then press RESET.")
        return True

    def probe_fwcrc(self, port: str, length: int) -> str:
        """The board's answer to `fwcrc <length>`, or "" when its port cannot
        be opened; a board in the bootloader or unflashed answers nothing."""
        try:
            dev = Repl(port)
        except (OSError, serial.SerialException) as e:
            print(f"    cannot open {port}: {e}", flush=True)
            return ""
        try:
            dev.cmd("", until=r"apex>", timeout=1.0)  # flush a half-typed line
            out = ""
            for _ in range(2):  # resent if a byte was lost on the way
                out = dev.cmd(f"fwcrc {length}", until=r"#FWCRC[^\n]*\n|\?\?[^\n]*\n", timeout=1.5)
                if "#FWCRC" in out or "??" in out:
                    break
            return out
        finally:
            dev.close()

    # -- 2. board ------------------------------------------------------------

    def open_device(self, port: str) -> bool:
        for attempt in range(3):
            self.dev = Repl(port)
            out = b""
            end = time.monotonic() + 5.0  # it may still be booting
            while time.monotonic() < end and b"apex>" not in out:
                out += self.dev.cmd("", until=r"apex>", timeout=0.7).encode("ascii", "replace")
            if b"apex>" in out:
                break
            self.dev.close()
            self.dev = None
            hint = ("it answers like the ROM bootloader (0x1f): BOOT0 is still high"
                    if b"\x1f" in out else "no answer from its REPL")
            if attempt == 2 or self.args.yes:
                self.report("board", FAIL, hint)
                return False
            self.ask(f"The board is not running the firmware ({hint}). "
                     "Remove the BOOT0 jumper and press RESET.")
        # A fresh start: an earlier run's walk leaves the device EXHAUSTED
        # (its activations used up), which would fail this one's.
        out = self.dev.cmd("reboot", until=r"Type 'help'[^\n]*\n", timeout=6.0)
        if "Type 'help'" not in out:
            self.report("board", FAIL, f"no banner after `reboot`: {out.strip()[-160:]!r}")
            return False
        self.dev.raw(0.5)
        self.dev.cmd("mon off")
        st = device_status(self.dev)
        if st.get("board") != "H533":
            self.report("board", FAIL, f"not an H533 reference device: {st['raw'].strip()[-200:]!r}")
            return False
        self.report("board", PASS, "reference-device firmware answers (board=H533)")
        return True

    # -- 3. uart -------------------------------------------------------------

    def wait_link(self, seconds: float) -> bool:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if device_status(self.dev).get("link") == "CONNECTED":
                return True
            time.sleep(1.0)
        return False

    def uart(self) -> bool:
        self.dev.cmd("uart swap off")
        if self.wait_link(LINK_S):
            self.report("uart", PASS, "APEX link CONNECTED (both directions)")
            return True
        d = device_diag(self.dev)
        print(f"    no link in {LINK_S:.0f} s; device diag: {d or 'unreadable'}", flush=True)
        self.dev.cmd("uart swap on")
        swapped = self.wait_link(SWAP_TRY_S)
        self.dev.cmd("uart swap off")
        if swapped:
            why = ("TX and RX are reversed: the link works only with the device's TX/RX swapped. "
                   "This rig's cable is a crossover (device D1 -> host D0, device D0 <- host D1): "
                   "swap the two UART wires on this board")
        elif d.get("rx", 0) == 0:
            why = ("the device hears nothing (apex_rx=0): check host D1 (TX) -> device D0 (RX), "
                   "the ground wire, and that the host emulator is running")
        elif d.get("rx_err", 0) > d.get("rx", 0) // 2:
            why = f"the device hears mostly errors (apex_rx={d['rx']} rx_err={d['rx_err']}): noisy or bad joint on D0"
        else:
            why = (f"the device hears the host (apex_rx={d['rx']}) but the host never discovers it: "
                   "check device D1 (TX) -> host D0 (RX)")
        self.report("uart", FAIL, why)
        return False

    # -- 4. pins -------------------------------------------------------------

    def pins(self) -> None:
        if "pins" in self.args.skip:
            self.report("pins", SKIP, "--skip pins")
            return
        self.host.cmd("mon off")
        seen = []
        vectors = [(1, 0), (0, 1), (1, 1), (0, 0)]
        for a, b in vectors:
            if not (self.host_cmd(f"gpio 3 {a}", rf"Pin3={a} \(manual\)")
                    and self.host_cmd(f"gpio 4 {b}", rf"Pin4={b} \(manual\)")):
                self.report("pins", FAIL, "the host emulator did not take its `gpio` commands")
                self.host.cmd("reset")
                return
            got = None
            end = time.monotonic() + PIN_WAIT_S
            while True:  # read until it matches, or the time is up
                time.sleep(PIN_SETTLE_S)
                st = device_status(self.dev)
                if "pin3" in st:
                    got = (st["pin3"], st["pin4"])
                if got == (a, b) or time.monotonic() > end:
                    break
            if got is None:
                self.report("pins", FAIL, "could not read the device's pins from `status`")
                self.host.cmd("reset")
                return
            seen.append(got)
        self.host.cmd("reset")  # back to STANDBY: manual pin drive released
        problems = diagnose_pins(vectors, seen)
        if not problems:
            self.report("pins", PASS, "Pin 3 and Pin 4 each read back high and low, independently")
        else:
            self.report("pins", FAIL, "; ".join(problems))

    # -- 5. analog -----------------------------------------------------------

    def analog(self) -> None:
        if "analog" in self.args.skip:
            self.report("analog", SKIP, "--skip analog")
            return
        mon = self.host.cmd("mon off", until=r"#MON[^\n]*\n", timeout=1.0)
        board = re.search(r"board=(\w+)", mon)
        st = self.host.cmd("status", until=r"aout:[^\n]*\n", timeout=1.5)
        aout_line = next((l for l in st.splitlines() if l.startswith("aout:")), "")
        verdict, why = diagnose_host_dac(board.group(1) if board else None, aout_line)
        if verdict:
            self.report("analog", verdict, why)
            return
        print(f"    motor current from {why} to the payload's A2", flush=True)
        reads = []
        for mv in AOUT_LEVELS_MV:
            if not self.host_cmd(f"aout {mv}", rf"aout={mv}mV"):
                self.report("analog", FAIL, "the host emulator did not take its `aout` command")
                self.host.cmd("aout auto")
                return
            time.sleep(0.4)
            st = device_status(self.dev)
            if st.get("adc") != "ok":
                self.host.cmd("aout auto")
                self.report("analog", FAIL, f"the device's ADC is not reading ({st.get('adc', 'no status')})")
                return
            reads.append((mv, st["mv"]))
        self.host.cmd("aout auto")
        verdict, text = diagnose_analog(reads)
        self.report("analog", verdict, text)

    # -- 6. walk -------------------------------------------------------------

    def walk(self, host_port: str) -> None:
        if "walk" in self.args.skip:
            self.report("walk", SKIP, "--skip walk")
            return
        import apex_walk_cli  # //host_emulator/tools:apex_walk_cli_lib
        self.host.close()
        self.host = None
        os.makedirs(self.args.out_dir, exist_ok=True)
        rc = 1
        for attempt in range(1, self.args.walk_tries + 1):
            report = os.path.join(self.args.out_dir, f"bringup_walk_{time.strftime('%Y%m%d-%H%M%S')}.txt")
            print(f"    conformance walk ({WALK}), attempt {attempt} of {self.args.walk_tries}; "
                  "about a minute", flush=True)
            rc = apex_walk_cli.main([WALK, "--port", host_port, "-q", "--report", report,
                                     "--log-dir", self.args.out_dir])
            if rc == 0:
                break
        if rc == 0:
            self.report("walk", PASS if attempt == 1 else WARN,
                        f"{WALK} PASSED" + ("" if attempt == 1 else f" on attempt {attempt} (the first failed)")
                        + f"; report {report}")
        else:
            self.report("walk", FAIL, f"{WALK} did not pass; report {report}")

    # -- 7./8. flight log ----------------------------------------------------

    def flight_log(self) -> bool:
        out = self.dev.cmd("flog", until=r"sessions=\d+", timeout=2.0)
        if "recording" not in out:
            self.report("flight log", FAIL, f"not recording: {out.strip().splitlines()[-1:] or out!r}")
            return False
        self.dev.cmd("flog off")  # nothing new while it is read and erased
        self.dev.s.reset_input_buffer()
        self.dev.s.write(b"flog dump\r")
        rows, buf = [], b""
        last = time.monotonic()
        while time.monotonic() - last < 5.0:
            chunk = self.dev.s.read(4096)
            if not chunk:
                continue
            last = time.monotonic()
            buf += chunk
            *lines, buf = buf.split(b"\n")
            rows += [ln.decode("ascii", "replace").strip() for ln in lines]
            if any(r.startswith("#FLOG end") for r in rows[-3:]):
                break
        try:
            data, bad = fl.parse_dump(rows)
        except fl.DumpError as e:
            self.report("flight log", FAIL, f"dump rejected: {e}")
            return False
        sessions = fl.decode(data, bad)
        if not sessions or not sessions[-1].frames:
            self.report("flight log", FAIL, f"{len(data)} bytes read back but no session with frames")
            return False
        s = sessions[-1]
        self.report("flight log", PASS, f"{len(data)} bytes read back (CRC ok); session {s.seq}: "
                                        f"{len(s.frames)} frames over {s.duration_ms / 1000:.0f} s")
        return True

    def erase(self) -> None:
        if self.failed():
            self.report("erase", SKIP, "a check failed: the log is kept for a look "
                                       "(`flog erase` on the board's REPL empties it)")
            self.dev.cmd("flog on")
            return
        self.dev.cmd("flog off")
        out = self.dev.cmd("flog erase", until=r"ok: flight log empty|\?\?", timeout=15.0)
        st = self.dev.cmd("flog", until=r"sessions=\d+", timeout=2.0)
        if "ok: flight log empty" in out and "used=0/" in st:
            self.report("erase", PASS, "flight log empty; recording resumes at the next power-up")
        else:
            self.report("erase", FAIL, f"{out.strip()[-120:]!r} / {st.strip()[-120:]!r}")

    # -- all -----------------------------------------------------------------

    def run(self) -> int:
        host_port, port = self.find_ports()
        try:
            if not self.flash(port) or not self.open_device(port):
                return self.summary()
            self.host = Repl(host_port)
            link = self.uart()
            self.pins()
            self.analog()
            if link:
                self.walk(host_port)
                self.flight_log()
            else:
                for step in ("walk", "flight log"):
                    self.report(step, SKIP, "no APEX link")
            self.erase()
        except KeyboardInterrupt:
            print("\nstopped", flush=True)
            if self.dev:
                self.dev.cmd("flog on")
        finally:
            if self.host:
                self.host.cmd("reset")
                self.host.close()
            if self.dev:
                self.dev.close()
        return self.summary()

    def summary(self) -> int:
        print("\n=== bring-up summary ===")
        for step, verdict, text in self.results:
            print(f"  {verdict:4}  {step:<10}  {text}")
        verdict = "FAILED" if self.failed() else "PASSED"
        print(f"bring-up {verdict}", flush=True)
        return 1 if self.failed() else 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--port", help="the new board's ST-Link VCP (default: the one that is not the host)")
    ap.add_argument("--host-port", help="the host emulator's VCP (default: the one answering as host)")
    ap.add_argument("--no-flash", action="store_true", help="the board already runs the reference device")
    ap.add_argument("--force-flash", action="store_true",
                    help="flash even when the board already runs this build")
    ap.add_argument("--image", help="firmware .bin to flash (default: the H533 reference device)")
    ap.add_argument("--skip", default="", help="comma list of checks to leave out: pins, analog, walk")
    ap.add_argument("--walk-tries", type=int, default=2, help="attempts at the walk (default %(default)s)")
    ap.add_argument("--out-dir", default=os.path.join("logdump", "bringup"),
                    help="walk reports and session logs (default: %(default)s)")
    ap.add_argument("-y", "--yes", action="store_true",
                    help="do not wait for Enter at the jumper/reset steps (for a board already in the "
                         "bootloader, or with --no-flash)")
    args = ap.parse_args(argv)
    serial_link.resolve_relative_paths(args, ("out_dir", "image"))
    if args.no_flash and args.force_flash:
        ap.error("--no-flash and --force-flash contradict each other")
    args.skip = {s.strip() for s in args.skip.split(",") if s.strip()}
    unknown = args.skip - {"pins", "analog", "walk"}
    if unknown:
        ap.error(f"--skip: unknown {', '.join(sorted(unknown))} (pins, analog, walk)")
    if serial is None:
        sys.stderr.write("pyserial is not installed\n")
        return 2
    try:
        return Bringup(args).run()
    except SystemExit as e:  # find_ports: no / ambiguous boards
        if isinstance(e.code, str):
            sys.stderr.write(e.code + "\n")
            return 2
        raise


if __name__ == "__main__":
    sys.exit(main())
