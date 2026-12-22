"""Read out the reference device's flight log after landing.

Plug the NUCLEO-H533RE into the PC (ST-Link USB), then:

    bazel run //reference_device/tools:apex_flight_log            # dump + decode
    bazel run //reference_device/tools:apex_flight_log -- --erase  # ... then empty it
    bazel run //reference_device/tools:apex_flight_log -- --from logdump/device/<board>/flight/apex_flog_X.bin

Each board's logs go in a folder of their own, named after the board's ST-Link
USB serial (the ID printed at the start of the run), so dumps from different
payloads never mix: logdump/device/<board>/. --board NAME picks another folder
name, such as payload5.

Each session (one per power-up that heard the host) is written as readable
text, one decoded APEX frame a line (as apex_log_text prints it):
logdump/device/<board>/apex_device_flight_<stamp>_s<n>.txt. The raw dump is
kept in logdump/device/<board>/flight/apex_flog_<stamp>.bin; --from decodes it
again, into that board's folder.

--replay-log also writes each session as a dashboard session log (.log), for

    bazel run //reference_device/tools:apex_device_tui -- --replay logdump/device/<board>/apex_device_flight_X_s3.log

It is made from the raw dump, so it can be made later with --from ... --replay-log.

Exit status: 0 ok, 1 dump failed or failed its checks, 2 usage / no board.
"""

from __future__ import annotations

import argparse
import os
import re
import sys
import time
from typing import Optional

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import apex_log_text  # noqa: E402
import flight_log as fl  # noqa: E402
import serial_link  # noqa: E402  (//host_emulator/tools)

IDLE_TIMEOUT_S = 5.0
DEFAULT_OUT = os.path.join("logdump", "device")
UNKNOWN_BOARD = "unknown_board"


def board_id(port: str) -> Optional[str]:
    """The ST-Link USB serial behind a serial port: one per board."""
    if serial_link.list_ports is None:
        return None
    real = os.path.realpath(port)
    for p in serial_link.list_ports.comports():
        if (p.device == port or os.path.realpath(p.device) == real) and p.serial_number:
            return p.serial_number
    return None


def folder_name(name: str) -> str:
    """A board ID or --board name as a single, safe folder name."""
    return re.sub(r"[^A-Za-z0-9_.\-]", "_", name.strip()).strip(".") or UNKNOWN_BOARD


def board_dir(out_dir: Optional[str], board: Optional[str], src: Optional[str] = None) -> str:
    """Where this run's session logs go.

    From a board: <out_dir>/<board>. From a saved dump (src): --board or an
    explicit --out-dir as above; otherwise the board folder the dump sits in
    (<board>/flight/apex_flog_X.bin), else the default folder."""
    base = out_dir or os.path.join(os.environ.get("BUILD_WORKING_DIRECTORY", ""), DEFAULT_OUT)
    if src is None or board:
        return os.path.join(base, folder_name(board or UNKNOWN_BOARD))
    if out_dir:
        return out_dir
    parent = os.path.dirname(os.path.abspath(src))
    if os.path.basename(parent) == "flight":
        return os.path.dirname(parent)
    return base


def read_until(ser, done, idle=IDLE_TIMEOUT_S, progress=None):
    """REPL rows until done(row) is true; None if the board goes quiet first."""
    rows = []
    buf = b""
    last = time.monotonic()
    while True:
        chunk = ser.read(4096)
        if chunk:
            last = time.monotonic()
            buf += chunk
            *lines, buf = buf.split(b"\n")
            for raw in lines:
                text = serial_link.normalise(raw)
                if text is None:
                    continue
                rows.append(text)
                if progress:
                    progress(text)
                if done(text):
                    return rows
        elif time.monotonic() - last > idle:
            return None


def dump_from_board(args) -> list:
    if serial_link.serial is None:
        sys.stderr.write("pyserial is not installed: pip install -r host_emulator/tools/requirements.txt\n")
        sys.exit(2)
    port = serial_link.pick_port(args.port, "device")
    args.port_used = port
    print(f"reading the flight log from {port} ...")
    with serial_link.serial.Serial(port, args.baud, timeout=0.1, write_timeout=1.0) as ser:
        ser.reset_input_buffer()
        ser.write(b"\r")
        time.sleep(0.2)
        ser.reset_input_buffer()
        ser.write(b"flog dump\r")
        total = [0]

        def progress(text):
            if text.startswith("#FLOG begin"):
                kv = dict(p.split("=", 1) for p in text.split()[2:] if "=" in p)
                total[0] = int(kv.get("size", 0))
                secs = total[0] * 2.3 / (args.baud / 10)
                print(f"  {total[0]} bytes to read, about {secs:.0f} s")
            elif text.startswith("#FLOG d ") and total[0]:
                off = int(text.split()[2], 16)
                if off % 16384 == 0:
                    print(f"  {off * 100 // total[0]:3d}%", flush=True)
            elif text.startswith("??"):
                print(f"  board: {text}")

        rows = read_until(ser, lambda t: t.startswith("#FLOG end") or t.startswith("??"),
                          progress=progress)
        if rows is None:
            sys.stderr.write("the board stopped answering mid-dump (old firmware, or not the reference device?)\n")
            sys.exit(1)
        if rows[-1].startswith("??"):
            sys.stderr.write(f"the board refused: {rows[-1]}\n")
            sys.exit(1)
        if args.erase:
            fl.parse_dump(rows)  # raises before anything is erased if the dump is bad
            print("dump verified (CRC ok); erasing the flight log ...")
            ser.write(b"flog erase\r")
            done = read_until(ser, lambda t: t.startswith("ok: flight log empty") or t.startswith("??"),
                              idle=15.0)
            if not done or not done[-1].startswith("ok"):
                sys.stderr.write(f"erase failed: {done[-1] if done else 'no answer'}\n")
                sys.exit(1)
            print("  erased")
        return rows


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--port", help="serial port (default: the ST-Link VCP answering as the device)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--from", dest="src", metavar="FILE",
                    help="decode a saved dump (.bin, or a transcript with #FLOG lines) instead of a board")
    ap.add_argument("--out-dir",
                    help=f"parent of the per-board folders (default: {DEFAULT_OUT}); with --from and no "
                         "--board, the session logs go straight here")
    ap.add_argument("--board", metavar="NAME",
                    help="folder name for this board (default: its ST-Link USB serial)")
    ap.add_argument("--session", type=int, metavar="SEQ", help="write only this session")
    ap.add_argument("--start", metavar="YYYY-mm-ddTHH:MM:SS",
                    help="wall time the board powered up, to anchor that session's times "
                         "(needs a single session, or --session)")
    ap.add_argument("--erase", action="store_true", help="after a verified dump, empty the board's log")
    ap.add_argument("--replay-log", action="store_true",
                    help="also write each session as a dashboard session log (.log) for apex_device_tui --replay")
    args = ap.parse_args(argv)
    serial_link.resolve_relative_paths(args, ("src", "out_dir"))

    stamp = time.strftime("%Y%m%d-%H%M%S")
    out_dir = args.out_dir
    try:
        if args.src:
            if args.erase:
                ap.error("--erase needs a board, not --from")
            raw = open(args.src, "rb").read()
            if b"#FLOG " in raw[:4096]:
                data, bad = fl.parse_dump(raw.decode("ascii", "replace").splitlines())
            else:
                data, bad = raw, set()
            out_dir = board_dir(args.out_dir, args.board, args.src)
        else:
            rows = dump_from_board(args)
            data, bad = fl.parse_dump(rows)
            serial = board_id(args.port_used)
            print(f"board: ST-Link {serial or '(serial unknown)'}")
            out_dir = board_dir(args.out_dir, args.board or serial)
            flight_dir = os.path.join(out_dir, "flight")
            os.makedirs(flight_dir, exist_ok=True)
            bin_path = os.path.join(flight_dir, f"apex_flog_{stamp}.bin")
            with open(bin_path, "wb") as fh:
                fh.write(data)
            print(f"raw dump: {bin_path}")
    except fl.DumpError as e:
        sys.stderr.write(f"dump rejected: {e}\n")
        return 1

    sessions = fl.decode(data, bad)
    print(f"{len(data)} of {fl.CAPACITY} bytes used ({min(100, len(data) * 100 // fl.CAPACITY)}%), "
          f"{len(sessions)} session(s)" + (f", {len(bad)} quad-word(s) failed ECC" if bad else ""))
    orphan = fl.leading_orphan(data, bad)
    if orphan:
        print(f"  the log has wrapped: the first {orphan} bytes are the end of an older session "
              f"whose start was written over (not decoded)")
    if args.session is not None:
        sessions = [s for s in sessions if s.seq == args.session]
        if not sessions:
            sys.stderr.write(f"no session {args.session} in this log\n")
            return 2
    start = None
    if args.start:
        if len(sessions) != 1:
            ap.error("--start anchors one session: add --session SEQ")
        start = time.mktime(time.strptime(args.start, "%Y-%m-%dT%H:%M:%S"))
    os.makedirs(out_dir, exist_ok=True)
    for s in sessions:
        base = os.path.join(out_dir, f"apex_device_flight_{stamp}_s{s.seq}")
        lines = fl.session_log_lines(s, start)
        with open(base + ".txt", "w", encoding="utf-8") as fh:
            fh.write("\n".join(apex_log_text.convert(lines)) + "\n")
        print(f"  {s.summary()}\n    -> {base}.txt")
        if args.replay_log:
            with open(base + ".log", "w", encoding="utf-8") as fh:
                fh.write("\n".join(lines) + "\n")
            print(f"    -> {base}.log")
    return 0


if __name__ == "__main__":
    sys.exit(main())
