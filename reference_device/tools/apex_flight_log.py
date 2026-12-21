"""Read out the reference device's flight log after landing.

Plug the NUCLEO-H533RE into the PC (ST-Link USB), then:

    bazel run //reference_device/tools:apex_flight_log            # dump + decode
    bazel run //reference_device/tools:apex_flight_log -- --erase  # ... then empty it
    bazel run //reference_device/tools:apex_flight_log -- --from logdump/device/flight/apex_flog_X.bin

Each session (one per power-up that heard the host) becomes an ordinary
session log, so the dashboard replays a flight like a bench session:

    bazel run //reference_device/tools:apex_device_tui -- --replay logdump/device/apex_device_flight_X_s3.log

The raw dump is kept beside them (logdump/device/flight/apex_flog_<stamp>.bin),
to decode again later with --from.

Exit status: 0 ok, 1 dump failed or failed its checks, 2 usage / no board.
"""

from __future__ import annotations

import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import flight_log as fl  # noqa: E402
import serial_link  # noqa: E402  (//host_emulator/tools)

IDLE_TIMEOUT_S = 5.0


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
    ap.add_argument("--out-dir", default=os.path.join("logdump", "device"),
                    help="where the session logs go (default: %(default)s; the raw dump goes in <dir>/flight)")
    ap.add_argument("--session", type=int, metavar="SEQ", help="write only this session")
    ap.add_argument("--start", metavar="YYYY-mm-ddTHH:MM:SS",
                    help="wall time the board powered up, to anchor that session's times "
                         "(needs a single session, or --session)")
    ap.add_argument("--erase", action="store_true", help="after a verified dump, empty the board's log")
    args = ap.parse_args(argv)
    serial_link.resolve_relative_paths(args, ("src", "out_dir"))

    stamp = time.strftime("%Y%m%d-%H%M%S")
    try:
        if args.src:
            if args.erase:
                ap.error("--erase needs a board, not --from")
            raw = open(args.src, "rb").read()
            if b"#FLOG " in raw[:4096]:
                data, bad = fl.parse_dump(raw.decode("ascii", "replace").splitlines())
            else:
                data, bad = raw, set()
        else:
            rows = dump_from_board(args)
            data, bad = fl.parse_dump(rows)
            flight_dir = os.path.join(args.out_dir, "flight")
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
    os.makedirs(args.out_dir, exist_ok=True)
    for s in sessions:
        path = os.path.join(args.out_dir, f"apex_device_flight_{stamp}_s{s.seq}.log")
        with open(path, "w", encoding="utf-8") as fh:
            fh.write("\n".join(fl.session_log_lines(s, start)) + "\n")
        print(f"  {s.summary()}\n    -> {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
