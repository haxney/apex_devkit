#!/usr/bin/env python3
"""Headless conformance-walk runner: run one profile against the board, no curses.

    bazel run //host_emulator/tools:apex_walk -- example_conformance [--port DEV] [-v|-q]
    python3 apex_walk_cli.py walks/example_conformance.py

Exit 0 = PASSED, 1 = FAILED/ABORTED (Ctrl-C aborts), 2 = usage / profile / port error.
"""

from __future__ import annotations

import argparse
import glob
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from apex_model import Model, drain  # noqa: E402
from apex_walk import WalkError  # noqa: E402
from apex_walk_runner import WalkRunner, default_walks_dir, format_report, resolve_walk_path  # noqa: E402
from serial_link import ReplayLink, add_link_args, open_link, resolve_relative_paths  # noqa: E402

ARROWS = {"walk": ">>>", "event": "---", "err": "!!!", "sys": "...", "rx": "D>H", "tx": "H>D", "repl": "   "}


def fmt(e) -> str:
    ts = time.strftime("%H:%M:%S", time.localtime(e.wall)) + f".{int((e.wall % 1) * 1000):03d}"
    body = f"dev {e.dev:02x}  {e.cls:<4} {e.text}" if e.kind in ("rx", "tx") and e.dev is not None else e.text
    return f"{ts}  {ARROWS.get(e.kind, '   ')}  {body}"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="run one conformance-walk profile against the host emulator")
    ap.add_argument("profile", help="profile path, or a stem found in the walks directories")
    add_link_args(ap)
    ap.add_argument("--walks-dir", action="append", default=[], metavar="DIR",
                    help="extra directory searched for profiles (repeatable)")
    ap.add_argument("-v", "--verbose", action="store_true", help="also print frames and REPL replies")
    ap.add_argument("-q", "--quiet", action="store_true", help="print only walk lines")
    ap.add_argument("--report", metavar="FILE",
                    help="write a downloadable conformance report (verdict, pass/fail counts, "
                         "then the full run log) to FILE when the walk finishes")
    ap.add_argument("--replay", metavar="FILE|DIR",
                    help="run the walk's checks against a session log instead of hardware "
                         "(a directory = its newest .log; sends are not delivered)")
    ap.add_argument("--speed", type=float, default=1.0,
                    help="replay speed multiplier (waits run on real time, so keep 1.0 for timing checks)")
    args = ap.parse_args(argv)
    resolve_relative_paths(args, ("log", "log_dir", "walks_dir", "replay", "report"))

    dirs = [*args.walks_dir, default_walks_dir()]
    path = resolve_walk_path(args.profile, dirs)
    if path is None:
        sys.stderr.write(f"profile not found: {args.profile} (searched cwd and {', '.join(dirs)})\n")
        return 2

    if args.replay and os.path.isdir(args.replay):
        logs = sorted(glob.glob(os.path.join(args.replay, "*.log")), key=os.path.getmtime)
        if not logs:
            sys.stderr.write(f"no .log files in {args.replay}\n")
            return 2
        args.replay = logs[-1]
    if args.replay:
        link = ReplayLink(args.replay, speed=args.speed)
        args.no_mon = True   # no board to answer `mon on`
    else:
        try:
            link, _ = open_link(args)
        except (RuntimeError, OSError) as e:
            sys.stderr.write(f"{e}\n")
            return 2

    model = Model()
    runner = WalkRunner(link, model, no_mon=args.no_mon)
    shown = {"walk"} if args.quiet else ({"walk", "event", "err", "sys"} | ({"rx", "tx", "repl"} if args.verbose else set()))

    log_lines: list[str] = []   # every entry, for the --report full run log (independent of -v/-q)

    def pump() -> None:
        for e in drain(link.lines, model):
            line = fmt(e)
            log_lines.append(line)
            if e.kind in shown:
                print(line, flush=True)

    link.start()
    rc = 1
    try:
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and not (link.connected and (args.no_mon or model.host.mon_on)):
            pump()
            time.sleep(0.02)
        if args.replay:
            link.connected = True
        if not link.connected:
            sys.stderr.write("no link to the board\n")
            return 2
        if not args.no_mon and not model.host.mon_on:
            print("warning: firmware did not answer `mon on`; running without readback", flush=True)
            runner.no_mon = True
        try:
            runner.start(path)
        except WalkError as e:
            sys.stderr.write(f"{e}\n")
            return 2
        while runner.running:
            pump()
            time.sleep(0.02)
        runner.join(1.0)
        pump()
        rc = 0 if runner.status.state == "PASSED" else 1
    except KeyboardInterrupt:
        runner.abort()
        runner.join(1.0)
        pump()
        rc = 1
    finally:
        if args.report and runner.status.state in ("PASSED", "FAILED", "ABORTED"):
            try:
                os.makedirs(os.path.dirname(os.path.abspath(args.report)) or ".", exist_ok=True)
                with open(args.report, "w", encoding="utf-8") as fh:
                    fh.write(format_report(runner.status, runner.checks, log_lines))
                print(f"report written to {args.report}", flush=True)
            except OSError as e:
                sys.stderr.write(f"could not write report {args.report}: {e}\n")
        if model.host.mon_on and not args.no_mon:
            link.send("mon off")
            link.flush_pending(0.5)
        link.stop()
    return rc


if __name__ == "__main__":
    sys.exit(main())
