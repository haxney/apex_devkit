#!/usr/bin/env python3
"""Print a device session log as readable text, one decoded APEX frame a line.

    bazel run //reference_device/tools:apex_log_text -- logdump/device/apex_device_<stamp>.log
    bazel run //reference_device/tools:apex_log_text -- --changes logdump/device/apex_device_<stamp>.log
    bazel run //reference_device/tools:apex_log_text -- --write logdump/device/*.log

Takes device session logs: the dashboard's own, and the flight-log sessions
apex_flight_log writes with --replay-log (by default it writes this text
itself). Each frame is decoded the same way the dashboards show it:

    00:14:05.299  dev>host  ACT  STATUS state=READY rem=2 trig=- fault=- p0=Valid ...
    00:14:05.813  --        flight log: event rx_error

`host>dev` is a frame the payload received, `dev>host` one it sent. Lines the
log itself adds (session start, pin changes, rx_error, cut short) start with
`--`. --changes hides a frame that repeats the last one of its kind in the same
direction, so a long steady stretch shrinks to the moments something changed.
--write saves each log's text beside it as <log>.txt instead of printing.

Copyright (c) 2026 Neros Technologies. MIT License; see LICENSE.
"""

from __future__ import annotations

import argparse
import os
import re
import sys
from typing import Dict, Iterable, Iterator, Optional, Tuple

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import apex_codec as codec  # noqa: E402  (//host_emulator/tools)

LINE = re.compile(r"^(\S+)\s+(rec|sys)\s+(.*)$")
FRAME = re.compile(r"^#(RX|TX)\s+([0-9a-fA-F]+)\s*$")
DIRS = {"RX": "host>dev", "TX": "dev>host"}
NO_DATE = "2000-01-01T"  # flight logs: the board has no clock, times are uptime


def short_time(t: str) -> str:
    return t[len(NO_DATE):] if t.startswith(NO_DATE) else t


def kind(direction: str, frame: codec.Frame, text: str) -> Tuple:
    """What --changes compares against: same direction, device, class and
    message (the first word of the summary)."""
    return (direction, frame.dev, frame.tt, frame.pv, text.split(" ", 1)[0])


def convert(lines: Iterable[str], changes: bool = False) -> Iterator[str]:
    ctx = codec.DecodeCtx()
    last: Dict[Tuple, str] = {}
    for raw in lines:
        m = LINE.match(raw.rstrip("\n"))
        if not m:
            continue
        t, src, body = short_time(m.group(1)), m.group(2), m.group(3)
        if src == "sys":
            yield f"{t}  --        {body}"
            continue
        fm = FRAME.match(body)
        if not fm:
            continue  # #MON, #ST and other emulator records: not frames
        direction = DIRS[fm.group(1)]
        f = codec.parse_hex_frame(fm.group(2))
        if not f.error and f.tt == 2 and f.payload and f.payload[0] == 1:
            cap = codec.parse_capability(f.payload)
            if cap is not None:
                ctx.n_precond[f.dev] = cap.n_precond
        tag, text = codec.summarize(f, ctx)
        if changes:
            k = kind(direction, f, text)
            if last.get(k) == text:
                continue
            last[k] = text
        yield f"{t}  {direction}  {tag:<3}  {text}"


def main(argv: Optional[list] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("logs", nargs="+", help="session log files")
    ap.add_argument("--changes", action="store_true",
                    help="hide frames that repeat the last one of their kind")
    ap.add_argument("--write", action="store_true", help="write <log>.txt beside each log instead of printing")
    args = ap.parse_args(argv)
    cwd = os.environ.get("BUILD_WORKING_DIRECTORY")
    status = 0
    for path in args.logs:
        if cwd and not os.path.isabs(path):
            path = os.path.join(cwd, path)
        try:
            with open(path, encoding="utf-8", errors="replace") as fh:
                out = list(convert(fh, args.changes))
        except OSError as e:
            print(f"error: {path}: {e.strerror or e}", file=sys.stderr)
            status = 2
            continue
        if args.write:
            dest = os.path.splitext(path)[0] + ".txt"
            with open(dest, "w", encoding="utf-8") as fh:
                fh.write("\n".join(out) + "\n")
            print(f"{path}: {len(out)} lines -> {dest}")
        else:
            if len(args.logs) > 1:
                print(f"=== {path}")
            print("\n".join(out))
    return status


if __name__ == "__main__":
    try:
        sys.exit(main())
    except BrokenPipeError:  # piped into head / less and closed early
        sys.exit(0)
