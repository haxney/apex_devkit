#!/usr/bin/env python3
"""Load profile files into the reference device's flash slots in one run.

    bazel run //reference_device/tools:apex_load_profiles
    bazel run //reference_device/tools:apex_load_profiles -- --boot 1
    bazel run //reference_device/tools:apex_load_profiles -- a.txt b.txt --first-slot 3

With no files it takes flight_test_profiles/*.txt from the repo, in name order,
into slots 1, 2, 3, ... Each file is staged on the board, applied, and saved
with `prof save <n> <name>`; the name is the file name without its leading
number ("3_gpio_handshake.txt" -> "gpio_handshake"). Slots not loaded are left
alone. Every file is checked before the board is touched, and the run stops at
the first command the board refuses.

Afterwards the board runs the last profile loaded until it reboots, when it goes
back to its power-up slot; `--boot <n>` makes slot n the power-up profile.
Saving is refused while the payload is ENABLING, ENABLED or EXECUTING, so run
it with the payload idle.

Exit status: 0 all loaded, 1 the board refused something, 2 bad files or port.

Copyright (c) 2026 Neros Technologies. MIT License; see LICENSE.
"""

from __future__ import annotations

import argparse
import glob
import os
import re
import sys
from typing import List, Optional, Tuple

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from apex_device_model import parse_profile_file  # noqa: E402

SLOTS = 8
NAME_MAX = 15  # PROF_NAME_MAX in the firmware


def slot_name(path: str) -> str:
    """Slot name from a file name: drop the extension and a leading "<n>_",
    keep only the characters the firmware accepts, at most NAME_MAX."""
    stem = os.path.splitext(os.path.basename(path))[0]
    stem = re.sub(r"^\d+[_\-.]", "", stem) or stem
    name = re.sub(r"[^A-Za-z0-9_.\-]", "_", stem)[:NAME_MAX]
    return name or "profile"


def plan(files: List[str], first_slot: int = 1) -> List[Tuple[int, str, str, List[str]]]:
    """(slot, name, path, commands) for each file; ValueError on any bad file
    or if the files do not fit in the slots."""
    if not files:
        raise ValueError("no profile files")
    if not 1 <= first_slot <= SLOTS:
        raise ValueError(f"--first-slot must be 1..{SLOTS}")
    last = first_slot + len(files) - 1
    if last > SLOTS:
        raise ValueError(f"{len(files)} files from slot {first_slot} need slots up to {last}; the board has {SLOTS}")
    out = []
    for i, path in enumerate(files):
        try:
            with open(path, encoding="utf-8") as fh:
                cmds = parse_profile_file(fh.read())
        except OSError as e:
            raise ValueError(f"{path}: {e.strerror or e}") from None
        except ValueError as e:
            raise ValueError(f"{path}: {e}") from None
        out.append((first_slot + i, slot_name(path), path, cmds))
    return out


def refusal(reply: str) -> Optional[str]:
    """The board's first `?? ...` complaint in a reply, if any."""
    for line in reply.splitlines():
        line = line.strip()
        if line.startswith("??"):
            return line[2:].strip()
    return None


def default_files() -> List[str]:
    root = os.environ.get("BUILD_WORKSPACE_DIRECTORY") or os.getcwd()
    return sorted(glob.glob(os.path.join(root, "flight_test_profiles", "*.txt")))


def find_device_port() -> str:
    import serial_link  # //host_emulator/tools
    cands = serial_link.candidate_ports()
    roles = {c: serial_link.probe_role(c) for c in cands}
    devs = [c for c in cands if roles[c] == "device"]
    if len(devs) == 1:
        return devs[0]
    lines = ["could not pick the payload board; pass --port. ST-Link ports:"]
    lines += [f"  {c}  ({r or 'no answer'})" for c, r in roles.items()] or ["  (none found)"]
    raise SystemExit("\n".join(lines))


class Refused(Exception):
    pass


def load(dev, steps, boot: Optional[int]) -> None:
    def send(line: str, until: Optional[str] = None, timeout: float = 1.5) -> str:
        reply = dev.cmd(line, until=until, timeout=timeout)
        why = refusal(reply)
        if why:
            raise Refused(f"`{line}`: {why}")
        return reply

    for slot, name, path, cmds in steps:
        print(f"slot {slot}: {os.path.basename(path)} as {name!r} ({len(cmds)} commands)", flush=True)
        for c in cmds:
            send(c)
        send("apply", until=r"applied:.*\n|\?\?.*\n", timeout=3.0)
        send(f"prof save {slot} {name}", until=r"(^|\n)saved\n|\?\?.*\n", timeout=3.0)
    if boot is not None:
        send(f"prof boot {boot}", timeout=3.0)
        print(f"power-up slot: {boot}", flush=True)
    print(dev.cmd("prof list", until=r"\n\s*8 .*\n", timeout=2.0).strip(), flush=True)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("files", nargs="*", help="profile files (default: the repo's flight_test_profiles/*.txt)")
    ap.add_argument("--port", help="the payload's ST-Link VCP (default: the one answering as the device)")
    ap.add_argument("--first-slot", type=int, default=1, help="slot for the first file (default %(default)s)")
    ap.add_argument("--boot", type=int, metavar="N", help="also make slot N the power-up profile")
    args = ap.parse_args(argv)

    try:
        steps = plan(args.files or default_files(), args.first_slot)
    except ValueError as e:
        print(f"error: {e}", file=sys.stderr)
        return 2
    if args.boot is not None and not 1 <= args.boot <= SLOTS:
        print(f"error: --boot must be 1..{SLOTS}", file=sys.stderr)
        return 2

    from apex_bringup import Repl, device_status
    port = args.port or find_device_port()
    dev = Repl(port)
    try:
        st = device_status(dev)
        if "board" not in st:
            print(f"error: {port} does not answer as the reference device", file=sys.stderr)
            return 2
        print(f"payload on {port} (board={st['board']}, link={st.get('link', '?')})", flush=True)
        load(dev, steps, args.boot)
    except Refused as e:
        print(f"error: the board refused {e}; slots already saved are kept", file=sys.stderr)
        return 1
    finally:
        dev.close()
    print(f"loaded {len(steps)} profile(s)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
