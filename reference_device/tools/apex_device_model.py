"""Live model of the reference device, from its monitor records.

Extends the host-side Model. The device's `#RX` / `#TX` are swapped on the way
in, so frame directions read as on the host side; `#DS`, `#AN`, `#CFG` and
`#PRE` are parsed here.
"""

from __future__ import annotations

import os
import sys
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "host_emulator", "tools"))

from apex_codec import parse_kv  # noqa: E402
from apex_model import FeedEntry, Model  # noqa: E402

LINK = {0: "DISCOVERING", 1: "PROVISIONAL", 2: "CONNECTED", 3: "REJECTED", 4: "INCOMPATIBLE"}
PRE_KEYS = ("label", "src", "pin", "level", "ms", "start", "cond", "param", "auto")
SET_KEYS = ("act", "exec", "enable", "disable")
PRESETS = ("default", "nogpio", "selftest", "none")
SRCS = ("timer", "gpio", "manual")
CONDS = ("none", "gnd", "throttle", "flying", "flying_timer", "hover", "alt_above", "alt_below", "gps_fix", "custom")
MAX_PRECOND = 16


@dataclass
class Profile:
    """One `#CFG` + its `#PRE` rows ('active' or 'staged')."""
    n: int = 0
    settings: Dict[str, str] = field(default_factory=dict)   # act / exec / enable / disable
    pre: Dict[int, Dict[str, str]] = field(default_factory=dict)

    def rows(self) -> List[Dict[str, str]]:
        return [self.pre.get(i, {}) for i in range(self.n)]


@dataclass
class DevStatus:
    """Latest `#DS` record."""
    seen: bool = False
    link: int = 0
    id: int = 1
    state: int = 1
    rem: int = 0
    fault: int = 0
    trig: int = 255
    pre: List[int] = field(default_factory=list)
    pin3: int = 0
    pin4: int = 0
    flight: Optional[int] = None    # last HOST_STATE this session, None until one arrives
    warn: int = 0
    dirty: bool = False
    mute: bool = False              # `txmute on` test hook (absent on older firmware)
    mass: Optional[int] = None      # DEVICE_INFO mass, g (absent on older firmware)
    updated: float = 0.0


def pre_spec(row: Dict[str, str]) -> str:
    """A precondition row as `pre add` / `pre set` arguments."""
    return " ".join(f"{k}={row[k]}" for k in PRE_KEYS if k in row)


def describe_pre(row: Dict[str, str]) -> str:
    """Short human description: how it validates, then who starts it."""
    src = row.get("src", "?")
    if src == "gpio":
        how = f"gpio Pin{row.get('pin', '?')} {row.get('level', '?')} {row.get('ms', '0')}ms"
    elif src == "timer":
        how = f"timer {row.get('ms', '0')}ms"
    else:
        how = src
    if row.get("start") == "auto":
        who = "auto-start"
    else:
        cond = row.get("cond", "none")
        if cond == "none":
            who = "host-start (no condition)"
        else:
            param = row.get("param", "0")
            who = f"host: {cond}" + (f"({param})" if param != "0" else "") + (" auto" if row.get("auto") == "1" else " manual")
    return f"{how:<22} {who}"


def profile_commands(p: Profile) -> List[str]:
    """REPL commands that stage this profile from scratch (follow with `apply`)."""
    cmds = ["pre clear"]
    cmds += [f"set {k} {p.settings[k]}" for k in SET_KEYS if k in p.settings]
    cmds += [f"pre add {pre_spec(row)}" for row in p.rows() if row]
    return cmds


def format_profile_file(p: Profile) -> str:
    head = ["# APEX reference-device profile: REPL commands, staged in order, then `apply`.",
            f"# saved {time.strftime('%Y-%m-%d %H:%M:%S')}"]
    return "\n".join(head + profile_commands(p)) + "\n"


def parse_profile_file(text: str) -> List[str]:
    """Commands from a saved profile; only profile-staging commands are accepted."""
    cmds: List[str] = []
    for n, raw in enumerate(text.splitlines(), 1):
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        words = line.split()
        ok = (line == "pre clear"
              or (words[0] == "pre" and len(words) >= 3 and words[1] == "add")
              or (words[0] == "set" and len(words) == 3 and words[1] in SET_KEYS)
              or (words[0] == "preset" and len(words) == 2 and words[1] in PRESETS))
        if not ok:
            raise ValueError(f"line {n}: not a profile command: {line!r}")
        cmds.append(line)
    if not cmds:
        raise ValueError("no profile commands in file")
    return cmds


class DeviceModel(Model):
    def __init__(self) -> None:
        super().__init__()
        self.ds = DevStatus()
        self.mv: Optional[int] = None
        self.role = "?"
        self.profiles: Dict[str, Profile] = {"active": Profile(), "staged": Profile()}
        self.last_error = ""            # latest "?? ..." REPL reply
        self.error_count = 0

    # -- views -------------------------------------------------------------
    @property
    def active(self) -> Profile:
        return self.profiles["active"]

    @property
    def staged(self) -> Profile:
        """What `apply` would activate: the staged listing while edits are pending."""
        return self.profiles["staged"] if self.ds.dirty and self.profiles["staged"].settings else self.active

    def me(self):
        """The host-style DeviceState for this device's current session id, if any."""
        return self.devs.get(self.ds.id) if self.ds.link == 2 else None

    # -- ingest ------------------------------------------------------------
    def _on_record(self, text: str, wall: float) -> Optional[FeedEntry]:
        if text.startswith("#RX "):
            return super()._on_record("#TX " + text[4:], wall)     # host -> device
        if text.startswith("#TX "):
            return super()._on_record("#RX " + text[4:], wall)     # device -> host
        if text.startswith("#DS"):
            self._on_ds(parse_kv(text[3:]))
            return None
        if text.startswith("#AN"):
            try:
                self.mv = int(parse_kv(text[3:]).get("mv", ""))
            except ValueError:
                pass
            return None
        if text.startswith("#CFG") or text.startswith("#PRE"):
            self._on_profile(text)
            return None
        if text.startswith("#MON"):
            self.role = parse_kv(text[4:]).get("role", "host")
        return super()._on_record(text, wall)

    def _on_repl(self, text: str) -> None:
        if text.startswith("??"):
            self.last_error = text[2:].strip()
            self.error_count += 1

    def _on_ds(self, d: Dict[str, str]) -> None:
        s = self.ds
        try:
            s.link = int(d.get("link", s.link))
            s.id = int(d.get("id", s.id))
            s.state = int(d.get("state", s.state))
            s.rem = int(d.get("rem", s.rem))
            s.fault = int(d.get("fault", "0"), 16)
            s.trig = int(d.get("trig", s.trig))
            pre = d.get("pre", "-")
            s.pre = [] if pre == "-" else [int(c) for c in pre]
            s.pin3 = int(d.get("pin3", s.pin3))
            s.pin4 = int(d.get("pin4", s.pin4))
            fl = d.get("flight", "-")
            s.flight = None if fl == "-" else int(fl)
            s.warn = int(d.get("warn", "0"), 16)
            s.dirty = d.get("dirty") == "1"
            s.mute = d.get("mute") == "1"
            if "mass" in d:
                s.mass = int(d["mass"])
        except ValueError:
            return
        s.seen = True
        s.updated = time.monotonic()

    def _on_profile(self, text: str) -> None:
        words = text.split()
        if len(words) < 2 or words[1] not in self.profiles:
            return
        which = words[1]
        if words[0] == "#CFG":
            kv = parse_kv(text)
            try:
                n = int(kv.get("n", "0"))
            except ValueError:
                return
            # A #CFG opens a fresh listing; its #PRE rows follow.
            self.profiles[which] = Profile(n=n, settings={k: kv[k] for k in SET_KEYS if k in kv})
        elif words[0] == "#PRE" and len(words) >= 3:
            try:
                idx = int(words[2])
            except ValueError:
                return
            self.profiles[which].pre[idx] = parse_kv(" ".join(words[3:]))
