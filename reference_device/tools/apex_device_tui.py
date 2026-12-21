#!/usr/bin/env python3
"""Curses dashboard for the APEX reference device over its ST-Link VCP.

    bazel run //reference_device/tools:apex_device_tui -- [--port DEV] [--profile F] [--swap]

Reuses the host dashboard's shell (apex_host_tui.py), so the keys match; `?` lists them.
"""

from __future__ import annotations

import argparse
import curses
import glob
import locale
import os
import re
import sys
import time
from typing import Callable, List, Optional, Tuple

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "..", "host_emulator", "tools"))

import apex_codec as codec  # noqa: E402
from apex_codec import ACT_STATE, FLIGHT, PRECOND, bits, name  # noqa: E402
from apex_device_model import (  # noqa: E402
    CONDS, LINK, MAX_PRECOND, PRESETS, SRCS, DeviceModel, describe_pre, format_profile_file,
    parse_profile_file, pre_spec,
)
from apex_host_tui import C_DIM, C_ERR, C_HDR, C_OK, C_WARN, App, MenuItem  # noqa: E402
from serial_link import ReplayLink, add_link_args, open_link, resolve_relative_paths  # noqa: E402

DEFAULT_PROFILE_FILE = "apex_device_profile.txt"
PROF_SLOTS = 8  # flash profile slots on the device (prof_store.h PROF_SLOTS)
PROF_NAME_RE = re.compile(r"[A-Za-z0-9_.-]{1,15}")
NEW_PRECOND = "NEW src=timer ms=500 start=host cond=none"
TRIGGER_SOURCES = {0: "host command", 1: "button", 255: "-"}

MENU: List[MenuItem] = [
    MenuItem("PRECONDITIONS (staged)", group=True),
    MenuItem("add precondition...", prompt="add",
             hint="pre add <label> key=value ...  (src timer|gpio|manual, start auto|host, cond ...)"),
    MenuItem("edit precondition  >", submenu="edit", hint="change one staged precondition's key=value settings"),
    MenuItem("delete precondition  >", submenu="del", hint="remove one staged precondition"),
    MenuItem("clear all", cmd="pre clear"),
    MenuItem("load preset  >", submenu="preset", hint="replace the staged profile with a canned one"),
    MenuItem("apply staged profile", cmd="apply",
             hint="activate the staged profile: fresh device state, re-enumerates so the host re-reads CAPABILITY"),
    MenuItem("revert staged edits", cmd="revert"),
    MenuItem("DEVICE SETTINGS (staged)", group=True),
    MenuItem("activations <n|inf>", prompt="act"),
    MenuItem("exec time <ms>", prompt="exec"),
    MenuItem("enable time <ms>", prompt="enable"),
    MenuItem("disable time <ms>", prompt="disable"),
    MenuItem("PROFILE FILES", group=True),
    MenuItem("save profile...", prompt="save", hint="write the staged (or active) profile as replayable REPL commands"),
    MenuItem("load profile...", prompt="load", hint="stage a saved profile; follow with `apply`"),
    MenuItem("SAVED ON DEVICE (flash)", group=True),
    MenuItem("list saved profiles", cmd="prof",
             hint="the device's flash slots; * = the one applied at power-up"),
    MenuItem("use slot...", prompt="puse", hint="stage and apply a saved slot in one step (re-enumerates)"),
    MenuItem("save active to slot...", prompt="psave",
             hint="store the ACTIVE profile in a flash slot: <n> [name]; survives power loss"),
    MenuItem("power-up slot...", prompt="pboot", hint="slot applied at power-up, or off for the built-in default"),
    MenuItem("delete slot...", prompt="pdel"),
    MenuItem("LOCAL DRIVE", group=True),
    MenuItem("start precondition  >", submenu="start", hint="NotStarted -> Running, as the device itself would"),
    MenuItem("pass precondition  >", submenu="pass", hint="latch a precondition Valid (manual preconditions)"),
    MenuItem("fail precondition  >", submenu="fail", hint="mark a precondition Failed"),
    MenuItem("trigger (button)", cmd="trig", hint="fire the HARDWARE_INPUT source, like pressing B1"),
    MenuItem("disarm", cmd="disarm", hint="device-initiated SET_DISABLE"),
    MenuItem("fault <hex>", prompt="fault"),
    MenuItem("mass <g> [live]", prompt="mass",
             hint="DEVICE_INFO mass, applied now: re-enumerates a live session; `<g> live` = PHYS_INFO update"),
    MenuItem("LIFECYCLE", group=True),
    MenuItem("rearm (fresh state)", cmd="rearm",
             hint="same profile, fresh activation state (clears EXHAUSTED / FAULT / latched preconditions)"),
    MenuItem("re-enumerate", cmd="reenum", hint="announce RESET_REQUEST; device state survives"),
    MenuItem("reboot MCU", cmd="reboot", hint="back to the power-up profile (and uart swap off)"),
    MenuItem("RIG / DIAG", group=True),
    MenuItem("uart swap on", cmd="uart swap on", hint="swap APEX UART TX/RX for a straight-through cable"),
    MenuItem("uart swap off", cmd="uart swap off"),
    MenuItem("diag snapshot", cmd="diag"),
    MenuItem("status", cmd="status"),
    MenuItem("list profile", cmd="pre"),
    MenuItem("VIEW", group=True),
    MenuItem("feed: decoded", action="view:decoded"),
    MenuItem("feed: decoded + hex", action="view:hex"),
    MenuItem("feed: raw byte stream", action="view:raw"),
    MenuItem("host TX frames", action="toggle_tx"),
    MenuItem("heartbeats + beacons", action="toggle_keepalive",
             hint="b: hide heartbeats, HOST_STATE and VERSION_BEACONs (both directions); fold repeated STATUS into one line"),
    MenuItem("pause feed", action="toggle_pause"),
    MenuItem("clear feed", action="clear"),
]

HELP_LINES = [
    "Up/Down      move selection (menu) / scroll (feed)",
    "PgUp/PgDn    scroll feed by a page",
    "Enter        run the selected menu item",
    "Tab / Left / Right   switch focus menu <-> feed",
    ":            type a raw REPL command",
    "h            hide / show host->device frames",
    "b            quiet: hide heartbeats, HOST_STATE and beacons (both directions)",
    "             and fold an unchanged STATUS stream into one line (xN = repeats)",
    "s            save the staged (or active) profile to a file",
    "Esc / Left   leave a submenu",
    "x            cycle feed view: decoded -> decoded+hex -> raw byte stream",
    "p            pause / resume the feed (model keeps updating)",
    "c            clear the feed",
    "End          jump to newest",
    "q            quit (sends `mon off` first)",
    "",
    "Profile edits are STAGED: nothing changes on the wire until",
    "`apply`, which gives the device a fresh state and re-enumerates",
    "so the host re-reads CAPABILITY. `revert` drops the edits.",
    "A precondition is key=value settings, e.g.",
    "  label=THR src=gpio pin=3 level=hi ms=100",
    "  start=host cond=throttle param=5 auto=1",
    "src: timer (Valid ms after Running) | gpio (Pin 3/4 held ms)",
    "     | manual (you `pass` / `fail` it).  start: auto | host.",
    "The profile lives in RAM: `reboot` returns to the power-up",
    "profile. SAVED ON DEVICE keeps up to 8 in flash: `use` one in",
    "the field, and pick which one the board powers up with.",
    "Mass (LOCAL DRIVE > mass) is NOT staged:",
    "it applies at once and re-enumerates if a host holds a session.",
]


class DeviceApp(App):
    TITLE = " APEX device monitor"
    MENU_ITEMS = MENU
    HELP = HELP_LINES
    PROMPT_MAX = 140
    MIN_STATE_H = 8
    MIN_FEED_H = 8

    def make_model(self) -> DeviceModel:
        return DeviceModel()

    @property
    def state_h(self) -> int:
        """Grows with the precondition list (and the staged one while dirty)."""
        m = self.model
        want = 5 + max(1, m.active.n)
        if m.ds.dirty:
            want += 1 + max(1, m.staged.n)
        h, _ = self.scr.getmaxyx()
        return max(self.MIN_STATE_H, min(want, h - 3 - self.MIN_FEED_H))

    # -- startup -----------------------------------------------------------
    def pump(self) -> None:
        before = self.model.connected_at
        errors = self.model.error_count
        super().pump()
        if self.model.error_count != errors:
            self.flash(f"device: {self.model.last_error}", 5.0)
        if self.model.connected_at != before:
            self._on_connect()

    def _on_connect(self) -> None:
        """Queued behind the link's own `mon on` / `status`."""
        if self.args.swap:
            self.link.send("uart swap on")
        if self.args.profile:
            try:
                with open(self.args.profile, encoding="utf-8") as fh:
                    cmds = parse_profile_file(fh.read())
            except (OSError, ValueError) as e:
                self.flash(f"--profile {self.args.profile}: {e}", 6.0)
                return
            for c in cmds + ["apply"]:
                self.link.send(c)
            self.flash(f"applied profile {self.args.profile}", 4.0)

    # -- walk hooks of the host shell: not applicable here -------------------
    def _abort_walk(self) -> None:
        pass

    def _save_report(self) -> None:
        self._open_prompt("save")

    # -- prompts -----------------------------------------------------------
    def _open_prompt(self, kind: str) -> None:
        m = self.model
        staged = m.staged

        def ms(key: str):
            def submit(s: str) -> Tuple[Optional[str], Optional[str]]:
                try:
                    v = int(s.strip(), 0)
                except ValueError:
                    return None, "milliseconds 0..60000"
                return (f"set {key} {v}", None) if 0 <= v <= 60000 else (None, "0..60000")
            return submit

        def act(s: str) -> Tuple[Optional[str], Optional[str]]:
            s = s.strip().lower()
            if s == "inf":
                return "set act inf", None
            try:
                v = int(s, 0)
            except ValueError:
                return None, "1..254 or inf"
            return (f"set act {v}", None) if 1 <= v <= 254 else (None, "1..254 or inf")

        def add(s: str) -> Tuple[Optional[str], Optional[str]]:
            if staged.n >= MAX_PRECOND:
                return None, f"profile is full ({MAX_PRECOND})"
            err = self._check_spec(s, first_is_label=True)
            return (None, err) if err else (f"pre add {s.strip()}", None)

        def fault(s: str) -> Tuple[Optional[str], Optional[str]]:
            try:
                v = int(s.strip().lower().replace("0x", ""), 16)
            except ValueError:
                return None, "hex flags"
            return (f"fault {v:x}", None) if 0 < v <= 0xFFFF else (None, "0001..ffff")

        def mass(s: str) -> Tuple[Optional[str], Optional[str]]:
            words = s.lower().split()
            if not words:
                return None, "grams"
            v = words[0][:-1] if words[0].endswith("g") else words[0]
            live = words[1:] == ["live"]
            if not v.isdigit() or (len(words) > 1 and not live):
                return None, "<grams> [live]"
            g = int(v)
            if not 1 <= g <= 65535:
                return None, "1..65535 g"
            return f"mass {g}" + (" live" if live else ""), None

        def slot_cmd(verb: str, allow_off: bool = False, allow_name: bool = False):
            def submit(s: str) -> Tuple[Optional[str], Optional[str]]:
                words = s.split()
                if allow_off and words == ["off"]:
                    return f"prof {verb} off", None
                if not words or not words[0].isdigit() or not 1 <= int(words[0]) <= PROF_SLOTS:
                    return None, f"slot 1..{PROF_SLOTS}" + (" or off" if allow_off else "")
                if len(words) > (2 if allow_name else 1):
                    return None, "<slot> [name]" if allow_name else "<slot>"
                if len(words) == 2 and not PROF_NAME_RE.fullmatch(words[1]):
                    return None, "name: 1..15 of letters, digits, _ - ."
                return f"prof {verb} " + " ".join(words), None
            return submit

        specs = {
            "puse": ("use saved slot (1-8)", "1", slot_cmd("use")),
            "psave": ("save ACTIVE profile to slot: <n> [name]", "1", slot_cmd("save", allow_name=True)),
            "pboot": ("power-up slot (1-8 | off)", "1", slot_cmd("boot", allow_off=True)),
            "pdel": ("delete saved slot (1-8)", "", slot_cmd("del")),
            "mass": ("mass grams [live]  (applied now, not staged)",
                     str(self.model.ds.mass) if self.model.ds.mass is not None else "250", mass),
            "add": ("pre add <label> key=value ..", NEW_PRECOND, add),
            "act": ("activations (1-254 | inf)", staged.settings.get("act", "3"), act),
            "exec": ("EXECUTING time ms (0-60000)", staged.settings.get("exec", "1000"), ms("exec")),
            "enable": ("ENABLING time ms (0 = instant)", staged.settings.get("enable", "0"), ms("enable")),
            "disable": ("DISABLING time ms (0 = instant)", staged.settings.get("disable", "0"), ms("disable")),
            "fault": ("fault flags hex (10 = INTERNAL_ERROR; rearm clears)", "10", fault),
            "raw": ("apex>", "", lambda s: (s.strip(), None) if s.strip() else (None, "empty")),
            "save": ("save profile to", self._profile_path(), self._submit_save),
            "load": ("load profile from", self._profile_path(), self._submit_load),
        }
        if kind.startswith("edit:"):
            idx = int(kind[5:])
            row = staged.pre.get(idx, {})

            def edit(s: str) -> Tuple[Optional[str], Optional[str]]:
                err = self._check_spec(s, first_is_label=False)
                return (None, err) if err else (f"pre set {idx} {s.strip()}", None)

            label, default, submit = f"pre set {idx}", pre_spec(row), edit
        else:
            label, default, submit = specs[kind]
        self.prompt = {"label": label, "buf": default, "submit": submit, "err": ""}
        curses.curs_set(1)
        self.dirty = True

    @staticmethod
    def _check_spec(s: str, first_is_label: bool) -> Optional[str]:
        """Catch the common typos before the firmware does (it re-validates anyway)."""
        words = s.split()
        if not words:
            return "empty"
        if first_is_label and "=" not in words[0]:
            words = [f"label={words[0]}"] + words[1:]
        enums = {"src": SRCS, "start": ("auto", "host"), "level": ("hi", "lo"), "cond": CONDS,
                 "pin": ("3", "4"), "auto": ("0", "1")}
        seen = set()
        for w in words:
            k, sep, v = w.partition("=")
            if not sep or not v:
                return f"'{w}': expected key=value"
            if k == "label":
                if not (1 <= len(v) <= 4 and v.isalnum()):
                    return "label: 1..4 letters/digits"
            elif k in enums:
                if v not in enums[k]:
                    return f"{k}: {'|'.join(enums[k])}"
            elif k in ("ms", "param"):
                if not v.isdigit():
                    return f"{k}: a number"
            else:
                return f"unknown key '{k}'"
            seen.add(k)
        if first_is_label and "label" not in seen:
            return "needs a label"
        return None

    def _profile_path(self) -> str:
        base = self.args.profile or DEFAULT_PROFILE_FILE
        wd = os.environ.get("BUILD_WORKING_DIRECTORY")
        return base if os.path.isabs(base) or not wd else os.path.join(wd, base)

    def _submit_save(self, s: str) -> Tuple[Optional[Callable[[], None]], Optional[str]]:
        path = os.path.expanduser(s.strip())
        if not path:
            return None, "empty"
        profile = self.model.staged
        if not profile.settings:
            return None, "no profile listing received yet"

        def save() -> None:
            try:
                os.makedirs(os.path.dirname(os.path.abspath(path)) or ".", exist_ok=True)
                with open(path, "w", encoding="utf-8") as fh:
                    fh.write(format_profile_file(profile))
                self.flash(f"saved {profile.n} precondition(s) -> {path}", 4.0)
            except OSError as e:
                self.flash(f"save failed: {e}", 5.0)
        return save, None

    def _submit_load(self, s: str) -> Tuple[Optional[Callable[[], None]], Optional[str]]:
        path = os.path.expanduser(s.strip())
        try:
            with open(path, encoding="utf-8") as fh:
                cmds = parse_profile_file(fh.read())
        except OSError as e:
            return None, e.strerror or "cannot read"
        except ValueError as e:
            return None, str(e)

        def load() -> None:
            for c in cmds:
                self.link.send(c)
            self.flash(f"staged {len(cmds)} command(s) from {os.path.basename(path)} - `apply` to activate", 5.0)
        return load, None

    # -- submenus ----------------------------------------------------------
    def _submenu(self, which: str) -> List[MenuItem]:
        m = self.model
        back = MenuItem("< back", action="menu:back")
        if which == "preset":
            return [MenuItem("LOAD PRESET (staged)", group=True),
                    *[MenuItem(p, action=f"send_back:preset {p}", hint={
                        "default": "self-test + THR on Pin 3 + FLY on Pin 4 (the classic reference set)",
                        "nogpio": "same host conditions, validated by timers: needs only the UART pair",
                        "selftest": "one auto-started self-test",
                        "none": "no preconditions: READY as soon as it connects",
                    }.get(p, "")) for p in PRESETS], back]
        if which in ("edit", "del"):
            title = "EDIT PRECONDITION (staged)" if which == "edit" else "DELETE PRECONDITION (staged)"
            items = [MenuItem(title, group=True)]
            for i, row in enumerate(m.staged.rows()):
                label = f"{i} {row.get('label', '?'):<4} {row.get('src', '?')}"
                if which == "edit":
                    items.append(MenuItem(label, action=f"prompt:edit:{i}", hint=pre_spec(row)))
                else:
                    items.append(MenuItem(label, action=f"send_back:pre del {i}", hint=pre_spec(row)))
            if m.staged.n == 0:
                items.append(MenuItem("(no preconditions)", action="menu:back"))
            return items + [back]
        if which in ("start", "pass", "fail"):
            items = [MenuItem(f"{which.upper()} PRECONDITION (active)", group=True)]
            for i, row in enumerate(m.active.rows()):
                st = name(PRECOND, m.ds.pre[i]) if i < len(m.ds.pre) else "?"
                items.append(MenuItem(f"{i} {row.get('label', '?'):<4} {st}", cmd=f"{which} {i}",
                                      hint=describe_pre(row)))
            if m.active.n == 0:
                items.append(MenuItem("(no preconditions)", action="menu:back"))
            return items + [back]
        return [back]

    def _do_action(self, action: str) -> None:
        if action.startswith("send_back:"):
            self.send(action[len("send_back:"):])
            self._leave_submenu()
        elif action.startswith("prompt:"):
            self._leave_submenu()
            self._open_prompt(action[len("prompt:"):])
        else:
            super()._do_action(action)

    # -- state panel -------------------------------------------------------
    def _pre_attr(self, st: Optional[int]) -> int:
        if st == 2:
            return self.attr(C_OK, curses.A_BOLD)
        if st == 1:
            return self.attr(C_WARN, curses.A_BOLD)
        if st == 3:
            return self.attr(C_ERR, curses.A_BOLD)
        return 0

    def _draw_state(self) -> None:
        h, w, rx, _ = self._geom()
        m = self.model
        s = m.ds
        width = w - rx
        max_y = self.state_h          # last row of the panel (rows 1..state_h)
        y = 1
        self.put(y, rx, " DEVICE ", self.attr(C_HDR, curses.A_BOLD))
        if not s.seen:
            waited = m.connected_at and time.monotonic() - m.connected_at > 3.0
            msg = ("  no #DS record: is this the reference device (not the host emulator), with current firmware?"
                   if waited and not self.args.no_mon else "  (no data yet)")
            self.put(y, rx + 9, msg, self.attr(C_WARN) if waited else self.attr(C_DIM), width - 10)
        y += 1

        link = LINK.get(s.link, f"?{s.link}")
        link_attr = self.attr(C_OK, curses.A_BOLD) if s.link == 2 else (
            self.attr(C_ERR, curses.A_BOLD) if s.link >= 3 else self.attr(C_WARN, curses.A_BOLD))
        act = name(ACT_STATE, s.state)
        act_attr = self.attr(C_ERR, curses.A_BOLD) if s.state in (255, 8) else (
            self.attr(C_OK, curses.A_BOLD) if s.state in (3, 5, 7) else curses.A_BOLD)
        rem = "inf" if s.rem == 0xFF else str(s.rem)
        x = rx + 1
        self.put(y, x, "link ", 0); x += 5
        self.put(y, x, f"{link:<12}", link_attr); x += 13
        self.put(y, x, f"id {s.id:02x}   state ", 0); x += 14
        self.put(y, x, f"{act:<10}", act_attr); x += 11
        self.put(y, x, f"remaining {rem}   fault {bits(codec.FAULT_BITS, s.fault)}   "
                       f"last trigger {TRIGGER_SOURCES.get(s.trig, str(s.trig))}")
        y += 1

        host = "host: no HOST_STATE yet" if s.flight is None else (
            f"host: {name(FLIGHT, s.flight)}" + (f"  warn {bits(codec.WARN_BITS, s.warn)}" if s.warn else ""))
        mv = "-" if m.mv is None else f"{m.mv} mV"
        mass = "-" if s.mass is None else f"{s.mass} g"
        self.put(y, rx + 1, f"pins Pin3={s.pin3} Pin4={s.pin4}   motor-current {mv}   mass {mass}   {host}",
                 0, width - 2)
        y += 1

        age = (time.monotonic() - m.last_frame_t) if m.last_frame_t else None
        cfg = m.active.settings
        prof = (f"act={cfg.get('act', '?')} exec={cfg.get('exec', '?')}ms "
                f"enable={cfg.get('enable', '?')}ms disable={cfg.get('disable', '?')}ms") if cfg else "(no listing yet)"
        self.put(y, rx + 1, f"last frame {f'{age:.1f}s ago' if age is not None else 'never'}   profile: {prof}",
                 self.attr(C_DIM), width - 2)
        y += 1

        me = m.me()
        osd = me.osd if me is not None else {}
        banner = osd.get(codec.ACT_DISPLAY_BANNER_MIN)
        self.put(y, rx, " PRECONDITIONS (active) ", self.attr(C_HDR, curses.A_BOLD))
        if banner:
            self.put(y, rx + 25, f'osd banner "{banner}"', self.attr(C_DIM))
        y += 1
        y = self._draw_pre_rows(y, max_y - (2 if s.dirty else 0), rx, width, m.active.rows(), s.pre, osd)
        if s.dirty and y <= max_y:
            self.put(y, rx, " STAGED - not applied (apply / revert) ", self.attr(C_WARN, curses.A_BOLD))
            st = m.staged.settings
            if st and st != cfg:
                self.put(y, rx + 40, " ".join(f"{k}={v}" for k, v in st.items()), self.attr(C_WARN))
            y += 1
            self._draw_pre_rows(y, max_y, rx, width, m.staged.rows(), None, {})

    def _draw_pre_rows(self, y: int, max_y: int, rx: int, width: int, rows, states, osd) -> int:
        if not rows and y <= max_y:
            self.put(y, rx + 1, "(none)", self.attr(C_DIM))
            return y + 1
        for i, row in enumerate(rows):
            if y > max_y:
                break
            if y == max_y and i < len(rows) - 1:
                self.put(y, rx + 1, f"... {len(rows) - i} more (enlarge the terminal)", self.attr(C_DIM))
                return y + 1
            x = rx + 1
            self.put(y, x, f"{i:>2} {row.get('label', '?'):<4} ", curses.A_BOLD); x += 8
            if states is not None:
                st = states[i] if i < len(states) else None
                self.put(y, x, f"{name(PRECOND, st) if st is not None else '-':<11}", self._pre_attr(st)); x += 12
            text = describe_pre(row) if row else "?"
            if osd.get(i):
                text += f'   osd "{osd[i]}"'
            self.put(y, x, text, 0, width - (x - rx) - 1)
            y += 1
        return y


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------


def main() -> int:
    ap = argparse.ArgumentParser(description="curses dashboard for the APEX reference device")
    add_link_args(ap)
    ap.add_argument("--profile", metavar="FILE",
                    help="stage and apply this saved profile on connect (also the default save/load path)")
    ap.add_argument("--swap", action="store_true",
                    help="send `uart swap on` on connect (straight-through APEX UART cable)")
    # Own directory, so the host tools' `--replay logdump` finds only host sessions.
    ap.set_defaults(log_dir=os.path.join("logdump", "device"))
    ap.add_argument("--replay", metavar="FILE|DIR",
                    help="drive the UI from a session log instead of hardware (a directory = its newest .log)")
    ap.add_argument("--speed", type=float, default=1.0, help="replay speed multiplier")
    ap.add_argument("--loop", action="store_true", help="loop the replay file")
    ap.add_argument("--ascii", action="store_true", help="ASCII-only glyphs")
    ap.add_argument("--raw", action="store_true", help="start the feed in raw byte-stream view")
    ap.add_argument("--quiet", action="store_true",
                    help="start quiet: heartbeats, HOST_STATE and VERSION_BEACONs hidden, repeated STATUS folded (`b` toggles)")
    args = ap.parse_args()
    args.walks_dir = []      # the shared shell's conformance-walk menu is host-only
    resolve_relative_paths(args, ("log", "log_dir", "replay", "profile"))
    os.environ.setdefault("ESCDELAY", "25")

    if args.replay and os.path.isdir(args.replay):
        logs = sorted(glob.glob(os.path.join(args.replay, "*.log")), key=os.path.getmtime)
        if not logs:
            sys.stderr.write(f"no .log files in {args.replay}\n")
            return 2
        args.replay = logs[-1]

    locale.setlocale(locale.LC_ALL, "")
    if args.replay:
        link = ReplayLink(args.replay, speed=args.speed, loop=args.loop)
    else:
        try:
            link, _ = open_link(args, role="device", log_prefix="apex_device")
        except (RuntimeError, OSError) as e:
            sys.stderr.write(f"{e}\n")
            return 1

    def _run(stdscr):
        DeviceApp(stdscr, link, args).run()

    try:
        curses.wrapper(_run)
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
