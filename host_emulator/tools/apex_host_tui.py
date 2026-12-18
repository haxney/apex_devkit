#!/usr/bin/env python3
"""Curses dashboard for the APEX host emulator over its ST-Link VCP.

Left: menu of host actions. Top right: live host model + discovered devices.
Bottom right: decoded APEX traffic, both directions. Puts the board in `mon on`.

    bazel run //host_emulator/tools:apex_host_tui -- [--port DEV] [--log F] [--replay F]
    python3 apex_host_tui.py                      # same, with system Python + pyserial

Each session is logged to logdump/apex_host_<stamp>.log; `--replay logdump` replays the newest.

Keys: Up/Down Enter Tab  Esc/Left back  : raw REPL  h host-TX  x view  p pause  c clear  a abort walk  ? help  q quit
"""

from __future__ import annotations

import argparse
import curses
import glob
import locale
import os
import sys
import time
from collections import deque
from dataclasses import dataclass
from typing import Callable, Deque, List, Optional, Tuple

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import apex_codec as codec  # noqa: E402
from apex_codec import ACT_STATE, FLIGHT, PRECOND, bits, name  # noqa: E402
from apex_model import FeedEntry, Model, collapse_status, drain, is_keepalive  # noqa: E402
from apex_walk import WalkError  # noqa: E402
from apex_walk_runner import WalkRunner, default_walks_dir, format_report, list_profiles, resolve_walk_path  # noqa: E402
from serial_link import ReplayLink, add_link_args, open_link, resolve_relative_paths  # noqa: E402

MIN_W, MIN_H = 100, 30
MENU_W = 28  # recomputed from the longest label at import time (see below)
STATE_H = 12
FEED_MAX = 2000

# ---------------------------------------------------------------------------
# Menu
# ---------------------------------------------------------------------------


@dataclass
class MenuItem:
    label: str
    cmd: Optional[str] = None       # direct REPL command
    prompt: Optional[str] = None    # prompt kind (see App._open_prompt)
    action: Optional[str] = None    # local UI action (see App.activate)
    submenu: Optional[str] = None   # opens a generated child menu
    hint: str = ""                  # bottom-line help when selected
    group: bool = False


MENU: List[MenuItem] = [
    MenuItem("HOST STATE (flight)", group=True),
    MenuItem("UNKNOWN", cmd="flight unknown"),
    MenuItem("STANDBY", cmd="flight standby"),
    MenuItem("PROPS_ON_GND", cmd="flight gnd"),
    MenuItem("PROPS_ON_FLYING", cmd="flight flying"),
    MenuItem("FAULT", cmd="flight fault"),
    MenuItem("THROTTLE", group=True),
    MenuItem("throttle <pct>", prompt="throttle"),
    MenuItem("throttle 0", cmd="throttle 0"),
    MenuItem("throttle 60", cmd="throttle 60"),
    MenuItem("STAGE / ARM / POWER", group=True),
    MenuItem("stage standby", cmd="stage standby"),
    MenuItem("stage gnd", cmd="stage gnd"),
    MenuItem("stage throttle", cmd="stage throttle"),
    MenuItem("stage flying", cmd="stage flying"),
    MenuItem("arm", cmd="arm"),
    MenuItem("disarm", cmd="disarm"),
    MenuItem("power <W>", prompt="power"),
    MenuItem("DEVICE", group=True),
    MenuItem("start <dev> <idx>", prompt="start"),
    MenuItem("enable <dev>", prompt="enable"),
    MenuItem("disable <dev>", prompt="disable"),
    MenuItem("trigger <dev>", prompt="trigger"),
    MenuItem("display <dev>", prompt="display"),
    MenuItem("phys <dev>", prompt="phys"),
    MenuItem("osd (all devices)", cmd="osd"),
    MenuItem("AUTOMATION", group=True),
    MenuItem("auto on", cmd="auto on"),
    MenuItem("auto off", cmd="auto off"),
    MenuItem("conformance walk  >", submenu="walk", hint="scripted walks from tools/walks/, or the firmware built-in run"),
    MenuItem("reset", cmd="reset"),
    MenuItem("RIG / DIAG", group=True),
    MenuItem("gpio 3 = 0", cmd="gpio 3 0"),
    MenuItem("gpio 3 = 1", cmd="gpio 3 1"),
    MenuItem("gpio 4 = 0", cmd="gpio 4 0"),
    MenuItem("gpio 4 = 1", cmd="gpio 4 1"),
    MenuItem("aout <mV|auto|raw n>", prompt="aout"),
    MenuItem("aout auto", cmd="aout auto"),
    MenuItem("mon mask <hex>", prompt="mask"),
    MenuItem("diag snapshot", cmd="diag"),
    MenuItem("status", cmd="status"),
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

# Sized from the longest label (+ mark, state marker, gap, scroll-indicator column) so nothing clips.
MENU_W = max(MENU_W, max(len(i.label) for i in MENU) + 4 + 4)

HELP_LINES = [
    "Up/Down      move selection (menu) / scroll (feed)",
    "PgUp/PgDn    scroll feed by a page",
    "Enter        run the selected menu item",
    "Tab / Left / Right   switch focus menu <-> feed",
    ":            type a raw REPL command",
    "h            hide / show host->device (TX) frames",
    "b            quiet: hide heartbeats, HOST_STATE and beacons (both directions)",
    "             and fold an unchanged STATUS stream into one line (xN = repeats)",
    "a            abort the running conformance walk",
    "s            save a conformance-walk report (verdict + counts + full log)",
    "Esc / Left   leave a submenu (e.g. the conformance-walk list)",
    "x            cycle feed view: decoded -> decoded+hex -> raw byte stream",
    "             (also under the VIEW menu group, with h / p / c)",
    "             (raw shows each frame's wire bytes incl. the 0x00 delimiter;",
    "              log/REPL lines are hidden there; --raw starts in that view)",
    "p            pause / resume the feed (model keeps updating)",
    "c            clear the feed",
    "End          jump to newest",
    "q            quit (sends `mon off` first)",
    "",
    "Items with <args> open an input prompt on Enter (device id defaults",
    "to the first discovered device). Others send the command at once.",
    "Flight-state items send `flight <x>` (raw HOST_STATE only).",
    "Stage items also set armed / throttle / power together.",
    "GPIO overrides have no `auto` command; the next `stage` clears them.",
]


# ---------------------------------------------------------------------------
# App
# ---------------------------------------------------------------------------

C_RX, C_TX, C_EVT, C_ERR, C_TITLE, C_DIM, C_SEL, C_HDR, C_OK, C_WARN, C_WALK = range(1, 12)


class App:
    # Overridable by a subclass that reuses this shell for another board.
    TITLE = " APEX host monitor"
    MENU_ITEMS = MENU
    HELP = HELP_LINES
    STATE_H = STATE_H
    PROMPT_MAX = 80

    def make_model(self) -> Model:
        return Model()

    @property
    def state_h(self) -> int:
        """Rows of the state panel above the traffic feed."""
        return self.STATE_H

    def __init__(self, stdscr, link, args) -> None:
        self.scr = stdscr
        self.link = link
        self.args = args
        self.model = self.make_model()
        self.feed: Deque[FeedEntry] = deque(maxlen=FEED_MAX)
        self.pending_while_paused: List[FeedEntry] = []
        self.show_tx = True
        self.hide_keepalive = bool(getattr(args, "quiet", False))  # `b`: beacons / heartbeats / HOST_STATE
        self.views = ("decoded", "hex", "raw")
        self.view = "raw" if args.raw else "decoded"
        self.paused = False
        self.focus = "menu"
        self.menu: List[MenuItem] = self.MENU_ITEMS
        # Sized from the longest label (+ mark, state marker, gap, scroll column).
        self.menu_w = max(MENU_W, max(len(i.label) for i in self.menu) + 4 + 4)
        self.menu_stack: List[Tuple[List[MenuItem], int, int]] = []
        self.sel = 1
        self.menu_top = 0
        self.walk = WalkRunner(link, self.model, no_mon=args.no_mon)
        self.walk_dirs = [*args.walks_dir, default_walks_dir()]
        self._walk_was_running = False
        self.scroll = 0                # rows scrolled up from the newest
        self.prompt: Optional[dict] = None
        self.help = False
        self.msg = ""
        self.msg_until = 0.0
        self.dirty = True
        self.last_draw = 0.0
        self.quit = False
        utf8 = "utf-8" in (locale.getpreferredencoding(False) or "").lower()
        self.arrow_rx = "D→H" if utf8 and not args.ascii else "D>H"
        self.arrow_tx = "H→D" if utf8 and not args.ascii else "H>D"
        self.colors = False

    # -- setup -------------------------------------------------------------
    def setup(self) -> None:
        curses.curs_set(0)
        self.scr.keypad(True)
        self.scr.timeout(50)
        if curses.has_colors():
            curses.start_color()
            try:
                curses.use_default_colors()
                bg = -1
            except curses.error:
                bg = curses.COLOR_BLACK
            pairs = {
                C_RX: curses.COLOR_CYAN, C_TX: curses.COLOR_YELLOW, C_EVT: curses.COLOR_GREEN,
                C_ERR: curses.COLOR_RED, C_TITLE: curses.COLOR_WHITE, C_DIM: curses.COLOR_WHITE,
                C_SEL: curses.COLOR_BLACK, C_HDR: curses.COLOR_MAGENTA, C_OK: curses.COLOR_GREEN,
                C_WARN: curses.COLOR_YELLOW, C_WALK: curses.COLOR_MAGENTA,
            }
            for pid, fg in pairs.items():
                if pid == C_SEL:
                    curses.init_pair(pid, curses.COLOR_BLACK, curses.COLOR_CYAN)
                elif pid == C_TITLE:
                    curses.init_pair(pid, curses.COLOR_BLACK, curses.COLOR_WHITE)
                else:
                    curses.init_pair(pid, fg, bg)
            self.colors = True

    def attr(self, pid: int, extra: int = 0) -> int:
        if not self.colors:
            fallback = {C_TITLE: curses.A_REVERSE, C_SEL: curses.A_REVERSE, C_DIM: curses.A_DIM,
                        C_HDR: curses.A_BOLD, C_ERR: curses.A_BOLD, C_WALK: curses.A_BOLD}
            return fallback.get(pid, 0) | extra
        return curses.color_pair(pid) | extra

    def put(self, y: int, x: int, text: str, attr: int = 0, width: Optional[int] = None) -> None:
        h, w = self.scr.getmaxyx()
        if y < 0 or y >= h or x >= w:
            return
        if width is None:
            width = w - x
        width = min(width, w - x)
        if width <= 0:
            return
        s = text[:width]
        try:
            self.scr.addstr(y, x, s, attr)
        except curses.error:
            pass  # bottom-right corner write raises; harmless

    def flash(self, text: str, secs: float = 2.5) -> None:
        self.msg = text
        self.msg_until = time.monotonic() + secs
        self.dirty = True

    def _save_report(self) -> None:
        """Write a downloadable conformance report for the most recent walk: verdict,
        pass/fail counts, then the full run log (from the session log, sliced to this
        walk; or the on-screen feed if there is no log file)."""
        status = self.walk.status
        if status.state not in ("PASSED", "FAILED", "ABORTED"):
            self.flash("no finished walk to save a report for")
            return
        log_lines: List[str] = []
        logf = getattr(getattr(self.link, "_log", None), "name", None)
        if logf:
            try:
                with open(logf, encoding="utf-8") as fh:
                    raw = fh.read().splitlines()
                starts = [i for i, ln in enumerate(raw) if "[walk] start" in ln]
                log_lines = raw[starts[-1]:] if starts else raw
            except OSError:
                log_lines = []
        if not log_lines:
            log_lines = [f"{time.strftime('%H:%M:%S', time.localtime(e.wall))}"
                         f".{int((e.wall % 1) * 1000):03d} {e.kind} {e.text}" for e in self.feed]
        out = os.path.join(self.args.log_dir or "logdump",
                           f"walk-{status.name or 'run'}-{time.strftime('%Y%m%d-%H%M%S')}.txt")
        try:
            os.makedirs(os.path.dirname(os.path.abspath(out)) or ".", exist_ok=True)
            with open(out, "w", encoding="utf-8") as fh:
                fh.write(format_report(status, self.walk.checks, log_lines))
            self.flash(f"saved report -> {out}")
        except OSError as e:
            self.flash(f"report save failed: {e}")

    # -- commands ----------------------------------------------------------
    def send(self, cmd: str) -> None:
        self.link.send(cmd)
        self.flash(f"sent: {cmd}", 1.5)

    def _open_prompt(self, kind: str) -> None:
        m = self.model
        first = m.first_dev()
        dev_default = str(first) if first is not None else ""

        def int_in(lo: int, hi: int) -> Callable[[str], Optional[int]]:
            def f(s: str) -> Optional[int]:
                try:
                    v = int(s, 0)
                except ValueError:
                    return None
                return v if lo <= v <= hi else None
            return f

        def dev_cmd(verb: str):
            def submit(s: str) -> Tuple[Optional[str], Optional[str]]:
                v = int_in(2, 254)(s.strip())
                if v is None:
                    return None, "device id must be 2..254"
                return f"{verb} {v}", None
            return submit

        specs = {
            "throttle": ("throttle % (0-100)", str(m.host.thr),
                         lambda s: (f"throttle {int_in(0, 100)(s)}", None) if int_in(0, 100)(s) is not None else (None, "0..100")),
            "power": ("power W (0-60000)", str(m.host.power),
                      lambda s: (f"power {int_in(0, 60000)(s)}", None) if int_in(0, 60000)(s) is not None else (None, "0..60000")),
            "start": ("start <dev> <precond idx>", f"{dev_default} 0".strip(), self._submit_start),
            "enable": ("enable <dev>", dev_default, dev_cmd("enable")),
            "disable": ("disable <dev>", dev_default, dev_cmd("disable")),
            "trigger": ("trigger <dev>", dev_default, dev_cmd("trigger")),
            "display": ("display <dev>", dev_default, dev_cmd("display")),
            "phys": ("phys <dev>", dev_default, dev_cmd("phys")),
            "aout": ("aout <mV 0-3300 | auto | raw <code>>", "", self._submit_aout),
            "mask": ("mon mask <hex> (ff=all, f7=hide HMI, 06=CFG+ACT)", f"{m.host.mask:02x}", self._submit_mask),
            "raw": ("apex>", "", lambda s: (s.strip(), None) if s.strip() else (None, "empty")),
            "walk_path": ("walk profile (path or stem)", default_walks_dir() + os.sep, self._submit_walk_path),
        }
        label, default, submit = specs[kind]
        self.prompt = {"label": label, "buf": default, "submit": submit, "err": ""}
        curses.curs_set(1)
        self.dirty = True

    def _submit_walk_path(self, s: str) -> Tuple[Optional[Callable[[], None]], Optional[str]]:
        path = resolve_walk_path(s.strip(), self.walk_dirs) if s.strip() else None
        if path is None:
            return None, "not found"
        return (lambda: self._start_walk(path)), None

    @staticmethod
    def _submit_start(s: str) -> Tuple[Optional[str], Optional[str]]:
        parts = s.split()
        if len(parts) != 2:
            return None, "need: <dev> <idx>"
        try:
            dev, idx = int(parts[0], 0), int(parts[1], 0)
        except ValueError:
            return None, "integers please"
        if not 2 <= dev <= 254 or not 0 <= idx <= 15:
            return None, "dev 2..254, idx 0..15"
        return f"start {dev} {idx}", None

    @staticmethod
    def _submit_aout(s: str) -> Tuple[Optional[str], Optional[str]]:
        s = s.strip()
        if s == "auto":
            return "aout auto", None
        parts = s.split()
        if len(parts) == 2 and parts[0] == "raw":
            try:
                v = int(parts[1], 0)
            except ValueError:
                return None, "raw <code 0..4095>"
            return (f"aout raw {v}", None) if 0 <= v <= 4095 else (None, "code 0..4095")
        try:
            v = int(s, 0)
        except ValueError:
            return None, "mV 0..3300 | auto | raw <code>"
        return (f"aout {v}", None) if 0 <= v <= 3300 else (None, "mV 0..3300")

    @staticmethod
    def _submit_mask(s: str) -> Tuple[Optional[str], Optional[str]]:
        s = s.strip().lower().replace("0x", "")
        try:
            v = int(s, 16)
        except ValueError:
            return None, "two hex digits"
        if not 0 <= v <= 0xFF:
            return None, "00..ff"
        return f"mon mask {v:02x}", None

    def activate(self) -> None:
        item = self.menu[self.sel]
        if item.group:
            return
        if item.cmd:
            self.send(item.cmd)
        elif item.prompt:
            self._open_prompt(item.prompt)
        elif item.submenu:
            self._enter_submenu(item.submenu)
        elif item.action:
            self._do_action(item.action)

    def _do_action(self, action: str) -> None:
        if action.startswith("view:"):
            self._set_view(action[5:])
        elif action == "menu:back":
            self._leave_submenu()
        elif action.startswith("walk:start:"):
            self._start_walk(action[len("walk:start:"):])
        elif action == "walk:abort":
            self._abort_walk()
        elif action == "walk:rescan":
            self.menu = self._submenu("walk")
            self.flash("rescanned " + ", ".join(self.walk_dirs))
        elif action == "toggle_tx":
            self._toggle_tx()
        elif action == "toggle_keepalive":
            self._toggle_keepalive()
        elif action == "toggle_pause":
            self._toggle_pause()
        elif action == "clear":
            self._clear_feed()

    # -- submenus ----------------------------------------------------------
    def _submenu(self, name: str) -> List[MenuItem]:
        if name != "walk":
            return [MenuItem("< back", action="menu:back")]
        items = [MenuItem("CONFORMANCE WALK", group=True)]
        if self.walk.running:
            items.append(MenuItem("abort walk (running)", action="walk:abort", hint="stop the current walk (also key a)"))
        for p in list_profiles(self.walk_dirs):
            items.append(MenuItem(p.stem[:self.menu_w - 6], action=f"walk:start:{p.path}", hint=p.doc or p.path))
        items += [
            MenuItem("run from path...", prompt="walk_path", hint="path or stem of a walk profile"),
            MenuItem("firmware built-in run", cmd="run", hint="the emulator's own fixed walk"),
            MenuItem("rescan walks/", action="walk:rescan", hint=" ; ".join(self.walk_dirs)),
            MenuItem("< back", action="menu:back"),
        ]
        return items

    def _enter_submenu(self, name: str) -> None:
        self.menu_stack.append((self.menu, self.sel, self.menu_top))
        self.menu = self._submenu(name)
        self.sel, self.menu_top = 1, 0
        self.dirty = True

    def _leave_submenu(self) -> None:
        if self.menu_stack:
            self.menu, self.sel, self.menu_top = self.menu_stack.pop()
            self.dirty = True

    def _start_walk(self, path: str) -> None:
        if self.walk.running:
            self.flash("walk already running - abort first (a)")
            return
        try:
            info = self.walk.start(path)
        except WalkError as e:
            self.flash(str(e), 5.0)
            return
        self.flash(f"walk started: {info.stem}")
        if self.menu_stack:
            self.menu = self._submenu("walk")  # shows the abort item
        self.scroll = 0

    def _abort_walk(self) -> None:
        if not self.walk.running:
            self.flash("no walk running")
            return
        self.walk.abort()
        self.flash("aborting walk...")

    def _set_view(self, view: str) -> None:
        self.view = view
        self.scroll = 0
        self.flash(f"view: {self.view}")

    def _toggle_tx(self) -> None:
        self.show_tx = not self.show_tx
        self.flash("host TX " + ("shown" if self.show_tx else "hidden"))

    def _toggle_keepalive(self) -> None:
        self.hide_keepalive = not self.hide_keepalive
        self.flash("heartbeats/HOST_STATE/beacons " + ("hidden" if self.hide_keepalive else "shown"))

    def _toggle_pause(self) -> None:
        self.paused = not self.paused
        if not self.paused:
            self.feed.extend(self.pending_while_paused)
            self.pending_while_paused.clear()
            self.scroll = 0
        self.flash("feed " + ("PAUSED" if self.paused else "resumed"))

    def _clear_feed(self) -> None:
        self.feed.clear()
        self.pending_while_paused.clear()
        self.scroll = 0

    def _menu_label(self, item: MenuItem) -> str:
        """Label plus live state for view/toggle items: (*) active view, [x] on."""
        if item.action and item.action.startswith("view:"):
            return ("(*) " if self.view == item.action[5:] else "( ) ") + item.label
        if item.action == "toggle_tx":
            return ("[x] " if self.show_tx else "[ ] ") + item.label
        if item.action == "toggle_keepalive":
            return ("[ ] " if self.hide_keepalive else "[x] ") + item.label
        if item.action == "toggle_pause":
            return ("[x] " if self.paused else "[ ] ") + item.label
        return item.label

    # -- input -------------------------------------------------------------
    def handle_key(self, ch: int) -> None:
        if ch == curses.KEY_RESIZE:
            self.dirty = True
            return
        if self.help:
            self.help = False
            self.dirty = True
            return
        if self.prompt is not None:
            self._prompt_key(ch)
            return
        if ch in (ord("q"), ord("Q")):
            self.quit = True
        elif ch == ord("?"):
            self.help = True
        elif ch == ord(":"):
            self._open_prompt("raw")
        elif ch == ord("h"):
            self._toggle_tx()
        elif ch == ord("b"):
            self._toggle_keepalive()
        elif ch == ord("x"):
            self._set_view(self.views[(self.views.index(self.view) + 1) % len(self.views)])
        elif ch == ord("p"):
            self._toggle_pause()
        elif ch == ord("c"):
            self._clear_feed()
        elif ch == ord("a"):
            self._abort_walk()
        elif ch in (ord("s"), ord("S")):
            self._save_report()
        elif self.focus == "menu" and self.menu_stack and ch in (27, curses.KEY_LEFT):
            self._leave_submenu()
        elif ch in (9, curses.KEY_LEFT, curses.KEY_RIGHT, curses.KEY_BTAB):
            self.focus = "feed" if self.focus == "menu" else "menu"
        elif ch == curses.KEY_END:
            self.scroll = 0
        elif self.focus == "menu":
            if ch == curses.KEY_UP:
                self._move_sel(-1)
            elif ch == curses.KEY_DOWN:
                self._move_sel(+1)
            elif ch == curses.KEY_PPAGE:
                self._move_sel(-8)
            elif ch == curses.KEY_NPAGE:
                self._move_sel(+8)
            elif ch in (10, 13, curses.KEY_ENTER):
                self.activate()
        else:
            feed_h = self._geom()[3]
            if ch == curses.KEY_UP:
                self.scroll += 1
            elif ch == curses.KEY_DOWN:
                self.scroll = max(0, self.scroll - 1)
            elif ch == curses.KEY_PPAGE:
                self.scroll += max(1, feed_h - 1)
            elif ch == curses.KEY_NPAGE:
                self.scroll = max(0, self.scroll - max(1, feed_h - 1))
            elif ch in (10, 13, curses.KEY_ENTER):
                self.scroll = 0
        self.dirty = True

    def _move_sel(self, delta: int) -> None:
        n = len(self.menu)
        i = self.sel
        step = 1 if delta > 0 else -1
        for _ in range(abs(delta)):
            j = i + step
            while 0 <= j < n and self.menu[j].group:
                j += step
            if 0 <= j < n:
                i = j
            else:
                break
        self.sel = i

    def _prompt_key(self, ch: int) -> None:
        p = self.prompt
        assert p is not None
        if ch == 27:  # Esc
            self.prompt = None
            curses.curs_set(0)
        elif ch in (10, 13, curses.KEY_ENTER):
            cmd, err = p["submit"](p["buf"])
            if err:
                p["err"] = err
            else:
                self.prompt = None
                curses.curs_set(0)
                if callable(cmd):
                    cmd()
                elif cmd is not None:
                    self.send(cmd)
        elif ch in (curses.KEY_BACKSPACE, 127, 8):
            p["buf"] = p["buf"][:-1]
            p["err"] = ""
        elif ch == 21:  # Ctrl-U
            p["buf"] = ""
        elif 32 <= ch < 127:
            if len(p["buf"]) < self.PROMPT_MAX:
                p["buf"] += chr(ch)
            p["err"] = ""
        self.dirty = True

    # -- ingest ------------------------------------------------------------
    def pump(self) -> None:
        entries = drain(self.link.lines, self.model)
        for entry in entries:
            if self.paused:
                self.pending_while_paused.append(entry)
            else:
                self.feed.append(entry)
        if len(self.pending_while_paused) > FEED_MAX:
            del self.pending_while_paused[:-FEED_MAX]
        if entries or not self.link.lines.empty():
            self.dirty = True

    # -- geometry ----------------------------------------------------------
    def _geom(self) -> Tuple[int, int, int, int]:
        """(height, width, right-pane x, feed height)."""
        h, w = self.scr.getmaxyx()
        rx = self.menu_w + 1
        feed_h = h - 2 - self.state_h - 1
        return h, w, rx, feed_h

    # -- draw --------------------------------------------------------------
    def draw(self) -> None:
        self.scr.erase()
        h, w = self.scr.getmaxyx()
        if h < MIN_H or w < MIN_W:
            msg = f"terminal too small: {w}x{h}, need {MIN_W}x{MIN_H}"
            self.put(max(0, h // 2), max(0, (w - len(msg)) // 2), msg, self.attr(C_ERR, curses.A_BOLD))
            self.scr.refresh()
            return
        self._draw_title(w)
        self._draw_menu(h)
        self._draw_state()
        self._draw_feed_header()
        self._draw_feed()
        self._draw_bottom(h, w)
        if self.help:
            self._draw_help(h, w)
        self.scr.refresh()

    def _draw_title(self, w: int) -> None:
        m = self.model
        mon = "ON" if m.host.mon_on else ("off" if m.host.mon_seen else "?")
        link = "LINK" if getattr(self.link, "connected", False) else "NO LINK"
        parts = [
            self.TITLE, self.link.port_name, f"board={m.host.board}", f"mon:{mon}",
            "tx:" + ("shown" if self.show_tx else "hidden"), f"view:{self.view}",
        ]
        if self.hide_keepalive:
            parts.append("quiet")
        if self.paused:
            parts.append("[PAUSED]")
        if self.walk.running:
            parts.append("[WALK]")
        left = "  ".join(parts)
        right = f"{link}  rx {m.rx_rate():.0f}/s  frames rx={m.rx_total} tx={m.tx_total} bad={m.bad_total}  ?:help "
        self.put(0, 0, " " * w, self.attr(C_TITLE))
        self.put(0, 0, left, self.attr(C_TITLE, curses.A_BOLD))
        self.put(0, max(len(left) + 2, w - len(right)), right, self.attr(C_TITLE))

    def _draw_menu(self, h: int) -> None:
        top, bottom = 1, h - 2
        rows = bottom - top
        # vertical separator
        for y in range(top, bottom + 1):
            self.put(y, self.menu_w, "│" if not self.args.ascii else "|", self.attr(C_DIM))
        # keep selection visible
        if self.sel < self.menu_top:
            self.menu_top = self.sel
        elif self.sel >= self.menu_top + rows:
            self.menu_top = self.sel - rows + 1
        self.menu_top = max(0, min(self.menu_top, max(0, len(self.menu) - rows)))
        for i in range(rows):
            idx = self.menu_top + i
            if idx >= len(self.menu):
                break
            item = self.menu[idx]
            y = top + i
            if item.group:
                self.put(y, 0, f" {item.label}", self.attr(C_HDR, curses.A_BOLD), self.menu_w)
            elif idx == self.sel:
                mark = ">" if self.focus == "menu" else " "
                self.put(y, 0, f"{mark} {self._menu_label(item):<{self.menu_w - 3}}", self.attr(C_SEL, curses.A_BOLD if self.focus == "menu" else 0), self.menu_w - 1)
            else:
                self.put(y, 0, f"  {self._menu_label(item)}", 0, self.menu_w)
        if len(self.menu) > rows:
            if self.menu_top > 0:
                self.put(top, self.menu_w - 1, "▲" if not self.args.ascii else "^", self.attr(C_DIM))
            if self.menu_top + rows < len(self.menu):
                self.put(bottom, self.menu_w - 1, "▼" if not self.args.ascii else "v", self.attr(C_DIM))

    def _draw_state(self) -> None:
        h, w, rx, _ = self._geom()
        m = self.model
        hs = m.host
        y = 1
        width = w - rx
        self.put(y, rx, " HOST ", self.attr(C_HDR, curses.A_BOLD))
        src = "" if hs.source == "mon" else ("  (from status text)" if hs.source == "text" else "  (no data yet)")
        self.put(y, rx + 7, src, self.attr(C_DIM))
        y += 1
        armed = "ARMED" if hs.armed else "disarmed"
        fl = name(FLIGHT, hs.flight)
        fl_attr = self.attr(C_ERR, curses.A_BOLD) if hs.flight == 255 else (
            self.attr(C_OK, curses.A_BOLD) if hs.flight == 3 else curses.A_BOLD)
        x = rx + 1
        self.put(y, x, "flight ", 0); x += 7
        self.put(y, x, f"{fl:<16}", fl_attr); x += 17
        self.put(y, x, f"{armed:<9}", self.attr(C_WARN, curses.A_BOLD) if hs.armed else 0); x += 10
        self.put(y, x, f"throttle {hs.thr:>3}%   power {hs.power:>5} W   auto-fire {'on' if hs.auto else 'off'}   run {'ACTIVE' if hs.run else '-'}")
        y += 1
        self.put(y, rx + 1, f"aout {hs.aout:<6} {hs.mv:>4} mV   gpio Pin3={hs.gpio3:<4} Pin4={hs.gpio4:<4}   "
                            f"mon mask=0x{hs.mask:02x}" + (f"  rx_ovf={hs.rx_ovf} masked={hs.masked}" if (hs.rx_ovf or hs.masked) else "")
                            + (f"  ring_ovf={hs.ring_ovf}" if hs.ring_ovf else "") + (f"  bp={hs.bp}" if hs.bp else ""))
        y += 1
        age = (time.monotonic() - m.last_frame_t) if m.last_frame_t else None
        age_s = f"{age:.1f}s ago" if age is not None else "never"
        warn = ""
        if getattr(self.link, "connected", False) and not hs.mon_seen and not self.args.no_mon and m.connected_at \
                and time.monotonic() - m.connected_at > 3.0:
            warn = "   firmware did not answer `mon on` (old build? panel relies on text only)"
        self.put(y, rx + 1, f"last frame {age_s}" + warn, self.attr(C_WARN) if warn else self.attr(C_DIM))
        y += 1
        self._draw_walk_line(y, rx + 1, width - 2)
        y += 1
        self.put(y, rx, " DEVICES ", self.attr(C_HDR, curses.A_BOLD))
        y += 1
        max_y = 1 + self.state_h - 1
        if not m.devs:
            self.put(y, rx + 1, "(none discovered yet)", self.attr(C_DIM))
        for dev_id in sorted(m.devs):
            if y > max_y:
                break
            d = m.devs[dev_id]
            st_attr = 0
            if d.status == "CONNECTED":
                st_attr = self.attr(C_OK, curses.A_BOLD)
            elif d.status in ("FAULT", "EXPENDED"):
                st_attr = self.attr(C_ERR, curses.A_BOLD)
            x = rx + 1
            self.put(y, x, f"dev {dev_id:02x} ", curses.A_BOLD); x += 7
            self.put(y, x, f"{d.status:<11}", st_attr); x += 12
            self.put(y, x, f"{d.cls:<4}", 0); x += 5
            act = name(ACT_STATE, d.act_state) if d.act_state is not None else "-"
            a_attr = self.attr(C_ERR, curses.A_BOLD) if d.act_state == 255 else (
                self.attr(C_OK, curses.A_BOLD) if d.act_state in (3, 5, 7) else 0)
            self.put(y, x, f"{act:<10}", a_attr); x += 11
            rem = "-" if d.remaining is None else ("inf" if d.remaining == 0xFF else str(d.remaining))
            extra = f"rem={rem} fault={bits(codec.FAULT_BITS, d.fault)}"
            if d.mass_g is not None:
                extra += f" mass={d.mass_g}g"
            if d.name:
                extra += f' "{d.name}"'
            self.put(y, x, extra)
            y += 1
            if y > max_y:
                break
            if d.precond or d.cap:
                pre = "  ".join(f"p{i}={name(PRECOND, s)}" for i, s in enumerate(d.precond))
                if d.n_inferred and d.precond:
                    pre += "  (n inferred)"
                if d.cap and d.cap.hostcond:
                    pre += "   cond: " + " ".join(
                        f"p{i}<-{name(codec.HOST_COND, c)}" + (f"({prm})" if prm else "") + ("*" if a else "")
                        for i, c, prm, a in d.cap.hostcond)
                if d.cap and d.cap.gpio:
                    pre += "   gpio: " + " ".join(f"p{i}<-Pin{p}/{'hi' if hi else 'lo'}" for i, p, hi in d.cap.gpio)
                self.put(y, rx + 8, pre, 0, width - 9)
                y += 1
            if y > max_y:
                break
            osd = [(t, s) for t, s in sorted(d.osd.items()) if s]
            if osd:
                txt = "  ".join(f"{codec.display_target(t)}:\"{s}\"" for t, s in osd)
                self.put(y, rx + 8, "osd " + txt, self.attr(C_DIM), width - 9)
                y += 1

    def _draw_feed_header(self) -> None:
        """Separator under the state panel, carrying the feed title."""
        _, w, rx, _ = self._geom()
        sep_y = 1 + self.state_h
        self.put(sep_y, rx, ("─" if not self.args.ascii else "-") * (w - rx), self.attr(C_DIM))
        title = " TRAFFIC " + ("(device->host + host->device)" if self.show_tx else "(device->host only)") + " "
        self.put(sep_y, rx + 1, title, self.attr(C_HDR, curses.A_BOLD))
        if self.focus == "feed":
            self.put(sep_y, rx + 1 + len(title), "[focus] ", self.attr(C_SEL))

    def _draw_walk_line(self, y: int, x: int, width: int) -> None:
        st = self.walk.status
        if st.state == "IDLE":
            self.put(y, x, "WALK  -   (AUTOMATION > conformance walk)", self.attr(C_DIM), width)
            return
        now = time.monotonic()
        if st.state == "RUNNING":
            rem = f" ({st.step_remaining:.1f} s left)" if st.step_remaining is not None else ""
            el = int(now - st.started)
            text = f"WALK {st.name}  RUNNING  step {st.step_no}  {st.step_desc}{rem}  elapsed {el // 60}:{el % 60:02d}"
            attr = self.attr(C_WARN, curses.A_BOLD)
        elif st.state == "PASSED":
            text = f"WALK {st.name}  PASSED   {st.step_no} steps in {st.ended - st.started:.1f} s"
            attr = self.attr(C_OK, curses.A_BOLD)
        elif st.state == "FAILED":
            text = f"WALK {st.name}  FAILED   step {st.step_no} {st.step_desc}: {st.message}"
            attr = self.attr(C_ERR, curses.A_BOLD)
        else:
            text = f"WALK {st.name}  ABORTED  step {st.step_no} {st.step_desc}"
            attr = self.attr(C_WARN, curses.A_BOLD)
        if st.checks_pass or st.checks_fail or st.checks_warn:
            text += f"  checks {st.checks_pass} ok / {st.checks_fail} FAIL / {st.checks_warn} warn"
        self.put(y, x, text, attr, width)

    def _entry_rows(self, e: FeedEntry, width: int, repeat: int = 1) -> List[Tuple[str, int]]:
        ts = time.strftime("%H:%M:%S", time.localtime(e.wall)) + f".{int((e.wall % 1) * 1000):03d}"
        if e.kind == "rx":
            arrow, attr = self.arrow_rx, self.attr(C_RX)
        elif e.kind == "tx":
            arrow, attr = self.arrow_tx, self.attr(C_TX)
        elif e.kind == "event":
            arrow, attr = "---", self.attr(C_EVT)
        elif e.kind == "err":
            arrow, attr = "!!!", self.attr(C_ERR, curses.A_BOLD)
        elif e.kind == "walk":
            arrow, attr = ">>>", self.attr(C_WALK, curses.A_BOLD)
        elif e.kind == "sys":
            arrow, attr = "...", self.attr(C_DIM)
        else:
            arrow, attr = "   ", self.attr(C_DIM)
        if self.view == "raw":
            if e.kind in ("event", "repl", "walk"):
                return []  # not bytes on the APEX bus
            if e.hexstr:
                return self._raw_rows(ts, arrow, attr, e.hexstr, width, repeat)
        if e.kind in ("rx", "tx", "err") and e.cls:
            dev = f"dev {e.dev:02x}" if e.dev is not None else "dev --"
            rep = f"x{repeat} " if repeat > 1 else ""
            line = f"{ts}  {arrow}  {dev}  {e.cls:<4} {rep}{e.text}"
        elif e.kind == "repl":
            line = f"{ts}  {arrow}  repl> {e.text}"
        else:
            line = f"{ts}  {arrow}  {e.text}"
        rows = [(line[:width], attr)]
        if self.view == "hex" and e.hexstr:
            hx = " ".join(e.hexstr[i:i + 2] for i in range(0, len(e.hexstr), 2))
            rows.append(((" " * 18 + "hex " + hx)[:width], self.attr(C_DIM)))
        return rows

    def _raw_rows(self, ts: str, arrow: str, attr: int, hexstr: str, width: int,
                  repeat: int = 1) -> List[Tuple[str, int]]:
        """One frame as its wire bytes (the #RX/#TX body plus the 0x00 delimiter), wrapped."""
        octets = [hexstr[i:i + 2] for i in range(0, len(hexstr), 2)] + ["00"]
        rep = f"x{repeat} " if repeat > 1 else ""
        prefix = f"{ts}  {arrow}  {len(octets):3d}B  {rep}"
        per_row = max(1, (width - len(prefix) + 1) // 3)
        rows = []
        for i in range(0, len(octets), per_row):
            head = prefix if i == 0 else " " * len(prefix)
            rows.append(((head + " ".join(octets[i:i + per_row]))[:width], attr))
        return rows

    def _draw_feed(self) -> None:
        h, w, rx, feed_h = self._geom()
        top = 1 + self.state_h + 1
        width = w - rx - 1
        entries = [e for e in self.feed if (self.show_tx or e.kind != "tx")
                   and not (self.hide_keepalive and is_keepalive(e))]
        # Quiet mode also folds an unchanged STATUS stream into one line that
        # updates in place (newest time, "xN" repeat count).
        counted = collapse_status(entries) if self.hide_keepalive else [(e, 1) for e in entries]
        rows: List[Tuple[str, int]] = []
        # Build from the newest backwards until we have enough rows.
        need = feed_h + self.scroll
        for e, n in reversed(counted):
            r = self._entry_rows(e, width, n)
            rows[:0] = r
            if len(rows) >= need + 2:
                break
        total = len(rows)
        if self.scroll > max(0, total - feed_h):
            self.scroll = max(0, total - feed_h)
        end = total - self.scroll
        start = max(0, end - feed_h)
        visible = rows[start:end]
        for i, (text, attr) in enumerate(visible):
            self.put(top + i, rx + 1, text, attr, width)
        if self.scroll:
            tag = f" scrolled -{self.scroll} (End: newest) "
            self.put(top, w - len(tag) - 1, tag, self.attr(C_SEL))
        if self.paused and self.pending_while_paused:
            tag = f" +{len(self.pending_while_paused)} pending "
            self.put(top + feed_h - 1, w - len(tag) - 1, tag, self.attr(C_WARN, curses.A_BOLD))

    def _draw_bottom(self, h: int, w: int) -> None:
        y = h - 1
        self.put(y, 0, " " * (w - 1), self.attr(C_TITLE))
        if self.prompt is not None:
            p = self.prompt
            text = f" {p['label']}: {p['buf']}"
            self.put(y, 0, text, self.attr(C_TITLE, curses.A_BOLD))
            if p["err"]:
                self.put(y, len(text) + 2, f"[{p['err']}]", self.attr(C_ERR, curses.A_BOLD))
            hint = " Enter=send  Esc=cancel "
            self.put(y, w - len(hint) - 1, hint, self.attr(C_TITLE))
            try:
                self.scr.move(y, min(len(text), w - 2))
            except curses.error:
                pass
            return
        if self.msg and time.monotonic() < self.msg_until:
            self.put(y, 0, f" {self.msg}", self.attr(C_TITLE, curses.A_BOLD))
        else:
            sel = self.menu[self.sel]
            if self.focus == "menu" and sel.hint and not sel.group:
                extra = "" if self.menu_stack else "  |  Tab feed  : raw REPL  ? help  q quit"
                hint = f" {sel.hint}{extra}"
            elif self.focus == "menu" and sel.prompt:
                hint = f" Enter: prompts for {sel.label.split(' ', 1)[1] if ' ' in sel.label else 'input'}  |  Tab feed  : raw REPL  h tx  x view  p pause  ? help  q quit"
            elif self.focus == "menu" and sel.cmd:
                hint = f" Enter: sends `{sel.cmd}`  |  Tab feed  : raw REPL  h tx  x view  p pause  c clear  ? help  q quit"
            elif self.focus == "menu" and sel.action:
                hint = f" Enter: {sel.label} (display only, nothing sent)  |  Tab feed  : raw REPL  ? help  q quit"
            else:
                hint = (" Up/Down move  Enter run  Tab feed  : raw REPL  h tx  x view  p pause  c clear  ? help  q quit"
                    if self.focus == "menu" else
                    " Up/Down/PgUp/PgDn scroll  End newest  Tab menu  : raw REPL  h tx  x view  p pause  c clear  q quit")
            self.put(y, 0, hint, self.attr(C_TITLE))

    def _draw_help(self, h: int, w: int) -> None:
        bw = min(w - 4, 74)
        bh = min(h - 4, len(self.HELP) + 4)
        y0 = (h - bh) // 2
        x0 = (w - bw) // 2
        for i in range(bh):
            self.put(y0 + i, x0, " " * bw, self.attr(C_TITLE))
        self.put(y0, x0 + 2, " keys ", self.attr(C_TITLE, curses.A_BOLD))
        for i, line in enumerate(self.HELP[:bh - 3]):
            self.put(y0 + 2 + i, x0 + 2, line, self.attr(C_TITLE), bw - 4)
        self.put(y0 + bh - 1, x0 + 2, " any key to close ", self.attr(C_TITLE, curses.A_BOLD))

    # -- main loop ---------------------------------------------------------
    def run(self) -> None:
        self.setup()
        self.link.start()
        try:
            last_purge = 0.0
            while not self.quit:
                ch = self.scr.getch()
                if ch != -1:
                    self.handle_key(ch)
                self.pump()
                now = time.monotonic()
                if now - last_purge > 2.0:
                    self.model.purge()
                    last_purge = now
                    self.dirty = True
                if self.walk.running:
                    self.dirty = True
                if self._walk_was_running and not self.walk.running and self.menu_stack:
                    self.menu = self._submenu("walk")  # drop the "abort" entry
                    self.sel = min(self.sel, len(self.menu) - 1)
                    self.dirty = True
                self._walk_was_running = self.walk.running
                if self.dirty and now - self.last_draw >= 0.05 or now - self.last_draw >= 0.5:
                    self.draw()
                    self.last_draw = now
                    self.dirty = False
        finally:
            # Always run cleanup: a KeyboardInterrupt / exception must still stop the
            # walk, silence the monitor stream we started, and release the port — else
            # the board keeps streaming #RX/#ST into whatever opens the port next.
            if self.walk.running:
                self.walk.abort()
                self.walk.join(1.0)
            if self.model.host.mon_on and not self.args.no_mon:
                self.link.send("mon off")
                try:
                    self.link.flush_pending(0.5)
                except Exception:
                    pass
            self.link.stop()


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------


def main() -> int:
    ap = argparse.ArgumentParser(description="curses dashboard for the APEX host emulator")
    add_link_args(ap)
    ap.add_argument("--replay", metavar="FILE|DIR",
                    help="drive the UI from a session log instead of hardware (a directory = its newest .log)")
    ap.add_argument("--speed", type=float, default=1.0, help="replay speed multiplier")
    ap.add_argument("--loop", action="store_true", help="loop the replay file")
    ap.add_argument("--ascii", action="store_true", help="ASCII-only glyphs")
    ap.add_argument("--raw", action="store_true", help="start the feed in raw byte-stream view")
    ap.add_argument("--quiet", action="store_true",
                    help="start quiet: heartbeats, HOST_STATE and VERSION_BEACONs hidden, repeated STATUS folded (`b` toggles)")
    ap.add_argument("--walks-dir", action="append", default=[], metavar="DIR",
                    help="extra directory of walk profiles for the conformance-walk menu (repeatable)")
    args = ap.parse_args()
    resolve_relative_paths(args, ("log", "log_dir", "replay", "walks_dir"))
    os.environ.setdefault("ESCDELAY", "25")  # snappy Esc for leaving submenus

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
            link, _ = open_link(args)
        except (RuntimeError, OSError) as e:
            sys.stderr.write(f"{e}\n")
            return 1

    def _run(stdscr):
        App(stdscr, link, args).run()

    try:
        curses.wrapper(_run)
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
