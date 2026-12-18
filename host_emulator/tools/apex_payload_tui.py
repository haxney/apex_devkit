#!/usr/bin/env python3
"""Protocol decoder for the APEX payload emulator, over its ST-Link VCP.

Puts the payload board in `mon on` and decodes every frame on its APEX UART:
RX (host -> payload) and TX (payload -> host), with the payload's own link and
activation state on top. Read-only apart from the `:` raw-command prompt.

    bazel run //host_emulator/tools:apex_payload_tui -- --port /dev/cu.usbmodem3102
    bazel run //host_emulator/tools:apex_payload_tui -- --port /dev/cu.usbmodem3102 --plain
    python3 apex_payload_tui.py --port /dev/cu.usbmodem3102   # system Python + pyserial

Each session is logged to logdump/apex_payload_<stamp>.log; `--replay FILE` replays one.
`--decode BYTES|FILE|-` checks bytes captured elsewhere (logic analyzer, another
board) without hardware: splits them on 0x00 and says which frames are valid APEX.
`--swap` sends `uart swap on` on every (re)connect, for a straight-through UART
cable. Leave it off with a crossover cable: the swap then breaks the link.

`m` edits the mass the payload declares in DEVICE_INFO (needs firmware with the
`mass` console command, e.g. //reference_device:reference_device_h533). The
header shows the mass from the latest #DS record or transmitted DEVICE_INFO.

Keys: p pause  PgUp/PgDn scroll  b hide beacons/heartbeats  e hide events
      x view (decoded / +wire bytes / +fields)  c clear  m mass  : raw command  ? help  q quit
"""

from __future__ import annotations

import argparse
import curses
import glob
import locale
import os
import sys
import time
from collections import Counter, deque
from dataclasses import dataclass, field
from typing import Deque, Dict, List, Optional, Tuple

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import apex_codec as codec  # noqa: E402
import apex_wire as wire  # noqa: E402
from apex_codec import ACT_STATE, FLIGHT, PRECOND, bits, name  # noqa: E402
from serial_link import ReplayLink, SerialLink, add_link_args, pick_port, resolve_relative_paths  # noqa: E402

FEED_MAX = 5000
RX_STALE_S = 3.0     # host sends HOST_STATE at 1 Hz, so a longer gap means the link is down
MIN_W, MIN_H = 80, 16

LINK_STATE = {0: "DISCOVERING", 1: "PROVISIONAL", 2: "CONNECTED", 3: "REJECTED", 4: "INCOMPATIBLE"}
LINK_BY_NAME = {v: k for k, v in LINK_STATE.items()}

# ---------------------------------------------------------------------------
# Decoder (no curses; unit-tested)
# ---------------------------------------------------------------------------


@dataclass
class Entry:
    wall: float
    kind: str               # 'rx' | 'tx' | 'event' | 'sys' | 'repl'
    text: str
    tag: str = ""           # class tag for frames (CFG/ACT/...)
    dev: Optional[int] = None
    hexstr: str = ""
    error: bool = False
    quiet: bool = False     # beacon / heartbeat / HOST_STATE: hidden by `b`


@dataclass
class PayloadState:
    link: Optional[int] = None
    dev_id: Optional[int] = None
    act_state: Optional[int] = None
    remaining: Optional[int] = None
    fault: int = 0
    last_trigger: Optional[int] = None
    precond: List[int] = field(default_factory=list)
    labels: Dict[int, str] = field(default_factory=dict)
    pins: Dict[str, str] = field(default_factory=dict)
    flight: Optional[int] = None
    warn: int = 0
    mv: Optional[int] = None
    mass: Optional[int] = None   # grams, from #DS mass= or a TX DEVICE_INFO / PHYS_INFO
    mon_on: bool = False
    board: str = "-"


class Decoder:
    """Turns classified REPL lines into feed entries and a payload-side model."""

    def __init__(self) -> None:
        self.ctx = codec.DecodeCtx()
        self.st = PayloadState()
        self.counts: Counter = Counter()          # rx, tx, rx_err, tx_err
        self.msg_counts: Counter = Counter()      # ('rx'|'tx', message name)
        self.last_rx: Optional[float] = None      # monotonic
        self.last_tx: Optional[float] = None

    # -- records ------------------------------------------------------------
    def on_line(self, kind: str, text: str, wall: float, mono: Optional[float] = None) -> Optional[Entry]:
        mono = time.monotonic() if mono is None else mono
        if kind == "rec":
            return self._on_record(text, wall, mono)
        if kind == "event":
            self._on_event(text)
            return Entry(wall, "event", text)
        return Entry(wall, kind, text)

    def _on_record(self, text: str, wall: float, mono: float) -> Optional[Entry]:
        head, _, rest = text.partition(" ")
        if head in ("#RX", "#TX"):
            return self._on_frame(head[1:].lower(), rest.strip(), wall, mono)
        if head == "#DS":
            self._on_ds(codec.parse_kv(rest))
            return None
        if head == "#AN":
            mv = codec.parse_kv(rest).get("mv")
            if mv and mv.isdigit():
                self.st.mv = int(mv)
            return None
        if head == "#PRE":
            # '#PRE active 1 label=THR src=gpio ...'
            parts = rest.split()
            if len(parts) >= 2 and parts[1].isdigit():
                lab = codec.parse_kv(rest).get("label")
                if lab:
                    self.st.labels[int(parts[1])] = lab
            return None
        if head == "#MON":
            d = codec.parse_mon(text) or {}
            self.st.mon_on = d.get("on") == "1"
            self.st.board = d.get("board", self.st.board)
            return Entry(wall, "sys", text)
        if head == "#CFG":
            return None
        return Entry(wall, "sys", text)

    def _on_frame(self, direction: str, hexstr: str, wall: float, mono: float) -> Entry:
        f = codec.parse_hex_frame(hexstr)
        if f.ok and f.tt == 2 and f.payload and f.payload[0] == 1:
            cap = codec.parse_capability(f.payload)
            if cap is not None:
                self.ctx.n_precond[f.dev] = cap.n_precond
        tag, summary = codec.summarize(f, self.ctx)
        self.counts[direction] += 1
        if not f.ok:
            self.counts[direction + "_err"] += 1
        if direction == "rx":
            self.last_rx = mono
        else:
            self.last_tx = mono
        self.msg_counts[(direction, summary.split(" ", 1)[0])] += 1
        if direction == "tx" and f.ok and f.tt == 1 and f.pv != codec.PV_BEACON and f.payload:
            m = f.payload[0]
            if m == 1 and len(f.payload) >= 7:      # DEVICE_INFO: mass u16 LE at 5
                self.st.mass = f.payload[5] | (f.payload[6] << 8)
            elif m == 10 and len(f.payload) >= 3:   # PHYS_INFO: mass u16 LE at 1
                self.st.mass = f.payload[1] | (f.payload[2] << 8)
        if f.ok and f.tt == 1 and f.payload and f.payload[0] == 5 and len(f.payload) > 1:
            self.st.flight = f.payload[1]
            self.st.warn = f.payload[2] if len(f.payload) > 2 else 0
        quiet = f.ok and (f.plen == 0 or f.pv == codec.PV_BEACON
                          or (f.tt == 1 and f.payload[:1] in (b"\x05", b"\x0c")))
        return Entry(wall, direction, summary, tag=tag, dev=f.dev if (f.ok or f.dev) else None,
                     hexstr=hexstr, error=not f.ok, quiet=quiet)

    def _on_ds(self, d: Dict[str, str]) -> None:
        def num(k: str, base: int = 10) -> Optional[int]:
            v = d.get(k)
            try:
                return int(v, base) if v not in (None, "-") else None
            except ValueError:
                return None
        st = self.st
        st.link = num("link")
        st.dev_id = num("id")
        st.act_state = num("state")
        st.remaining = num("rem")
        st.fault = num("fault", 16) or 0
        st.last_trigger = num("trig")
        pre = d.get("pre", "")
        if pre.isdigit():
            st.precond = [int(c) for c in pre]
            if st.dev_id is not None and st.dev_id not in self.ctx.n_precond:
                self.ctx.n_precond[st.dev_id] = len(st.precond)
        for k in ("pin3", "pin4"):
            if k in d:
                st.pins[k] = d[k]
        fl = num("flight")
        if fl is not None:
            st.flight = fl
        w = num("warn", 16)
        if w is not None:
            st.warn = w
        mass = num("mass")
        if mass is not None:
            st.mass = mass

    def _on_event(self, text: str) -> None:
        # '[apex_dev] link -> CONNECTED id=2' arrives even without #DS records.
        if text.startswith("[apex_dev] link -> "):
            parts = text.split()
            ln = LINK_BY_NAME.get(parts[3]) if len(parts) > 3 else None
            if ln is not None:
                self.st.link = ln
            kv = codec.parse_kv(text)
            if kv.get("id", "").isdigit():
                self.st.dev_id = int(kv["id"])

    # -- derived ------------------------------------------------------------
    def rx_age(self, now: Optional[float] = None) -> Optional[float]:
        if self.last_rx is None:
            return None
        return (time.monotonic() if now is None else now) - self.last_rx


VIEWS = ("decoded", "wire", "fields")

MASS_MAX = 65535


def mass_command(text: str) -> Tuple[Optional[str], str]:
    """Turn what was typed at the mass prompt into a console command.

    '500', '500g', '500 live' -> ('mass 500[ live]', note); anything else -> (None, error).
    """
    parts = text.strip().lower().split()
    if not parts:
        return None, "mass unchanged"
    v = parts[0][:-1] if parts[0].endswith("g") else parts[0]
    if not v.isdigit() or not 1 <= int(v) <= MASS_MAX:
        return None, f"mass must be 1..{MASS_MAX} g (0 is not allowed)"
    live = parts[1:] == ["live"]
    if len(parts) > 1 and not live:
        return None, "usage: <grams> [live]"
    cmd = f"mass {int(v)}" + (" live" if live else "")
    how = "PHYS_INFO update" if live else "re-announce via DEVICE_INFO"
    return cmd, f"mass -> {int(v)} g ({how})"


def format_entry(e: Entry, view: int = 0) -> List[str]:
    """view 0: one decoded line; 1: + exact wire bytes; 2: + field breakdown."""
    ts = time.strftime("%H:%M:%S", time.localtime(e.wall)) + f".{int((e.wall % 1) * 1000):03d}"
    if e.kind in ("rx", "tx"):
        arrow = "RX host->pay" if e.kind == "rx" else "TX pay->host"
        dev = f"dev {e.dev:02x}" if e.dev is not None else "dev --"
        rows = [f"{ts} {arrow} {e.tag:<3} {dev}  {e.text}"]
        if view >= 1 and e.hexstr:
            try:
                enc = bytes.fromhex(e.hexstr)
            except ValueError:
                return rows + [f"{'':25} {e.hexstr} (unparseable)"]
            rows.append(f"{'':25} {wire.wire_line(enc)}")
            if view >= 2:
                rows.extend(f"{'':25} {ln}" for ln in wire.field_lines(enc))
        return rows
    label = {"event": "  event     ", "sys": "  ---       ", "repl": "  console   "}.get(e.kind, "            ")
    return [f"{ts} {label} {e.text}"]


# ---------------------------------------------------------------------------
# Link
# ---------------------------------------------------------------------------


class PayloadLink(SerialLink):
    """SerialLink whose connect sequence suits the payload: optional swap, then `mon on`."""

    def __init__(self, port: str, baud: int, swap: bool, send_mon: bool, log_path: Optional[str]) -> None:
        super().__init__(port, baud, send_mon=send_mon, log_path=log_path)
        self.swap = swap

    def _open(self) -> bool:
        # Exclusive lock, so a second copy of this tool on the same port waits
        # instead of stealing bytes (and sending `mon off` under the first).
        try:
            import serial
            self._ser = serial.Serial(self.port_name, self.baud, timeout=0.05,
                                      write_timeout=0.5, exclusive=True)
            self._ser.reset_input_buffer()
            return True
        except Exception as e:  # SerialException, OSError, ValueError (bad port name)
            self._ser = None
            msg = str(e)
            if "lock" in msg.lower():
                msg = "port is in use by another program (another decoder or host TUI?)"
            self._last_err = msg
            return False

    def _connect_sequence(self) -> None:
        while not self._cmdq.empty():
            try:
                self._cmdq.get_nowait()
            except Exception:
                break
        self._cmdq.put("")
        if self.swap:
            self._cmdq.put("uart swap on")
        if self.send_mon:
            self._cmdq.put("mon on")


def newest_log(path: str) -> str:
    if os.path.isdir(path):
        logs = sorted(glob.glob(os.path.join(path, "apex_payload_*.log")), key=os.path.getmtime)
        if not logs:
            sys.stderr.write(f"no apex_payload_*.log in {path}\n")
            sys.exit(2)
        return logs[-1]
    return path


def make_link(args: argparse.Namespace):
    if args.replay:
        return ReplayLink(newest_log(args.replay), args.speed, args.loop)
    log_path = None
    if not args.no_log:
        log_path = args.log or os.path.join(args.log_dir, time.strftime("apex_payload_%Y%m%d-%H%M%S.log"))
    link = PayloadLink(pick_port(args.port), args.baud, args.swap, not args.no_mon, log_path)
    link.annotate("sys", f"logging to {log_path or '(disabled)'}")
    return link


# ---------------------------------------------------------------------------
# Plain mode
# ---------------------------------------------------------------------------


def run_plain(link, dec: Decoder, args: argparse.Namespace) -> int:
    link.start()
    deadline = time.monotonic() + args.duration if args.duration else None
    try:
        while deadline is None or time.monotonic() < deadline:
            try:
                ln = link.lines.get(timeout=0.1)
            except Exception:
                continue
            e = dec.on_line(ln.kind, ln.text, ln.wall, ln.t)
            if e is None or (args.quiet and e.quiet):
                continue
            for row in format_entry(e, args.view):
                print(row, flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        if not link.passive:
            link.send("mon off")
            link.flush_pending(0.5)
        link.stop()
    print(f"# frames rx={dec.counts['rx']} (bad {dec.counts['rx_err']}) "
          f"tx={dec.counts['tx']} (bad {dec.counts['tx_err']})", flush=True)
    return 0


def run_decode(arg: str) -> int:
    """Offline check of captured bytes. Exit 0 if every complete frame is valid APEX."""
    try:
        data = wire.load_capture(arg, sys.stdin)
    except ValueError as e:
        sys.stderr.write(f"cannot parse bytes: {e}\n")
        return 2
    for ln in wire.report(data):
        print(ln)
    frames = wire.check_stream(data)
    bad = any(f.verdict not in wire.UNJUDGED + ("ok",) for f in frames)
    return 1 if bad or not any(f.verdict == "ok" for f in frames) else 0


# ---------------------------------------------------------------------------
# Curses view
# ---------------------------------------------------------------------------

C_TITLE, C_RX, C_TX, C_OK, C_WARN, C_ERR, C_DIM, C_HDR = range(1, 9)


class App:
    def __init__(self, stdscr, link, dec: Decoder, args: argparse.Namespace) -> None:
        self.scr = stdscr
        self.link = link
        self.dec = dec
        self.args = args
        self.feed: Deque[Entry] = deque(maxlen=FEED_MAX)
        self.paused = False
        self.scroll = 0
        self.hide_quiet = args.quiet
        self.hide_events = False
        self.view = args.view
        self.prompt: Optional[str] = None
        self.prompt_kind = "cmd"      # 'cmd' (raw console) | 'mass'
        self.show_help = False
        self.msg = ""
        self.msg_until = 0.0
        self.colors = False
        self._frozen: Optional[int] = None

    def setup(self) -> None:
        curses.curs_set(0)
        self.scr.nodelay(True)
        self.scr.keypad(True)
        if curses.has_colors():
            curses.start_color()
            try:
                curses.use_default_colors()
                bg = -1
            except curses.error:
                bg = curses.COLOR_BLACK
            self.colors = True
            curses.init_pair(C_TITLE, curses.COLOR_BLACK, curses.COLOR_CYAN)
            curses.init_pair(C_RX, curses.COLOR_CYAN, bg)
            curses.init_pair(C_TX, curses.COLOR_YELLOW, bg)
            curses.init_pair(C_OK, curses.COLOR_GREEN, bg)
            curses.init_pair(C_WARN, curses.COLOR_YELLOW, bg)
            curses.init_pair(C_ERR, curses.COLOR_RED, bg)
            curses.init_pair(C_DIM, curses.COLOR_WHITE, bg)
            curses.init_pair(C_HDR, curses.COLOR_CYAN, bg)

    def attr(self, pid: int, extra: int = 0) -> int:
        if not self.colors:
            return {C_TITLE: curses.A_REVERSE, C_DIM: curses.A_DIM, C_ERR: curses.A_BOLD}.get(pid, 0) | extra
        a = curses.color_pair(pid) | extra
        return a | curses.A_DIM if pid == C_DIM else a

    def put(self, y: int, x: int, text: str, attr: int = 0, width: Optional[int] = None) -> None:
        h, w = self.scr.getmaxyx()
        if y < 0 or y >= h or x >= w:
            return
        room = w - x - (1 if y == h - 1 else 0)
        if width is not None:
            room = min(room, width)
        if room <= 0:
            return
        try:
            self.scr.addstr(y, x, text[:room], attr)
        except curses.error:
            pass

    def flash(self, text: str, secs: float = 2.5) -> None:
        self.msg, self.msg_until = text, time.monotonic() + secs

    # -- ingest -------------------------------------------------------------
    def pump(self) -> None:
        for _ in range(500):
            try:
                ln = self.link.lines.get_nowait()
            except Exception:
                break
            e = self.dec.on_line(ln.kind, ln.text, ln.wall, ln.t)
            if e is not None:
                self.feed.append(e)

    def visible_rows(self, width: int) -> List[Tuple[str, int]]:
        rows: List[Tuple[str, int]] = []
        for e in self.feed:
            if self.hide_quiet and e.quiet:
                continue
            if self.hide_events and e.kind in ("event", "repl"):
                continue
            if e.error:
                a = self.attr(C_ERR, curses.A_BOLD)
            elif e.kind == "rx":
                a = self.attr(C_DIM) if e.quiet else self.attr(C_RX)
            elif e.kind == "tx":
                a = self.attr(C_DIM) if e.quiet else self.attr(C_TX)
            elif e.kind == "event":
                a = self.attr(C_OK)
            else:
                a = self.attr(C_DIM)
            for i, r in enumerate(format_entry(e, self.view)):
                rows.append((r, a if i == 0 else self.attr(C_DIM)))
        return rows

    # -- keys ---------------------------------------------------------------
    def handle_key(self, ch: int) -> bool:
        if self.show_help:
            self.show_help = False
            return True
        if self.prompt is not None:
            if ch in (curses.KEY_ENTER, 10, 13):
                cmd = self.prompt.strip()
                self.prompt = None
                if self.prompt_kind == "mass":
                    cmd, note = mass_command(cmd)
                    self.flash(note)
                if cmd:
                    if self.link.passive:
                        self.flash("replay: commands are not sent")
                    else:
                        self.link.send(cmd)
            elif ch == 27:
                self.prompt = None
            elif ch in (curses.KEY_BACKSPACE, 127, 8):
                self.prompt = self.prompt[:-1]
            elif 32 <= ch < 127:
                self.prompt += chr(ch)
            return True
        if ch in (ord("q"), ord("Q")):
            return False
        if ch == ord("p"):
            self.paused = not self.paused
            if not self.paused:
                self.scroll = 0
        elif ch == ord("b"):
            self.hide_quiet = not self.hide_quiet
            self.flash("beacons/heartbeats/HOST_STATE " + ("hidden" if self.hide_quiet else "shown"))
        elif ch == ord("e"):
            self.hide_events = not self.hide_events
            self.flash("events " + ("hidden" if self.hide_events else "shown"))
        elif ch == ord("x"):
            self.view = (self.view + 1) % len(VIEWS)
            self.flash(f"view: {VIEWS[self.view]}")
        elif ch == ord("c"):
            self.feed.clear()
            self.dec.counts.clear()
            self.dec.msg_counts.clear()
            self.scroll = 0
        elif ch == ord(":"):
            self.prompt, self.prompt_kind = "", "cmd"
        elif ch == ord("m"):
            self.prompt, self.prompt_kind = "", "mass"
        elif ch == ord("?"):
            self.show_help = True
        elif ch in (curses.KEY_PPAGE, curses.KEY_UP):
            self.paused = True
            self.scroll += 10 if ch == curses.KEY_PPAGE else 1
        elif ch in (curses.KEY_NPAGE, curses.KEY_DOWN):
            self.scroll = max(0, self.scroll - (10 if ch == curses.KEY_NPAGE else 1))
        elif ch == curses.KEY_END:
            self.scroll, self.paused = 0, False
        return True

    # -- draw ---------------------------------------------------------------
    def draw(self) -> None:
        self.scr.erase()
        h, w = self.scr.getmaxyx()
        if h < MIN_H or w < MIN_W:
            self.put(0, 0, f"terminal too small ({w}x{h}); need {MIN_W}x{MIN_H}", self.attr(C_ERR, curses.A_BOLD))
            self.scr.refresh()
            return
        self._draw_header(w)
        self._draw_feed(5, h - 6, w)
        self._draw_bottom(h, w)
        if self.show_help:
            self._draw_help(h, w)
        self.scr.refresh()

    def _draw_header(self, w: int) -> None:
        st, dec = self.dec.st, self.dec
        conn = "connected" if self.link.connected else "NOT CONNECTED"
        title = f" APEX payload decoder  {self.link.port_name}  {conn}  board={st.board}  mon={'on' if st.mon_on else 'off'} "
        self.put(0, 0, title.ljust(w), self.attr(C_TITLE, curses.A_BOLD))

        y = 1
        link = LINK_STATE.get(st.link, "?") if st.link is not None else "?"
        la = self.attr(C_OK, curses.A_BOLD) if st.link == 2 else self.attr(C_WARN, curses.A_BOLD)
        self.put(y, 0, " link ", self.attr(C_HDR, curses.A_BOLD))
        self.put(y, 6, f"{link:<13}", la)
        x = 20
        self.put(y, x, f"id {st.dev_id:02x}" if st.dev_id is not None else "id --"); x += 7
        act = name(ACT_STATE, st.act_state) if st.act_state is not None else "?"
        aa = self.attr(C_ERR, curses.A_BOLD) if st.act_state == 255 else (
            self.attr(C_OK, curses.A_BOLD) if st.act_state in (3, 5, 7) else curses.A_BOLD)
        self.put(y, x, "state "); self.put(y, x + 6, f"{act:<11}", aa); x += 18
        rem = "-" if st.remaining is None else ("inf" if st.remaining == 255 else str(st.remaining))
        self.put(y, x, f"rem {rem:<4}"); x += 9
        self.put(y, x, f"mass {st.mass} g" if st.mass is not None else "mass -"); x += 13
        if st.fault:
            self.put(y, x, f"fault {bits(codec.FAULT_BITS, st.fault)}", self.attr(C_ERR, curses.A_BOLD))

        y = 2
        self.put(y, 0, " pre  ", self.attr(C_HDR, curses.A_BOLD))
        x = 6
        if not st.precond:
            self.put(y, x, "-")
        for i, ps in enumerate(st.precond):
            s = f"p{i} {st.labels.get(i, '')} {name(PRECOND, ps)}".replace("  ", " ")
            pa = self.attr(C_OK) if ps == 2 else (self.attr(C_ERR) if ps == 3 else 0)
            self.put(y, x, s, pa); x += len(s) + 3
        pins = " ".join(f"{k}={v}" for k, v in sorted(st.pins.items()))
        tail = f"{pins}  mv={st.mv if st.mv is not None else '-'}"
        self.put(y, max(x, w - len(tail) - 1), tail)

        y = 3
        self.put(y, 0, " host ", self.attr(C_HDR, curses.A_BOLD))
        fl = name(FLIGHT, st.flight) if st.flight is not None else "no HOST_STATE yet"
        self.put(y, 6, f"flight {fl}  warn {bits(codec.WARN_BITS, st.warn)}")
        age = dec.rx_age()
        if age is None:
            rx_txt, ra = "RX: nothing received from host", self.attr(C_ERR, curses.A_BOLD)
        elif age > RX_STALE_S:
            rx_txt, ra = f"RX: silent for {age:.0f}s", self.attr(C_ERR, curses.A_BOLD)
        else:
            rx_txt, ra = f"RX: last {age * 1000:.0f} ms ago", self.attr(C_OK)
        cnt = (f"rx {dec.counts['rx']} (bad {dec.counts['rx_err']})  "
               f"tx {dec.counts['tx']} (bad {dec.counts['tx_err']})")
        self.put(y, w - len(cnt) - len(rx_txt) - 4, rx_txt, ra)
        self.put(y, w - len(cnt) - 1, cnt)

    def _draw_feed(self, top: int, height: int, w: int) -> None:
        flags = []
        if self.hide_quiet:
            flags.append("quiet")
        if self.hide_events:
            flags.append("no events")
        if self.view:
            flags.append(VIEWS[self.view])
        if self.paused:
            flags.append(f"PAUSED +{self.scroll}" if self.scroll else "PAUSED")
        hdr = " traffic (RX = host->payload, TX = payload->host) " + (f"[{', '.join(flags)}] " if flags else "")
        self.put(top - 1, 0, "-" * w, self.attr(C_DIM))
        self.put(top - 1, 2, hdr, self.attr(C_HDR, curses.A_BOLD))
        rows = self.visible_rows(w)
        if self.paused:
            if self._frozen is None:
                self._frozen = len(rows)
            end = max(0, self._frozen - self.scroll)
        else:
            self._frozen = None
            end = len(rows)
        self.scroll = min(self.scroll, max(0, (self._frozen or len(rows)) - height))
        start = max(0, end - height)
        for i, (text, a) in enumerate(rows[start:end]):
            self.put(top + i, 0, text, a)

    def _draw_bottom(self, h: int, w: int) -> None:
        if self.prompt is not None:
            if self.prompt_kind == "mass":
                cur = f"now {self.dec.st.mass} g; " if self.dec.st.mass is not None else ""
                label = f" mass in grams ({cur}add 'live' for a PHYS_INFO update, Esc cancels)> "
            else:
                label = " command> "
            self.put(h - 1, 0, f"{label}{self.prompt}_".ljust(w), self.attr(C_TITLE, curses.A_BOLD))
            return
        if self.msg and time.monotonic() < self.msg_until:
            self.put(h - 1, 0, f" {self.msg}".ljust(w), self.attr(C_TITLE, curses.A_BOLD))
            return
        keys = " q quit  p pause  PgUp/PgDn scroll  b quiet  e events  x view  c clear  m mass  : command  ? help"
        self.put(h - 1, 0, keys.ljust(w), self.attr(C_TITLE))

    def _draw_help(self, h: int, w: int) -> None:
        lines = [
            "p         pause / resume the feed",
            "PgUp/Up   scroll back (pauses); PgDn/Down forward; End = live",
            "b         hide beacons, heartbeats and HOST_STATE",
            "e         hide [apex_dev] events and console text",
            "x         cycle view: decoded / + exact wire bytes (with the 0x00",
            "          delimiter) / + field breakdown (COBS, header, payload, CRC)",
            "c         clear the feed and counters",
            "m         set the mass declared in DEVICE_INFO (grams); the payload",
            "          re-enumerates so the host reads it. '<g> live' sends an",
            "          in-flight PHYS_INFO instead (CONNECTED only)",
            ":         send a raw command to the payload console",
            "          e.g. status, diag, uart swap on, reboot, trig",
            "q         quit (sends `mon off`)",
        ]
        bw = min(w - 4, max(len(s) for s in lines) + 4)
        bh = len(lines) + 2
        y0, x0 = max(0, (h - bh) // 2), max(0, (w - bw) // 2)
        for i in range(bh):
            self.put(y0 + i, x0, " " * bw, self.attr(C_TITLE))
        self.put(y0, x0 + 2, " keys ", self.attr(C_TITLE, curses.A_BOLD))
        for i, s in enumerate(lines):
            self.put(y0 + 1 + i, x0 + 2, s, self.attr(C_TITLE), bw - 4)

    def run(self) -> None:
        self.setup()
        self.link.start()
        try:
            while True:
                self.pump()
                self.draw()
                ch = self.scr.getch()
                while ch != -1:
                    if not self.handle_key(ch):
                        return
                    ch = self.scr.getch()
                time.sleep(0.05)
        finally:
            if not self.link.passive:
                self.link.send("mon off")
                self.link.flush_pending(0.5)
            self.link.stop()


# ---------------------------------------------------------------------------
# main
# ---------------------------------------------------------------------------


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    add_link_args(ap)
    ap.add_argument("--swap", action="store_true",
                    help="send `uart swap on` on every connect (straight-through UART cable only)")
    ap.add_argument("--plain", action="store_true", help="print decoded lines to stdout instead of the curses view")
    ap.add_argument("--duration", type=float, default=0.0, help="--plain: stop after this many seconds")
    ap.add_argument("--quiet", action="store_true", help="start with beacons/heartbeats/HOST_STATE hidden")
    ap.add_argument("--wire", "--hex", dest="wire", action="store_true",
                    help="show the exact on-wire bytes under each line")
    ap.add_argument("--fields", action="store_true",
                    help="show the wire bytes plus a field breakdown (COBS, header, payload, CRC)")
    ap.add_argument("--decode", metavar="BYTES|FILE|-",
                    help="check a captured byte stream (hex text, hex/binary file, or stdin) and exit")
    ap.add_argument("--replay", metavar="FILE|DIR", help="replay a session log (DIR: newest apex_payload_*.log)")
    ap.add_argument("--speed", type=float, default=1.0, help="replay speed multiplier")
    ap.add_argument("--loop", action="store_true", help="loop the replay file")
    args = ap.parse_args()
    args.view = 2 if args.fields else (1 if args.wire else 0)
    resolve_relative_paths(args, ("log", "log_dir", "replay"))
    if args.decode:
        wd = os.environ.get("BUILD_WORKING_DIRECTORY")
        if wd and args.decode != "-" and not os.path.isabs(args.decode) \
                and os.path.isfile(os.path.join(wd, args.decode)):
            args.decode = os.path.join(wd, args.decode)
        return run_decode(args.decode)

    link = make_link(args)
    dec = Decoder()
    if args.plain:
        return run_plain(link, dec, args)
    locale.setlocale(locale.LC_ALL, "")
    os.environ.setdefault("ESCDELAY", "25")
    curses.wrapper(lambda scr: App(scr, link, dec, args).run())
    return 0


if __name__ == "__main__":
    sys.exit(main())
