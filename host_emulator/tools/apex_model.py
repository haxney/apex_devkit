"""Live model of the emulator: host state from #ST records, devices from decoded frames."""

from __future__ import annotations

import functools
import queue
import threading
import time
from collections import Counter, deque
from dataclasses import dataclass, field
from typing import Deque, Dict, List, Optional, Tuple

import apex_codec as codec
from apex_codec import (
    ACT_STATE_BY_NAME, DecodeCtx, FLIGHT_BY_NAME, PRECOND_BY_NAME, TRAFFIC,
    parse_capability, parse_status,
)

DEV_PURGE_S = 15.0
FRAME_HISTORY = 8000        # FrameObs kept
DEVICE_INFO_BURST_S = 3.0   # DEVICE_INFO retries closer than this form one burst
CMD_ACK_EXPIRE_S = 2.0      # COMMAND with no ACK after this counts as unacked


@dataclass
class HostState:
    armed: bool = False
    thr: int = 0
    flight: int = 1
    power: int = 0
    auto: bool = True
    aout: str = "auto"
    mv: int = 0
    gpio3: str = "auto"
    gpio4: str = "auto"
    run: bool = False
    airframe: bool = False     # airframe host profile (`airframe on`)
    hb: bool = True         # host heartbeat: HOST_STATE broadcast (`hb on|off`)
    warn: int = 0           # HOST_STATE warnings bitfield (`warn <hex>`)
    updated: float = 0.0
    source: str = "-"       # 'mon' once a #ST has arrived
    mon_on: bool = False
    mon_seen: bool = False
    board: str = "?"
    mask: int = 0xFF
    rx_ovf: int = 0
    masked: int = 0
    ring_ovf: int = 0       # APEX RX-ring laps (real data loss); 0 on older firmware
    bp: int = 0             # monitor backpressure skips (no data loss)


# ---------------------------------------------------------------------------
# Observations recorded for conformance checks. Timestamps are the line's wall
# time (receipt time live, recorded time in replay).
# ---------------------------------------------------------------------------

@dataclass
class FrameObs:
    """One decoded frame in either direction."""
    t: float
    dir: str            # 'rx' (device -> host) | 'tx' (host -> device)
    pv: int
    tt: int
    dev: int
    msg: int            # payload[0], or -1 for a heartbeat (empty payload)
    payload: bytes
    summary: str


@dataclass
class InfoObs:
    """One DEVICE_INFO burst at id 0x01 (retries until the host answers)."""
    t_first: float
    t_last: float = 0.0
    n: int = 0
    cls_tt: int = 0
    iface: int = 0
    cv_min: int = 0
    cv_max: int = 0
    mass: int = 0
    beacon_before: bool = False   # device beacon seen between the previous assignment and this burst


@dataclass
class AckObs:
    """A COMMAND we transmitted paired with the ACK that answered it."""
    t_cmd: float
    t_ack: float
    cmd: int
    result: int
    state: int

    @property
    def latency_ms(self) -> float:
        return (self.t_ack - self.t_cmd) * 1000.0


@dataclass
class DevObs:
    attached_t: float = 0.0        # id assigned (CONFIG_REPLY / PHYS_ACK with ACK_OK)
    connected_t: float = 0.0       # first CONFIG_ACK rx or CONNECTED event
    info: Optional[InfoObs] = None
    prov: bool = False             # DEVICE_INFO was answered with ACK_PROVISIONAL
    phys_req_tx: int = 0           # PHYS_REQUESTs sent
    phys_info_rx: int = 0          # PHYS_INFOs received
    phys_ack_result: Optional[int] = None
    config_ack: List[Tuple[float, int]] = field(default_factory=list)   # (t, body id)
    cap_t: List[float] = field(default_factory=list)                    # every CAPABILITY rx
    status_hist: Deque[Tuple[float, int, int, int]] = field(default_factory=lambda: deque(maxlen=1024))  # (t, state, remaining, fault)
    state_hist: Deque[Tuple[float, int]] = field(default_factory=lambda: deque(maxlen=256))     # change-only, from STATUS
    fault_or: int = 0              # OR of every fault_flags seen
    cmd_fifo: Dict[int, Deque[float]] = field(default_factory=dict)     # cmd -> tx times awaiting an ACK
    cmd_tx: Counter = field(default_factory=Counter)
    acks: Deque[AckObs] = field(default_factory=lambda: deque(maxlen=256))
    ack_orphans: int = 0           # ACKs with no outstanding COMMAND of that kind
    orphan_hist: Deque[Tuple[float, int]] = field(default_factory=lambda: deque(maxlen=128))   # (t, cmd)
    cmd_unacked: int = 0           # COMMANDs unanswered within CMD_ACK_EXPIRE_S
    display_hist: Deque[Tuple[float, int, int]] = field(default_factory=lambda: deque(maxlen=512))  # (t, target, text_len)
    rx_t: Deque[float] = field(default_factory=lambda: deque(maxlen=1024))   # every frame from this id
    events: List[Tuple[float, str]] = field(default_factory=list)       # host lifecycle events


@dataclass
class DeviceState:
    dev_id: int
    status: str = "?"                 # host lifecycle: PROVISIONAL/CONNECTED/FAULT/...
    cls: str = "?"
    mass_g: Optional[int] = None
    act_state: Optional[int] = None
    remaining: Optional[int] = None
    last_trigger: Optional[int] = None
    fault: int = 0
    precond: List[int] = field(default_factory=list)
    n_precond: Optional[int] = None
    n_inferred: bool = False
    cap: Optional[codec.Capability] = None
    osd: Dict[int, str] = field(default_factory=dict)
    name: Optional[str] = None
    last_rx: float = 0.0
    created: float = field(default_factory=time.monotonic)   # for ageing out never-heard-from phantoms
    obs: DevObs = field(default_factory=DevObs)


@dataclass
class FeedEntry:
    wall: float
    kind: str            # 'rx' | 'tx' | 'event' | 'repl' | 'sys' | 'err' | 'walk'
    text: str
    dev: Optional[int] = None
    cls: str = ""
    hexstr: str = ""


@functools.lru_cache(maxsize=4096)
def _frame_kind(hexstr: str) -> str:
    """'keepalive', 'status' or '' for one #RX/#TX body (cached: the feed is
    redrawn often and the same frames repeat)."""
    try:
        f = codec.parse_hex_frame(hexstr)
    except Exception:
        return ""
    if not f.ok:
        return ""
    if f.plen == 0 or f.pv == codec.PV_BEACON or (f.tt == 1 and f.payload[:1] in (b"\x05", b"\x0c")):
        return "keepalive"
    if f.tt == 2 and f.payload[:1] == b"\x03":
        return "status"
    return ""


def is_keepalive(e: FeedEntry) -> bool:
    """True for the periodic link chatter, in either direction: heartbeats
    (empty frames), HOST_STATE (the host's 1 Hz heartbeat) and VERSION_BEACONs.
    The dashboards' `b` key hides these."""
    return e.kind in ("rx", "tx") and bool(e.hexstr) and _frame_kind(e.hexstr) == "keepalive"


def is_status(e: FeedEntry) -> bool:
    """True for an activation STATUS frame (either direction)."""
    return e.kind in ("rx", "tx") and bool(e.hexstr) and _frame_kind(e.hexstr) == "status"


def collapse_status(entries: List[FeedEntry]) -> List[Tuple[FeedEntry, int]]:
    """Fold each run of back-to-back STATUS entries that say the same thing
    (same direction, device and decoded text; only the time differs) into its
    newest entry, paired with the run length. Everything else passes through
    with a count of 1. Quiet mode draws the feed from this, so an unchanged
    STATUS stream is one line that updates in place."""
    out: List[Tuple[FeedEntry, int]] = []
    for e in entries:
        if out and is_status(e):
            prev, n = out[-1]
            if (is_status(prev) and prev.kind == e.kind and prev.dev == e.dev
                    and prev.text == e.text):
                out[-1] = (e, n + 1)
                continue
        out.append((e, 1))
    return out


class Model:
    def __init__(self) -> None:
        self.host = HostState()
        self.devs: Dict[int, DeviceState] = {}
        self.ctx = DecodeCtx()
        self.rx_times: Deque[float] = deque(maxlen=2000)
        self.rx_total = 0
        self.tx_total = 0
        self.bad_total = 0
        self.last_frame_t = 0.0
        self._status_dev: Optional[int] = None  # `status` text: which dev the p<i>= lines belong to
        self.connected_at = 0.0
        # Observations. `lock` guards the deques: on_line() holds it while
        # ingesting; readers copy under it.
        self.lock = threading.RLock()
        self.clock = 0.0                          # wall time of the last ingested line
        self.frames: Deque[FrameObs] = deque(maxlen=FRAME_HISTORY)
        self.beacon_rx_t: Deque[float] = deque(maxlen=256)
        self.last_reset_tx_t = 0.0                # RESET_REQUEST we transmitted
        self.last_host_state_tx_t = 0.0
        self.last_attach_t = 0.0                  # last id assignment (any device)
        self.rejects: List[Tuple[float, int]] = []   # CONFIG_REPLY rejects (t, ack)
        # Discovery in flight at id 0x01, moved onto the device on assignment.
        self.pending_info: Optional[InfoObs] = None
        self._pending_prov = False
        self._pending_phys_req = 0
        self._pending_phys_info = 0
        self._pending_phys_ack: Optional[int] = None
        self._pending_phys_mass = 0

    # -- observation helpers ------------------------------------------------
    def frames_since(self, since: float = 0.0, direction: Optional[str] = None,
                     tt: Optional[int] = None, msg: Optional[int] = None,
                     dev: Optional[int] = None) -> List[FrameObs]:
        """Frames with t > since matching the given filters (copied under the lock)."""
        with self.lock:
            out = [f for f in self.frames if f.t > since]
        if direction is not None:
            out = [f for f in out if f.dir == direction]
        if tt is not None:
            out = [f for f in out if f.tt == tt]
        if msg is not None:
            out = [f for f in out if f.msg == msg]
        if dev is not None:
            out = [f for f in out if f.dev == dev]
        return out

    def _beacon_between(self, t0: float, t1: float) -> bool:
        return any(t0 < t < t1 for t in self.beacon_rx_t)

    def _expire_cmds(self, obs: DevObs, now: float) -> None:
        for q in obs.cmd_fifo.values():
            while q and now - q[0] > CMD_ACK_EXPIRE_S:
                q.popleft()
                obs.cmd_unacked += 1

    # -- helpers -----------------------------------------------------------
    def dev(self, dev_id: int) -> DeviceState:
        d = self.devs.get(dev_id)
        if d is None:
            d = DeviceState(dev_id)
            self.devs[dev_id] = d
        return d

    @staticmethod
    def _is_phantom(s: "DeviceState") -> bool:
        # Created by a TX COMMAND to an id that was never assigned and never answered
        # (e.g. the operator typing `enable 9`): never the default device, and reaped.
        return not s.last_rx and s.status == "?"

    def first_dev(self) -> Optional[int]:
        cands = [d for d, s in self.devs.items() if not self._is_phantom(s)]
        live = sorted(d for d in cands if self.devs[d].status not in ("FAULT", "EXPENDED"))
        if live:
            return live[0]
        return min(cands) if cands else None

    def rx_rate(self) -> float:
        now = time.monotonic()
        while self.rx_times and now - self.rx_times[0] > 1.0:
            self.rx_times.popleft()
        return float(len(self.rx_times))

    def purge(self) -> None:
        now = time.monotonic()
        dead = []
        for k, d in self.devs.items():
            if d.last_rx and now - d.last_rx > DEV_PURGE_S and d.status in ("FAULT", "UNKNOWN", "?"):
                dead.append(k)                                   # a once-live device gone quiet
            elif self._is_phantom(d) and now - d.created > DEV_PURGE_S:
                dead.append(k)                                   # a phantom that never answered
        for k in dead:
            del self.devs[k]

    # -- ingest ------------------------------------------------------------
    def on_line(self, kind: str, text: str, wall: float) -> Optional[FeedEntry]:
        with self.lock:
            if wall > self.clock:
                self.clock = wall
            return self._on_line(kind, text, wall)

    def _on_line(self, kind: str, text: str, wall: float) -> Optional[FeedEntry]:
        if kind == "rec":
            return self._on_record(text, wall)
        if kind == "event":
            self._on_event(text, wall)
            return FeedEntry(wall, "event", text)
        if kind == "walk":
            return FeedEntry(wall, "walk", text)
        if kind == "sys":
            if text.startswith("connected"):
                self.connected_at = time.monotonic()
                self.host.mon_on = False
                self.host.mon_seen = False
            return FeedEntry(wall, "sys", text)
        # repl
        self._on_repl(text)
        return FeedEntry(wall, "repl", text)

    def _on_record(self, text: str, wall: float) -> Optional[FeedEntry]:
        if text.startswith("#RX ") or text.startswith("#TX "):
            direction = "rx" if text[1] == "R" else "tx"
            hexstr = text[4:].strip()
            f = codec.parse_hex_frame(hexstr)
            tag, summary = codec.summarize(f, self.ctx)
            now = time.monotonic()
            self.last_frame_t = now
            if direction == "rx":
                self.rx_total += 1
                self.rx_times.append(now)
            else:
                self.tx_total += 1
            if not f.ok:
                self.bad_total += 1
                return FeedEntry(wall, "err", summary, f.dev or None, tag, hexstr)
            self.frames.append(FrameObs(wall, direction, f.pv, f.tt, f.dev, f.msg_id, f.payload, summary))
            self._apply_frame(f, direction, now, wall)
            return FeedEntry(wall, direction, summary, f.dev, tag, hexstr)
        if text.startswith("#ST"):
            d = codec.parse_st(text) or {}
            h = self.host
            try:
                h.armed = d.get("armed") == "1"
                h.thr = int(d.get("thr", h.thr))
                h.flight = int(d.get("flight", h.flight))
                h.power = int(d.get("power", h.power))
                h.auto = d.get("auto", "1") == "1"
                h.aout = d.get("aout", h.aout)
                h.mv = int(d.get("mv", h.mv))
                h.gpio3 = d.get("gpio3", h.gpio3)
                h.gpio4 = d.get("gpio4", h.gpio4)
                h.run = d.get("run") == "1"
                # Older firmware omits these three: keep the defaults.
                h.airframe = d.get("airframe", "1" if h.airframe else "0") == "1"
                h.hb = d.get("hb", "1" if h.hb else "0") == "1"
                h.warn = int(d.get("warn", f"{h.warn:02x}"), 16)
            except ValueError:
                pass
            h.updated = time.monotonic()
            h.source = "mon"
            return None
        if text.startswith("#MON"):
            d = codec.parse_mon(text) or {}
            self.host.mon_on = d.get("on") == "1"
            self.host.mon_seen = True
            self.host.board = d.get("board", self.host.board)
            try:
                self.host.mask = int(d.get("mask", "ff"), 16)
            except ValueError:
                pass
            return FeedEntry(wall, "sys", text)
        if text.startswith("#DROP"):
            d = codec.parse_drop(text) or {}
            try:
                self.host.rx_ovf = int(d.get("rx_ovf", 0))
                self.host.masked = int(d.get("masked", 0))
                self.host.ring_ovf = int(d.get("ring_ovf", 0))
                self.host.bp = int(d.get("bp", 0))
            except ValueError:
                pass
            return FeedEntry(wall, "err", text)
        return FeedEntry(wall, "sys", text)

    def _apply_frame(self, f: codec.Frame, direction: str, now: float, wall: float) -> None:
        p = f.payload
        if f.pv == codec.PV_BEACON:
            if direction == "rx":
                self.beacon_rx_t.append(wall)
            return
        if f.plen == 0 and direction == "tx":
            return
        # Any addressed frame from an assigned id refreshes that device.
        if direction == "rx" and 0x02 <= f.dev <= 0xFE:
            d = self.dev(f.dev)
            d.last_rx = now
            d.obs.rx_t.append(wall)
            if f.tt != 1:
                d.cls = TRAFFIC.get(f.tt, f"T{f.tt:02x}")
        if f.plen == 0:
            return
        m = p[0]
        if f.tt == 1:
            if m == 1 and direction == "rx" and len(p) >= 7:            # DEVICE_INFO
                pi = self.pending_info
                if pi is None or wall - pi.t_last > DEVICE_INFO_BURST_S:
                    pi = InfoObs(t_first=wall, beacon_before=self._beacon_between(self.last_attach_t, wall))
                    self.pending_info = pi
                    self._pending_prov = False
                    self._pending_phys_req = self._pending_phys_info = 0
                    self._pending_phys_ack = None
                    self._pending_phys_mass = 0
                pi.t_last, pi.n = wall, pi.n + 1
                pi.cls_tt, pi.iface, pi.cv_min, pi.cv_max = p[1], p[2], p[3], p[4]
                pi.mass = int.from_bytes(p[5:7], "little")
            elif m == 2 and direction == "tx" and len(p) >= 3:          # CONFIG_REPLY
                if p[1] == 0 and p[2] != 0:
                    self._attach_info(p[2], wall)
                elif p[1] == 0x04:                                      # ACK_PROVISIONAL
                    self._pending_prov = True
                else:
                    self.rejects.append((wall, p[1]))
            elif m == 9 and direction == "tx":                          # PHYS_REQUEST
                if 0x02 <= f.dev <= 0xFE:
                    self.dev(f.dev).obs.phys_req_tx += 1
                else:
                    self._pending_phys_req += 1
            elif m == 11 and direction == "tx" and len(p) >= 3:         # PHYS_ACK (may terminate provisional)
                if 0x02 <= f.dev <= 0xFE:
                    self.dev(f.dev).obs.phys_ack_result = p[1]
                else:
                    self._pending_phys_ack = p[1]
                if p[1] == 0 and p[2] != 0:
                    self._attach_info(p[2], wall)
            elif m == 6 and direction == "rx":                          # CONFIG_ACK
                d = self.dev(f.dev)
                d.obs.config_ack.append((wall, p[1] if len(p) >= 2 else -1))
                d.obs.connected_t = d.obs.connected_t or wall
                if d.status in ("?", "PROVISIONAL", "UNKNOWN"):
                    d.status = "CONNECTED"
            elif m == 4 and direction == "rx":                          # NAME_REPLY
                self.dev(f.dev).name = p[1:].decode("ascii", "replace")
            elif m == 5 and direction == "tx":                          # HOST_STATE
                self.last_host_state_tx_t = wall
            elif m == 13 and direction == "tx":                         # RESET_REQUEST
                self.last_reset_tx_t = wall
            elif m == 10 and direction == "rx" and len(p) >= 3:         # PHYS_INFO
                if 0x02 <= f.dev <= 0xFE:
                    d = self.dev(f.dev)
                    d.mass_g = int.from_bytes(p[1:3], "little")
                    d.obs.phys_info_rx += 1
                else:
                    self._pending_phys_info += 1
                    self._pending_phys_mass = int.from_bytes(p[1:3], "little")
        elif f.tt == 2 and direction == "tx":
            if m == 2 and len(p) >= 2:                                  # COMMAND
                obs = self.dev(f.dev).obs
                self._expire_cmds(obs, wall)
                obs.cmd_fifo.setdefault(p[1], deque()).append(wall)
                obs.cmd_tx[p[1]] += 1
        elif f.tt == 2 and direction == "rx":
            d = self.dev(f.dev)
            if m == 1:                                                  # CAPABILITY
                d.obs.cap_t.append(wall)
                cap = parse_capability(p)
                if cap:
                    d.cap = cap
                    d.n_precond = cap.n_precond
                    d.n_inferred = False
                    self.ctx.n_precond[f.dev] = cap.n_precond
                    if len(d.precond) != cap.n_precond:
                        d.precond = [0] * cap.n_precond
            elif m == 3:                                                # STATUS
                st = parse_status(p, f.dev, self.ctx)
                if st:
                    d.act_state, d.remaining = st.state, st.remaining
                    d.last_trigger, d.fault = st.last_trigger, st.fault
                    d.precond = st.precond
                    if st.n_inferred:
                        d.n_inferred = True
                        d.n_precond = len(st.precond)
                    d.obs.status_hist.append((wall, st.state, st.remaining, st.fault))
                    d.obs.fault_or |= st.fault
                    if not d.obs.state_hist or d.obs.state_hist[-1][1] != st.state:
                        d.obs.state_hist.append((wall, st.state))
            elif m == 4 and len(p) >= 4:                                # ACK
                d.act_state = p[3]
                q = d.obs.cmd_fifo.get(p[1])
                if q:
                    d.obs.acks.append(AckObs(q.popleft(), wall, p[1], p[2], p[3]))
                else:
                    d.obs.ack_orphans += 1
                    d.obs.orphan_hist.append((wall, p[1]))
            elif m == 6 and len(p) >= 3:                                # DISPLAY_TEXT
                tlen = p[2]
                d.obs.display_hist.append((wall, p[1], tlen))
                if tlen:
                    d.osd[p[1]] = p[3:3 + tlen].decode("ascii", "replace")
                else:
                    d.osd.pop(p[1], None)

    def _attach_info(self, dev_id: int, wall: float = 0.0) -> None:
        pi = self.pending_info
        cur = self.devs.get(dev_id)
        if (pi is not None and cur is not None and cur.obs.info is not None and cur.obs.attached_t
                and pi.t_first - cur.obs.info.t_last <= DEVICE_INFO_BURST_S):
            # Duplicate reply to a retried DEVICE_INFO (§3.3.1 dedup): same
            # session, so fold the retry into its burst and keep the state.
            cur.obs.info.n += pi.n
            cur.obs.info.t_last = pi.t_last
            self.pending_info = None
            return
        if pi is not None:
            # A completed discovery assigns this id: start a fresh session so a
            # recycled id never inherits the previous device's OSD / capability /
            # precond / fault (spec §6.8: the DISPLAY_TEXT table is session-scoped).
            # Only reset when a discovery is actually in flight; a stray/duplicate
            # assignment (pi is None) must not wipe a live session.
            d = DeviceState(dev_id)
            self.devs[dev_id] = d
            self.ctx.n_precond.pop(dev_id, None)
            d.cls = TRAFFIC.get(pi.cls_tt, f"T{pi.cls_tt:02x}")
            if self._pending_phys_mass or pi.mass:
                d.mass_g = self._pending_phys_mass or pi.mass
            o = d.obs
            o.info, o.prov = pi, self._pending_prov
            o.phys_req_tx += self._pending_phys_req
            o.phys_info_rx += self._pending_phys_info
            if self._pending_phys_ack is not None:
                o.phys_ack_result = self._pending_phys_ack
            o.attached_t = wall
            self.last_attach_t = wall
            self.pending_info = None
            self._pending_prov = False
            self._pending_phys_req = self._pending_phys_info = 0
            self._pending_phys_ack = None
            self._pending_phys_mass = 0
        else:
            d = self.dev(dev_id)
        if d.status == "?":
            d.status = "PROVISIONAL"

    def _on_event(self, text: str, wall: float = 0.0) -> None:
        m = codec.RE_HOST_DEV_STATUS.match(text)
        if m:
            d = self.dev(int(m.group(1)))
            d.status = m.group(2)
            d.last_rx = d.last_rx or time.monotonic()
            d.obs.events.append((wall, m.group(2)))
            if m.group(2) == "CONNECTED":
                d.obs.connected_t = d.obs.connected_t or wall
            return
        m = codec.RE_STAGE.match(text)
        if m and self.host.source != "mon":
            self.host.armed = m.group(2) == "1"
            self.host.thr = int(m.group(3))
            self.host.flight = FLIGHT_BY_NAME.get(m.group(4), self.host.flight)
            self.host.updated = time.monotonic()
            self.host.source = "text"

    def _on_repl(self, text: str) -> None:
        m = codec.RE_STATUS_HOST.match(text)
        if m:
            if self.host.source != "mon":
                self.host.armed = m.group(1) == "1"
                self.host.thr = int(m.group(2))
                self.host.flight = FLIGHT_BY_NAME.get(m.group(3), self.host.flight)
                self.host.auto = m.group(4) == "on"
                self.host.updated = time.monotonic()
                self.host.source = "text"
            return
        m = codec.RE_STATUS_POWER.match(text)
        if m:
            if self.host.source != "mon":
                self.host.power = int(m.group(1))
            return
        m = codec.RE_STATUS_DEV.match(text)
        if m:
            dev_id = int(m.group(1))
            d = self.dev(dev_id)
            d.cls = "ACT"
            d.act_state = ACT_STATE_BY_NAME.get(m.group(2), d.act_state)
            d.remaining = int(m.group(3))
            n = int(m.group(4))
            d.n_precond = n
            d.n_inferred = False
            self.ctx.n_precond[dev_id] = n
            if len(d.precond) != n:
                d.precond = [0] * n
            if d.status == "?":
                d.status = "CONNECTED"
            d.last_rx = d.last_rx or time.monotonic()
            self._status_dev = dev_id
            return
        m = codec.RE_STATUS_PRE.match(text)
        if m and self._status_dev is not None:
            d = self.devs.get(self._status_dev)
            i = int(m.group(1))
            if d and i < len(d.precond):
                d.precond[i] = PRECOND_BY_NAME.get(m.group(2), d.precond[i])
            return
        self._status_dev = None


def drain(lines: "queue.Queue", model: Model) -> List[FeedEntry]:
    """Feed every queued link line into the model; return the feed entries produced."""
    out: List[FeedEntry] = []
    while True:
        try:
            ln = lines.get_nowait()
        except queue.Empty:
            return out
        e = model.on_line(ln.kind, ln.text, ln.wall)
        if e is not None:
            out.append(e)
