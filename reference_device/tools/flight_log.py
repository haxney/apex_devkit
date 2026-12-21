"""Flight log: decode what the reference device recorded in flash.

The firmware side is App/Src/flog_enc.c (record format in App/Inc/flog_enc.h)
and App/Src/dev_flog.c (flash layout, `flog dump`). This module turns a
`flog dump` transcript or a raw .bin into sessions (one per power-up that saw
APEX traffic) and writes each one as an ordinary session log, the same
`<time> rec #RX <hex>` lines apex_device_tui records, so `--replay` and the
walks' replay work on a flight unchanged.

Times: the board has no clock, so a session's times are ms since its
power-up. Pass `start` (the wall time of that power-up) to anchor them;
otherwise they are laid on 2000-01-01 00:00:00 local, which reads as uptime.

Every frame keeps its own time to the millisecond, folded copies included: a
REPEAT record leaves out a copy's bytes, not its stamp.

The board keeps the log as a ring (App/Src/flog_ring.c) and dumps it oldest
first as one stream. Once the ring has wrapped, the stream can start inside a
session whose beginning was written over: those bytes cannot be decoded (the
session's start time and its earlier frames, which REPEAT records copy, are
gone) and are counted by leading_orphan(), not turned into a session.
"""

from __future__ import annotations

import binascii
import time
from dataclasses import dataclass, field
from typing import Iterable, List, Optional, Set, Tuple

QW = 16
CAPACITY = 31 * (8192 - QW)   # flog_ring_capacity(): 32 sectors, one kept erased

REC_PAD, REC_BOOT, REC_RX, REC_TX, REC_REPEAT, REC_PINS, REC_EVENT = range(7)
REC_ERASED = 0xFF
BOOT_MAGIC = b"\x01FLG"
BOOT_LEN = 12
HIST = 8              # FLOG_HIST: longest folded cycle
FORMAT_VERSION = 1

EVENT_NAMES = {1: "rx_error", 2: "rx_oversize"}

UPTIME_EPOCH = time.mktime((2000, 1, 1, 0, 0, 0, 0, 0, -1))


class DumpError(Exception):
    pass


@dataclass
class Event:
    t_ms: int            # ms since power-up
    kind: str            # 'rx' | 'tx' | 'pins' | 'event'
    data: bytes = b""    # frame bytes (COBS-encoded, delimiter excluded)
    value: int = 0       # pins bits / event code
    copied: bool = False # frame stood for by a REPEAT record


@dataclass
class Session:
    seq: int
    offset: int          # where its BOOT record sits in the log
    boot_ms: int         # uptime when the session started (first APEX byte)
    pins: int            # connector pins at that moment
    version: int
    events: List[Event] = field(default_factory=list)
    stored_bytes: int = 0
    truncated: Optional[str] = None   # why decoding stopped early, if it did

    @property
    def frames(self) -> List[Event]:
        return [e for e in self.events if e.kind in ("rx", "tx")]

    @property
    def duration_ms(self) -> int:
        return (self.events[-1].t_ms - self.boot_ms) if self.events else 0.0

    def summary(self) -> str:
        fr = self.frames
        copied = sum(1 for e in fr if e.copied)
        raw = sum(len(e.data) for e in fr)
        line = (f"session {self.seq}: {self.duration_ms / 1000:.1f} s, {len(fr)} frames "
                f"({sum(1 for e in fr if e.kind == 'rx')} rx / {sum(1 for e in fr if e.kind == 'tx')} tx, "
                f"{copied} folded), {self.stored_bytes} bytes in flash for {raw} bytes of frames")
        ev = [e for e in self.events if e.kind == "event"]
        if ev:
            line += ", events: " + ", ".join(sorted({EVENT_NAMES.get(e.value, str(e.value)) for e in ev}))
        if self.truncated:
            line += f"  [cut short: {self.truncated}]"
        return line


# ---------------------------------------------------------------------------
# `flog dump` transcript -> bytes
# ---------------------------------------------------------------------------

def parse_dump(lines: Iterable[str]) -> Tuple[bytes, Set[int]]:
    """The bytes and the ECC-failed quad-word offsets from `#FLOG` lines.
    Other lines are ignored; raises DumpError if the dump is incomplete or
    fails its CRC."""
    size = None
    buf = bytearray()
    bad: Set[int] = set()
    end = None
    for raw in lines:
        s = raw.strip()
        i = s.find("#FLOG ")
        if i < 0:
            continue
        parts = s[i:].split()
        if len(parts) < 2:
            continue
        tag = parts[1]
        if tag == "begin":
            kv = dict(p.split("=", 1) for p in parts[2:] if "=" in p)
            size = int(kv["size"])
            if int(kv.get("ver", FORMAT_VERSION)) != FORMAT_VERSION:
                raise DumpError(f"log format version {kv.get('ver')} (this tool reads {FORMAT_VERSION})")
            buf.clear()
            bad.clear()
        elif tag == "bad" and len(parts) >= 3:
            bad.add(int(parts[2], 16))
        elif tag == "d" and len(parts) >= 4:
            off = int(parts[2], 16)
            if off != len(buf):
                raise DumpError(f"dump line at offset {off:#x}, expected {len(buf):#x} (lost a line?)")
            buf += bytes.fromhex(parts[3])
        elif tag == "end":
            kv = dict(p.split("=", 1) for p in parts[2:] if "=" in p)
            end = (int(kv["size"]), int(kv["crc"], 16))
    if size is None:
        raise DumpError("no '#FLOG begin' line")
    if end is None:
        raise DumpError(f"no '#FLOG end' line ({len(buf)} of {size} bytes received)")
    if len(buf) != size or end[0] != size:
        raise DumpError(f"received {len(buf)} bytes, the board reported {size}")
    crc = binascii.crc32(bytes(buf)) & 0xFFFFFFFF
    if crc != end[1]:
        raise DumpError(f"CRC mismatch: got {crc:08x}, the board sent {end[1]:08x}")
    return bytes(buf), bad


# ---------------------------------------------------------------------------
# bytes -> sessions
# ---------------------------------------------------------------------------

class _Cut(Exception):
    pass


def _session_starts(data: bytes, bad: Set[int]) -> List[int]:
    return [off for off in range(0, len(data) - QW + 1, QW)
            if off not in bad and data[off:off + 4] == BOOT_MAGIC]


def _written_end(data: bytes, start: int, end: int, bad: Set[int]) -> int:
    """One past the last quad-word in [start, end) that holds data: bytes
    beyond it were never written (a power cut, or the gap before a new boot)."""
    off = end
    while off > start:
        q = data[off - QW:off]
        if (off - QW) in bad or q != b"\xff" * QW:
            break
        off -= QW
    for b in sorted(bad):
        if start <= b < off:
            return b
    return off


def leading_orphan(data: bytes, bad: Optional[Set[int]] = None) -> int:
    """Bytes ahead of the first session that hold data: the rest of a session
    whose start the ring wrote over (0 if the stream starts at a session)."""
    bad = bad or set()
    starts = _session_starts(data, bad)
    head = data[:starts[0]] if starts else data
    return len(head) if any(b not in (REC_PAD, REC_ERASED) for b in head) else 0


def decode(data: bytes, bad: Optional[Set[int]] = None) -> List[Session]:
    bad = bad or set()
    starts = _session_starts(data, bad)
    sessions = []
    for i, start in enumerate(starts):
        nxt = starts[i + 1] if i + 1 < len(starts) else len(data)
        sessions.append(_decode_session(data, start, _written_end(data, start, nxt, bad), nxt, bad))
    return sessions


def _decode_session(data: bytes, start: int, end: int, nxt: int, bad: Set[int]) -> Session:
    b = data[start:start + BOOT_LEN]
    boot_ms = int.from_bytes(b[8:12], "little")
    s = Session(seq=int.from_bytes(b[6:8], "little"), offset=start, boot_ms=boot_ms,
                pins=b[5], version=b[4], stored_bytes=end - start)
    if s.version != FORMAT_VERSION:
        s.truncated = f"format version {s.version}"
        return s
    pos = start + BOOT_LEN
    t = boot_ms
    frames: List[Event] = []

    def byte() -> int:
        nonlocal pos
        if pos >= end:
            raise _Cut("record runs past the written data")
        v = data[pos]
        pos += 1
        return v

    def varint() -> int:
        v = shift = 0
        while True:
            c = byte()
            v |= (c & 0x7F) << shift
            if c < 0x80:
                return v
            shift += 7
            if shift > 28:
                raise _Cut("malformed varint")

    try:
        while pos < end:
            typ = byte()
            if typ == REC_PAD:
                continue
            if typ == REC_ERASED:
                pos = (pos + QW - 1) // QW * QW
                continue
            if typ in (REC_RX, REC_TX):
                t += varint()
                n = varint()
                if pos + n > end:
                    raise _Cut("frame runs past the written data")
                ev = Event(t, "rx" if typ == REC_RX else "tx", bytes(data[pos:pos + n]))
                pos += n
                frames.append(ev)
                s.events.append(ev)
            elif typ == REC_REPEAT:
                period = byte()
                count = varint()
                if not 1 <= period <= min(len(frames), HIST) or count == 0:
                    raise _Cut(f"REPEAT period {period} with {len(frames)} frames of history")
                for _ in range(count):
                    t += varint()
                    src = frames[-period]
                    ev = Event(t, src.kind, src.data, copied=True)
                    frames.append(ev)
                    s.events.append(ev)
            elif typ in (REC_PINS, REC_EVENT):
                t += varint()
                v = byte()
                s.events.append(Event(t, "pins" if typ == REC_PINS else "event", value=v))
            else:
                raise _Cut(f"unknown record type {typ:#04x} at offset {pos - 1:#x}")
    except _Cut as e:
        s.truncated = str(e)
    if end in bad:  # _written_end stopped at it
        s.truncated = f"quad-word at {end:#x} failed ECC (power cut mid-write)"
    return s


# ---------------------------------------------------------------------------
# sessions -> session logs
# ---------------------------------------------------------------------------

def _stamp(wall: float) -> str:
    ms = int(round((wall % 1) * 1000))
    if ms == 1000:
        wall, ms = wall + 1 - (wall % 1), 0
    return time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(wall)) + f".{ms:03d}"


def session_log_lines(s: Session, start: Optional[float] = None, board: str = "H533",
                      maxenc: int = 264) -> List[str]:
    """`s` as the lines of an apex_device_tui session log. `start` = wall time
    of the session's power-up (None: uptime on 2000-01-01)."""
    base = start if start is not None else UPTIME_EPOCH
    t0 = base + s.boot_ms / 1000.0
    out = [
        f"{_stamp(t0)} sys flight log session {s.seq}: times are "
        + ("anchored to the given start" if start is not None else "uptime since power-up (2000-01-01 = boot)"),
        f"{_stamp(t0)} rec #MON on role=device board={board} proto=1 maxenc={maxenc}",
        f"{_stamp(t0)} sys flight log: pin3={s.pins & 1} pin4={(s.pins >> 1) & 1} at session start",
    ]
    for e in s.events:
        ts = _stamp(base + e.t_ms / 1000.0)
        if e.kind in ("rx", "tx"):
            out.append(f"{ts} rec #{e.kind.upper()} {e.data.hex()}")
        elif e.kind == "pins":
            out.append(f"{ts} sys flight log: pin3={e.value & 1} pin4={(e.value >> 1) & 1}")
        else:
            out.append(f"{ts} sys flight log: event {EVENT_NAMES.get(e.value, e.value)}")
    if s.truncated:
        out.append(f"{_stamp(base + (s.events[-1].t_ms if s.events else s.boot_ms) / 1000.0)} "
                   f"sys flight log: session cut short ({s.truncated})")
    return out
