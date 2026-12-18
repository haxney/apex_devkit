"""On-wire view of APEX frames, and a checker for captured byte streams (stdlib only).

On the wire a frame is its COBS encoding followed by one 0x00 delimiter (Core
§3.1.4). The firmware's #RX/#TX records carry the COBS bytes without that
delimiter. The checker applies the same pre-decode gate as the APEX library's
framer (§3.1.6, apex_framer.c): leading code byte >= 4 and non-zero PV/TT/ID
at encoded offsets 1..3, then COBS decode, length and CRC.
"""

from __future__ import annotations

import os
import re
import struct
from dataclasses import dataclass
from typing import List, Optional

import apex_codec as codec

BAUD = 115200
BITS_PER_BYTE = 10  # 8N1: start + 8 data + stop


def wire_bytes(enc: bytes) -> bytes:
    """The exact bytes on the UART for one encoded frame body."""
    return bytes(enc) + b"\x00"


def hexs(b: bytes) -> str:
    return " ".join(f"{x:02x}" for x in b)


def wire_line(enc: bytes) -> str:
    w = wire_bytes(enc)
    ms = len(w) * BITS_PER_BYTE * 1000.0 / BAUD
    return f"wire {hexs(w)}   ({len(w)} B, {ms:.2f} ms @ {BAUD} 8N1)"


def field_lines(enc: bytes) -> List[str]:
    """Field-by-field breakdown of one encoded frame body."""
    out: List[str] = []
    if not enc:
        return ["(empty)"]
    out.append(f"cobs code {enc[0]:02x} ({enc[0] - 1} data bytes follow before the first decoded 00"
               " or the frame end)"
               + ("" if enc[0] >= 4 else "  <-- must be >= 4: receiver drops this"))
    f = codec.parse_encoded(enc)
    try:
        dec = codec.cobs_decode(enc)
    except codec.CodecError:
        out.append("COBS decode failed: code bytes point past the end of the frame")
        return out
    if len(dec) < codec.HEADER_LEN + codec.CRC_LEN:
        out.append(f"decoded {hexs(dec)}  <-- too short ({len(dec)} B, need >= 6)")
        return out
    pv, tt, dev, ln = dec[0], dec[1], dec[2], dec[3]
    out.append(f"decoded {hexs(dec)}")
    pv_name = "beacon" if pv == codec.PV_BEACON else ("v1" if pv == codec.PV_V1 else "?")
    out.append(f"header  PV={pv:02x} ({pv_name})  TT={tt:02x} ({codec.name(codec.TRAFFIC_LONG, tt, '?')})"
               f"  ID={dev:02x}  LEN={ln}")
    payload = dec[codec.HEADER_LEN:-codec.CRC_LEN]
    if payload:
        out.append(f"payload {hexs(payload)}")
    crc_rx = struct.unpack("<H", dec[-codec.CRC_LEN:])[0]
    crc_calc = codec.crc16_ccitt_false(dec[:-codec.CRC_LEN])
    ok = "ok" if crc_rx == crc_calc else f"BAD, expected {crc_calc:04x} (bytes {crc_calc & 0xff:02x} {crc_calc >> 8:02x})"
    out.append(f"crc     {crc_rx:04x} (little-endian, CRC-16/CCITT-FALSE over header+payload) {ok}")
    if f.error == "len":
        out.append(f"LEN={ln} but payload is {len(payload)} B")
    return out


# ---------------------------------------------------------------------------
# Captured-stream checker
# ---------------------------------------------------------------------------


UNJUDGED = ("partial", "incomplete")  # fragments at the capture edges


@dataclass
class StreamFrame:
    offset: int            # byte offset of the frame's first byte in the capture
    enc: bytes             # COBS bytes, delimiter excluded
    verdict: str           # 'ok' | 'gate' | 'cobs' | 'short' | 'len' | 'crc' | 'partial' | 'incomplete'
    reason: str
    summary: str = ""
    tag: str = ""


def gate_reason(enc: bytes) -> Optional[str]:
    """The library framer's pre-decode drop rules, or None if the frame passes."""
    if len(enc) < 5:
        return f"only {len(enc)} B before the 0x00 (a legal frame has >= 5)"
    if enc[0] < 4:
        return f"leading COBS code byte {enc[0]:02x} < 04"
    if enc[1] == 0x00:
        return "PV byte is 00 (v0 / illegal)"
    if enc[2] == 0x00:
        return "traffic-type byte is 00"
    if enc[3] == 0x00:
        return "device-ID byte is 00"
    return None


def check_stream(data: bytes, ctx: Optional[codec.DecodeCtx] = None) -> List[StreamFrame]:
    """Split a raw UART capture on 0x00 and judge every frame."""
    ctx = ctx or codec.DecodeCtx()
    frames: List[StreamFrame] = []
    start = 0
    for i, b in enumerate(data):
        if b != 0x00:
            continue
        enc = data[start:i]
        if enc:
            fr = _judge(start, enc, ctx)
            if start == 0 and fr.verdict == "gate":
                # The capture began mid-frame: a first chunk that cannot even be a
                # frame start is the tail of an earlier frame, not a bad frame.
                fr = StreamFrame(0, enc, "partial", "capture starts mid-frame (tail of an earlier frame)")
            frames.append(fr)
        start = i + 1
    if start < len(data):
        frames.append(StreamFrame(start, data[start:], "incomplete",
                                  "no 0x00 delimiter after these bytes (capture cut, or not APEX)"))
    return frames


def _judge(offset: int, enc: bytes, ctx: codec.DecodeCtx) -> StreamFrame:
    g = gate_reason(enc)
    if g is not None:
        return StreamFrame(offset, enc, "gate", g)
    f = codec.parse_encoded(enc)
    if f.ok and f.tt == 2 and f.payload[:1] == b"\x01":
        cap = codec.parse_capability(f.payload)
        if cap is not None:
            ctx.n_precond[f.dev] = cap.n_precond
    tag, summary = codec.summarize(f, ctx)
    if f.ok:
        return StreamFrame(offset, enc, "ok", "", summary, tag)
    return StreamFrame(offset, enc, f.error or "?", summary, summary, tag)


def verdict(frames: List[StreamFrame], total: int) -> str:
    good = sum(1 for f in frames if f.verdict == "ok")
    bad = sum(1 for f in frames if f.verdict not in UNJUDGED + ("ok",))
    if total == 0:
        return "no bytes"
    if good and not bad:
        return f"looks like valid APEX: {good} good frame(s), none bad"
    if good:
        return (f"mostly APEX: {good} good, {bad} bad. A few bad frames at the start of a capture "
                "are normal (joined mid-frame); steady errors point at noise, ground or baud")
    if not any(f.verdict not in UNJUDGED for f in frames) and total > codec.MAX_ENCODED:
        return (f"not APEX framing: {total} B with no 0x00 delimiter. Likely a baud-rate mismatch "
                "(APEX is 115200 8N1), inverted levels, or the wrong pin")
    return ("no valid frame: every frame fails the checks. Likely a baud-rate mismatch "
            "(APEX is 115200 8N1), a missing common ground, or a non-APEX source")


# ---------------------------------------------------------------------------
# Input parsing
# ---------------------------------------------------------------------------

_HEX_TEXT = re.compile(r"^[\s0-9a-fA-FxX,;:\-\[\]]*$")


def parse_hex_text(s: str) -> bytes:
    """'07 ff 01', '07ff01', '0x07,0xFF', multi-line dumps with an offset column."""
    toks: List[str] = []
    for line in s.splitlines():
        line = line.split("#", 1)[0].strip()
        if not line:
            continue
        parts = re.split(r"[\s,;\[\]]+", line)
        # Drop a leading 'offset:' column (e.g. '00000010: 07 ff ...').
        if parts and parts[0].endswith(":"):
            parts = parts[1:]
        for p in parts:
            p = p.strip(":-")
            if p[:2].lower() == "0x":
                p = p[2:]
            if not p:
                continue
            if len(p) % 2:
                raise ValueError(f"odd number of hex digits in {p!r}")
            toks.append(p)
    return bytes.fromhex("".join(toks))


def load_capture(arg: str, stdin=None) -> bytes:
    """Hex text, a file of hex text, or a raw binary file ('-' = stdin)."""
    if arg == "-":
        raw = (stdin.buffer.read() if hasattr(stdin, "buffer") else stdin.read())
    elif os.path.isfile(arg):
        with open(arg, "rb") as fh:
            raw = fh.read()
    else:
        return parse_hex_text(arg)
    if isinstance(raw, str):
        raw = raw.encode("latin1")
    try:
        text = raw.decode("ascii")
    except UnicodeDecodeError:
        return raw
    if text.strip() and _HEX_TEXT.match(text):
        return parse_hex_text(text)
    return raw


def report(data: bytes, show_fields: bool = True) -> List[str]:
    frames = check_stream(data)
    out = [f"{len(data)} bytes, {len(frames)} frame(s) (split on 0x00)", ""]
    for n, f in enumerate(frames):
        mark = "OK " if f.verdict == "ok" else ("..." if f.verdict in UNJUDGED else "BAD")
        head = f"[{n}] @{f.offset:<5} {mark} "
        if f.verdict == "ok":
            out.append(head + f"{f.tag:<3} dev {f.enc[3]:02x}  {f.summary}")
        else:
            out.append(head + f.reason)
        out.append(f"      {wire_line(f.enc) if f.verdict != 'incomplete' else 'bytes ' + hexs(f.enc)}")
        if show_fields and f.verdict not in UNJUDGED + ("gate",):
            out.extend("      " + ln for ln in field_lines(f.enc))
        out.append("")
    out.append("verdict: " + verdict(frames, len(data)))
    return out
