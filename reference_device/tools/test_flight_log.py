"""Flight log: the firmware's encoder (flog_enc.c, via :flog_enc_host) against
the PC decoder (flight_log.py), on traffic shaped like a real flight: three
unchanged heartbeat frames a second from two clocks that drift past each
other, state changes, pin and error events, power cuts, ECC-failed flash."""

import binascii
import os
import subprocess
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import flight_log as fl  # noqa: E402
import serial_link  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
HOST = os.path.join(HERE, "flog_enc_host")
RING_HOST = os.path.join(HERE, "flog_ring_host")

HOST_STATUS = "070101ff03050103bd15"
DEV_HB = "0401010503b13a"
DEV_STATUS_A = "090102050a030203ff01020201010395a3"
DEV_STATUS_B = "090102050a030303ff01020201010311aa"


def encode(cmds):
    out = subprocess.run([HOST], input=("\n".join(cmds) + "\n").encode(), capture_output=True, check=True)
    return out.stdout


def flight(seconds, t0=1000, drift_ms=7, change_at=None, pins_at=None, error_at=None):
    """(commands, expected frames as (t, kind, hex), expected other events).

    Host STATUS at x.125 s; device HEARTBEAT + STATUS 6 ms apart starting at
    x.140 and drifting earlier by drift_ms each second, so it crosses the host
    frame partway through. The device STATUS changes at `change_at` s."""
    cmds, frames, other = [], [], []
    evs = []
    for k in range(seconds):
        base = t0 + 1000 * k
        evs.append((base + 125, "rx", HOST_STATUS))
        dev = base + 140 - drift_ms * k
        evs.append((dev, "tx", DEV_HB))
        evs.append((dev + 6, "tx", DEV_STATUS_B if change_at is not None and k >= change_at else DEV_STATUS_A))
    evs.sort()
    if pins_at is not None:
        evs.append((t0 + 1000 * pins_at + 500, "pins", 1))
    if error_at is not None:
        evs.append((t0 + 1000 * error_at + 700, "event", fl.EVENT_NAMES and 1))
    evs.sort(key=lambda e: e[0])
    last = t0
    for t, kind, val in evs:
        while t - last > 100:  # main-loop passes in between
            last += 100
            cmds.append(f"tick {last}")
        if kind in ("rx", "tx"):
            cmds.append(f"{kind} {t} {val}")
            frames.append((t, kind, val))
        elif kind == "pins":
            cmds.append(f"pins {t} {val}")
            other.append((t, "pins", val))
        else:
            cmds.append(f"event {t} {val}")
            other.append((t, "event", val))
        last = t
    return cmds, frames, other


def frames_of(session):
    return [(e.t_ms, e.kind, e.data.hex()) for e in session.frames]


def others_of(session):
    return [(e.t_ms, e.kind, e.value) for e in session.events if e.kind not in ("rx", "tx")]


def dump_lines(data, bad=()):
    sent = bytearray(data)
    for off in bad:
        sent[off:off + 16] = bytes(16)
    lines = [f"#FLOG begin size={len(sent)} cap={fl.CAPACITY} ver=1"]
    for off in range(0, len(sent), 64):
        lines += [f"#FLOG bad {b:08x}" for b in bad if off <= b < off + 64]
        lines.append(f"#FLOG d {off:08x} {sent[off:off + 64].hex()}")
    lines.append(f"#FLOG end size={len(sent)} crc={binascii.crc32(bytes(sent)) & 0xFFFFFFFF:08x}")
    return lines


class RoundTrip(unittest.TestCase):
    def test_heartbeats_fold_and_keep_exact_times(self):
        cmds, frames, _ = flight(600)  # ten minutes, phases cross twice
        data = encode(["boot 1 0 1000"] + cmds)
        [s] = fl.decode(data)
        self.assertIsNone(s.truncated)
        self.assertEqual(frames_of(s), frames)
        self.assertEqual((s.seq, s.boot_ms, s.pins), (1, 1000, 0))
        literal = sum(1 for e in s.frames if not e.copied)
        self.assertLess(literal, 20)
        # A few bytes per heartbeat cycle, not ~45 bytes of frames.
        self.assertLess(len(data) / 600, 10.0)

    def test_changes_pins_and_events_are_in_order(self):
        cmds, frames, other = flight(40, change_at=20, pins_at=10, error_at=30)
        [s] = fl.decode(encode(["boot 1 2 1000"] + cmds))
        self.assertEqual(frames_of(s), frames)
        self.assertEqual(others_of(s), other)
        self.assertEqual(s.pins, 2)
        # The changed STATUS is stored in full once, then folds again.
        changed = [e for e in s.frames if e.data.hex() == DEV_STATUS_B]
        self.assertFalse(changed[0].copied)
        self.assertTrue(all(e.copied for e in changed[2:]))

    def test_long_frames_and_odd_cycles(self):
        big = "ab" * 250
        cmds = ["boot 7 0 50"]
        want = []
        t = 100
        for k in range(200):
            for kind, hx in (("rx", big), ("tx", "01"), ("tx", "02"), ("rx", "0303"), ("tx", "01")):
                t += 13
                cmds.append(f"{kind} {t} {hx}")
                want.append((t, kind, hx))
        [s] = fl.decode(encode(cmds))
        self.assertEqual(frames_of(s), want)
        self.assertEqual(s.seq, 7)

    def test_sessions_split_at_each_boot(self):
        c1, f1, _ = flight(30)
        c2, f2, _ = flight(20, t0=900)
        sessions = fl.decode(encode(["boot 1 0 1000"] + c1 + ["boot 2 1 900"] + c2))
        self.assertEqual([s.seq for s in sessions], [1, 2])
        self.assertEqual(frames_of(sessions[0]), f1)
        self.assertEqual(frames_of(sessions[1]), f2)
        self.assertEqual(sessions[1].offset % 16, 0)


class Damage(unittest.TestCase):
    def two_sessions(self):
        c1, f1, _ = flight(120)
        c2, f2, _ = flight(20, t0=900)
        data = encode(["boot 1 0 1000"] + c1 + ["boot 2 0 900"] + c2)
        second = fl.decode(data)[1].offset
        return data, second, f1, f2

    def test_power_cut_keeps_what_was_written(self):
        data, second, f1, f2 = self.two_sessions()
        cut = (second // 2) // 16 * 16  # flash beyond here never got written
        data = data[:cut] + b"\xff" * (second - cut) + data[second:]
        s1, s2 = fl.decode(data)
        got = frames_of(s1)
        self.assertGreater(len(got), 10)
        self.assertEqual(got, f1[:len(got)])
        self.assertEqual(frames_of(s2), f2)

    def test_ecc_failed_quad_word_ends_its_session_only(self):
        data, second, f1, f2 = self.two_sessions()
        bad = {(second // 3) // 16 * 16}
        raw, got_bad = fl.parse_dump(dump_lines(data, bad))
        self.assertEqual(got_bad, bad)
        s1, s2 = fl.decode(raw, got_bad)
        self.assertIn("ECC", s1.truncated or "")
        self.assertEqual(frames_of(s1), f1[:len(s1.frames)])
        self.assertEqual(frames_of(s2), f2)


class Dump(unittest.TestCase):
    def test_round_trip(self):
        cmds, frames, _ = flight(30)
        data = encode(["boot 1 0 1000"] + cmds)
        noisy = ["apex> flog dump", "[apex_dev] state -> READY"] + dump_lines(data) + ["apex> "]
        raw, bad = fl.parse_dump(noisy)
        self.assertEqual((raw, bad), (data, set()))

    def test_rejects_corruption_and_gaps(self):
        data = encode(["boot 1 0 1000"] + flight(30)[0])
        lines = dump_lines(data)
        flipped = list(lines)
        flipped[1] = flipped[1][:-2] + ("00" if flipped[1][-2:] != "00" else "11")
        with self.assertRaisesRegex(fl.DumpError, "CRC"):
            fl.parse_dump(flipped)
        with self.assertRaisesRegex(fl.DumpError, "offset"):
            fl.parse_dump(lines[:2] + lines[3:])
        with self.assertRaisesRegex(fl.DumpError, "end"):
            fl.parse_dump(lines[:-1])


GAP = b"\xff" * 16


def ring(cmds, sectors=4, sector_size=512, erase_polls=3):
    """Run flog_ring_host; returns the last dump as (stream, bad, stats, other output lines)."""
    out = subprocess.run([RING_HOST, str(sectors), str(sector_size), str(erase_polls)],
                         input=("\n".join(cmds) + "\n").encode(), capture_output=True, check=True)
    stream, bad, stats, other = b"", set(), {}, []
    for ln in out.stdout.decode().splitlines():
        if ln.startswith("stream "):
            stream, bad = bytes.fromhex(ln[7:]), set()
        elif ln.startswith("bad "):
            bad.add(int(ln[4:], 16))
        elif ln.startswith("stats "):
            stats = {k: int(v) for k, v in (p.split("=") for p in ln.split()[1:])}
        else:
            other.append(ln)
    return stream, bad, stats, other


def feed(data, tick_every=1):
    """flog_ring_host commands queueing `data` (whole quad-words) as the
    firmware does, with main-loop passes in between."""
    cmds = []
    for i in range(0, len(data), 16):
        cmds.append("qw " + data[i:i + 16].hex())
        if (i // 16) % tick_every == 0:
            cmds.append("tick")
    return cmds


def flights(n, seconds=25):
    """n power-ups' worth of encoded sessions, seq 1..n, and their frames."""
    out = []
    for k in range(1, n + 1):
        cmds, frames, _ = flight(seconds + 3 * k, t0=500 + 10 * k)
        out.append((encode([f"boot {k} 0 {500 + 10 * k}"] + cmds), frames))
    return out


def unfolded(seq, n=40):
    """A session of n distinct 40-byte frames (nothing folds: ~45 bytes each)."""
    frames = [(1000 + 50 * i, "rx", bytes((i + j) % 251 + 1 for j in range(40)).hex()) for i in range(n)]
    return encode([f"boot {seq} 0 900"] + [f"{k} {t} {hx}" for t, k, hx in frames]), frames


def flown(sessions, **kw):
    """Each session written after its own power-up (one erased quad-word
    between them, as the ring leaves), its number as the header tag; returns
    what a flash that never fills would read back, and the commands."""
    cmds = []
    for k, (data, _) in enumerate(sessions, 1):
        cmds += ["boot", f"tag {k}"] + feed(data, **kw) + ["sync"]
    return GAP.join(d for d, _ in sessions), cmds


class Ring(unittest.TestCase):
    """The firmware's flash ring (flog_ring.c) on a simulated flash."""

    def test_unwrapped_ring_reads_back_like_a_flat_log(self):
        sessions = flights(3)
        full, cmds = flown(sessions)
        stream, bad, stats, _ = ring(cmds + ["dump"], sectors=8, sector_size=4096)
        self.assertEqual(stream, full)
        self.assertEqual((bad, stats["wrapped"], stats["overwritten"]), (set(), 0, 0))
        got = fl.decode(stream)
        self.assertEqual([s.seq for s in got], [1, 2, 3])
        for s, (_, frames) in zip(got, sessions):
            self.assertEqual(frames_of(s), frames)

    def test_full_ring_writes_over_the_oldest(self):
        sessions = flights(30)
        full, cmds = flown(sessions)
        stream, bad, stats, _ = ring(cmds + ["boot", "dump"], sectors=8)
        self.assertEqual(stats["wrapped"], 1)
        # Session numbers survive the wrap in the sector headers.
        self.assertEqual(stats["max_tag"], 30)
        self.assertGreater(len(full), 3 * stats["cap"])  # round the ring a few times
        # What reads back is the newest part of everything written, in order,
        # at least all but the sector kept erased ahead (and the head's room).
        self.assertTrue(full.endswith(stream))
        self.assertGreaterEqual(len(stream), stats["cap"] - (512 - 16))
        self.assertLessEqual(len(stream), stats["cap"])
        got = fl.decode(stream, bad)
        self.assertGreater(len(got), 1)
        self.assertEqual(got[-1].seq, 30)
        for s in got:
            self.assertIsNone(s.truncated)
            self.assertEqual(frames_of(s), sessions[s.seq - 1][1])
        # The start of the oldest session is gone, its tail is reported.
        lost = len(full) - len(stream)
        cut_inside = full[lost:lost + 4] != fl.BOOT_MAGIC
        self.assertEqual(fl.leading_orphan(stream, bad) > 0, cut_inside)

    def test_writes_wait_out_a_slow_erase_in_ram(self):
        sessions = flights(6)
        full, cmds = flown(sessions)
        slow, _, stats, _ = ring(cmds + ["dump"], erase_polls=60)
        fast, _, _, _ = ring(cmds + ["dump"], erase_polls=0)
        self.assertEqual(slow, fast)
        self.assertTrue(full.endswith(slow))
        self.assertEqual(stats["queued"], 0)

    def test_power_cut_mid_erase(self):
        sessions = flights(10)
        full, cmds = flown(sessions[:9])
        # Session 10 is cut short while the sector ahead is still erasing: it
        # crosses into a new sector (more than 512 bytes) and the erase that
        # starts there takes longer than the rest of the session.
        big, big_frames = unfolded(10)
        self.assertGreater(len(big), 2 * 512)
        cmds += ["boot"] + feed(big) + ["cut", "dump"]
        stream, bad, stats, other = ring(cmds, erase_polls=10 ** 6)
        self.assertTrue(any(o.startswith("cut erase") for o in other), other)
        got = fl.decode(stream, bad)
        self.assertEqual(got[-2].seq, 9)
        self.assertEqual(frames_of(got[-2]), sessions[8][1])
        f10 = frames_of(got[-1])
        self.assertGreater(len(f10), 5)
        self.assertEqual(f10, big_frames[:len(f10)])
        # After the cut the ring goes on: the junk sector is erased on its
        # turn and never read back.
        more = flights(11)[10]
        stream2, bad2, _, _ = ring(cmds + ["boot"] + feed(more[0]) + ["sync", "dump"], erase_polls=10 ** 6)
        self.assertEqual(stream2.count(b"\x5a\x5b"), 0)
        got2 = fl.decode(stream2, bad2)
        self.assertEqual(got2[-1].seq, 11)
        self.assertEqual(frames_of(got2[-1]), more[1])

    def test_power_cut_mid_write(self):
        sessions = flights(2)
        cmds = ["boot"] + feed(sessions[0][0]) + ["sync", "cut"] + feed(sessions[1][0]) + ["sync", "dump"]
        stream, bad, _, other = ring(cmds, sectors=8, sector_size=4096)
        self.assertTrue(any(o.startswith("cut program") for o in other), other)
        self.assertEqual(len(bad), 1)
        got = fl.decode(stream, bad)
        self.assertEqual(frames_of(got[0]), sessions[0][1])
        self.assertEqual(frames_of(got[-1]), sessions[1][1])

    def test_old_flat_log_is_left_alone_until_written(self):
        junk = [f"junk {k}" for k in range(4)]
        stream, _, stats, _ = ring(junk + ["boot", "tick", "dump"])
        self.assertEqual((stream, stats["erases"]), (b"", 0))
        data, frames = flights(1)[0]
        stream, _, stats, _ = ring(junk + ["boot"] + feed(data) + ["sync", "dump"])
        self.assertEqual(stream, data)
        self.assertGreaterEqual(stats["erases"], 2)  # the sector written, the one ahead

    def test_erase_all(self):
        data, _ = flights(1)[0]
        stream, _, stats, _ = ring(["boot"] + feed(data) + ["sync", "eraseall", "dump"])
        self.assertEqual((stream, stats["wrapped"]), (b"", 0))


class SessionLog(unittest.TestCase):
    def test_replayable(self):
        cmds, frames, _ = flight(10, pins_at=5)
        [s] = fl.decode(encode(["boot 1 0 1000"] + cmds))
        lines = fl.session_log_lines(s)
        rows = [serial_link.ReplayLink._parse(ln) for ln in lines]
        self.assertTrue(all(rows))
        recs = [text for _, kind, text in rows if kind == "rec"]
        self.assertTrue(recs[0].startswith("#MON on role=device"))
        self.assertEqual([r.split()[1] for r in recs[1:]], [hx for _, _, hx in frames])
        # Times survive the text form to the millisecond.
        t_first = rows[[i for i, r in enumerate(rows) if r[2].startswith("#RX")][0]][0]
        self.assertAlmostEqual(t_first - fl.UPTIME_EPOCH, frames[0][0] / 1000.0, places=3)


if __name__ == "__main__":
    unittest.main()
