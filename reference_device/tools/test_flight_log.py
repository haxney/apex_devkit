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

HOST = os.path.join(os.path.dirname(os.path.abspath(__file__)), "flog_enc_host")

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
