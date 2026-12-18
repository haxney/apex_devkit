"""Unit tests for apex_codec and the serial_link normaliser.

    bazel test //host_emulator/tools:test_apex_codec
    python3 -m unittest host_emulator/tools/test_apex_codec.py
"""

import binascii
import os
import struct
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import apex_codec as c  # noqa: E402
from serial_link import normalise, classify  # noqa: E402
from apex_model import FeedEntry, collapse_status, is_keepalive  # noqa: E402


def hs(flight, warn=0):
    return c.build_frame(c.PV_V1, 1, c.DEV_BROADCAST, bytes([5, flight, warn]))


class CrcCobsTests(unittest.TestCase):
    def test_crc_check_value(self):
        # CRC-16/CCITT-FALSE check value
        self.assertEqual(c.crc16_ccitt_false(b"123456789"), 0x29B1)

    def test_crc_against_stdlib(self):
        # Independent oracle: binascii.crc_hqx with init 0xFFFF IS CRC-16/CCITT-FALSE
        # (same poly 0x1021, no reflection, no xorout). A stdlib C implementation, so
        # this is not circular with our own bitwise crc16_ccitt_false.
        for data in (b"", b"\x00", b"123456789", b"APEX", bytes(range(256)), bytes([0xFF]) * 300):
            self.assertEqual(c.crc16_ccitt_false(data), binascii.crc_hqx(data, 0xFFFF), data[:8])

    def test_cobs_roundtrip(self):
        for data in (b"", b"\x00", b"\x01\x02\x00\x03", b"\x00\x00", bytes((i % 255) + 1 for i in range(300)),
                     bytes(range(0, 256)) * 2):
            enc = c.cobs_encode(data)
            self.assertNotIn(0, enc)
            self.assertEqual(c.cobs_decode(enc), data)

    def test_cobs_golden_vectors(self):
        # Standard COBS test vectors (external ground truth), delimiter excluded as
        # our encoder omits the trailing 0x00. Anchors the encoder against a systematic
        # bug that a pure encode->decode roundtrip would not catch.
        golden = [
            (b"", b"\x01"),
            (b"\x00", b"\x01\x01"),
            (b"\x00\x00", b"\x01\x01\x01"),
            (b"\x11\x22\x00\x33", b"\x03\x11\x22\x02\x33"),
            (b"\x11\x22\x33\x44", b"\x05\x11\x22\x33\x44"),
            # 254/255-byte run boundaries (the reported divergence point): a full
            # 254-byte non-zero run is one 0xFF block with NO trailing 0x01 block.
            (b"\x01" * 254, b"\xff" + b"\x01" * 254),
            (b"\x01" * 255, b"\xff" + b"\x01" * 254 + b"\x02" + b"\x01"),
        ]
        for dec, enc in golden:
            self.assertEqual(c.cobs_encode(dec), enc, dec[:8])
            self.assertEqual(c.cobs_decode(enc), dec, enc[:8])

    def test_build_frame_structure(self):
        # Rebuild a frame from independently-anchored primitives (stdlib CRC + the
        # golden-anchored COBS above) and assert build_frame / parse_encoded match it,
        # so neither is only checked against itself.
        payload = b"\x03\x05\x00"            # includes a 0x00 to exercise COBS
        body = bytes([1, 2, 2, len(payload)]) + payload
        crc = binascii.crc_hqx(body, 0xFFFF)
        expect = c.cobs_encode(body + struct.pack("<H", crc))
        self.assertEqual(c.build_frame(1, 2, 2, payload), expect)
        f = c.parse_encoded(expect)
        self.assertTrue(f.ok and f.crc_ok)
        self.assertEqual((f.pv, f.tt, f.dev, f.payload), (1, 2, 2, payload))

    def test_header_prefix_transparency(self):
        # §3.1.6: leading code >= 4 and encoded[1:4] == PV TT ID for heartbeat
        enc = c.build_frame(1, 2, 2, b"")
        self.assertGreaterEqual(enc[0], 4)
        self.assertEqual(enc[1:4], bytes([1, 2, 2]))


class KeepaliveFilterTests(unittest.TestCase):
    """The dashboards' `b` filter: heartbeats, HOST_STATE and beacons, either direction."""

    def entry(self, kind, pv, tt, dev, payload):
        return FeedEntry(0.0, kind, "", dev, "", c.build_frame(pv, tt, dev, payload).hex())

    def test_hidden_both_directions(self):
        for kind in ("rx", "tx"):
            self.assertTrue(is_keepalive(self.entry(kind, 1, 1, 5, b"")))              # heartbeat
            self.assertTrue(is_keepalive(self.entry(kind, 1, 1, 0xFF, bytes([5, 3, 0]))))  # HOST_STATE
            self.assertTrue(is_keepalive(self.entry(kind, 0xFF, 1, 0xFF, bytes([12, 1, 0, 1, 0]))))

    def test_real_traffic_kept(self):
        self.assertFalse(is_keepalive(self.entry("tx", 1, 1, 1, bytes([1, 2, 2, 1, 1, 0xFA, 0]))))  # DEVICE_INFO
        self.assertFalse(is_keepalive(self.entry("rx", 1, 2, 5, bytes([5, 0x20, 2]))))  # ACT command
        self.assertFalse(is_keepalive(FeedEntry(0.0, "event", "[host] device 5 -> CONNECTED")))
        bad = FeedEntry(0.0, "rx", "", hexstr="0401010b03be18")  # heartbeat with a bad CRC
        self.assertFalse(is_keepalive(bad))


class StatusCollapseTests(unittest.TestCase):
    """Quiet mode folds back-to-back identical STATUS lines into the newest one."""

    def status(self, wall, text="STATUS state=READY", kind="rx", dev=5, state=3):
        # STATUS: msg 3, state, remaining 3, last_trigger none, fault 0, no preconditions
        payload = bytes([3, state, 3, 0xFF, 0, 0])
        return FeedEntry(wall, kind, text, dev, "ACT", c.build_frame(1, 2, dev, payload).hex())

    def test_identical_run_becomes_newest_with_count(self):
        out = collapse_status([self.status(1.0), self.status(2.0), self.status(3.0)])
        self.assertEqual(len(out), 1)
        self.assertEqual((out[0][0].wall, out[0][1]), (3.0, 3))

    def test_change_starts_a_new_line(self):
        out = collapse_status([self.status(1.0), self.status(2.0),
                               self.status(3.0, "STATUS state=ARMED", state=4), self.status(4.0)])
        self.assertEqual([(e.wall, n) for e, n in out], [(2.0, 2), (3.0, 1), (4.0, 1)])

    def test_other_traffic_breaks_the_run(self):
        ack = FeedEntry(1.5, "rx", "ACK", 5, "ACT", c.build_frame(1, 2, 5, bytes([4, 1, 0, 3])).hex())
        out = collapse_status([self.status(1.0), ack, self.status(2.0)])
        self.assertEqual([n for _, n in out], [1, 1, 1])

    def test_direction_and_device_kept_apart(self):
        out = collapse_status([self.status(1.0), self.status(2.0, kind="tx"), self.status(3.0, dev=6)])
        self.assertEqual(len(out), 3)

    def test_identical_non_status_not_folded(self):
        ev = FeedEntry(1.0, "event", "[host] device 5 -> CONNECTED")
        self.assertEqual(len(collapse_status([ev, ev])), 2)


class FrameTests(unittest.TestCase):
    def test_host_state_roundtrip(self):
        enc = hs(3)
        f = c.parse_hex_frame(enc.hex())
        self.assertTrue(f.ok)
        self.assertEqual((f.pv, f.tt, f.dev, f.plen), (1, 1, 0xFF, 3))
        tag, text = c.summarize(f)
        self.assertEqual(tag, "CFG")
        self.assertEqual(text, "HOST_STATE flight=PROPS_ON_FLYING warn=0")

    def test_host_state_warning(self):
        f = c.parse_encoded(hs(1, 1))
        self.assertEqual(c.summarize(f)[1], "HOST_STATE flight=STANDBY warn=RC_LINK_LOSS")

    def test_heartbeat(self):
        f = c.parse_encoded(c.build_frame(1, 2, 2, b""))
        self.assertTrue(f.ok)
        self.assertEqual(c.summarize(f), ("ACT", "heartbeat"))

    def test_beacon(self):
        payload = bytes([12]) + struct.pack("<HH", 1, 1)
        f = c.parse_encoded(c.build_frame(0xFF, 1, 0xFF, payload))
        self.assertEqual(c.summarize(f), ("CFG", "VERSION_BEACON min=1 max=1"))

    def test_device_info_and_reply(self):
        di = bytes([1, 2, 0b1010, 1, 1]) + struct.pack("<H", 350)
        f = c.parse_encoded(c.build_frame(1, 1, 1, di))
        self.assertEqual(c.summarize(f)[1],
                         "DEVICE_INFO class=ACTIVATION ifaces=GPIO|CVBS cv=1..1 mass=350g")
        cr = bytes([2, 0, 2, 1, 1, 1])
        f = c.parse_encoded(c.build_frame(1, 1, 1, cr))
        self.assertEqual(c.summarize(f)[1], "CONFIG_REPLY ack=OK id=02 cv=1 host_cv=1..1")

    def test_crc_error_keeps_prefix(self):
        enc = bytearray(hs(2))
        enc[-1] ^= 0x5A  # corrupt a CRC byte
        if enc[-1] == 0:
            enc[-1] = 1
        f = c.parse_encoded(bytes(enc))
        self.assertIn(f.error, ("crc", "cobs"))
        self.assertEqual((f.pv, f.tt, f.dev), (1, 1, 0xFF))
        tag, text = c.summarize(f)
        self.assertEqual(tag, "CFG")
        self.assertTrue(text.startswith("?? bad"))

    def test_short(self):
        f = c.parse_encoded(b"\x04\x01")
        self.assertEqual(f.error, "short")
        self.assertTrue(c.summarize(f)[1].startswith("?? short"))

    def test_bad_hex(self):
        f = c.parse_hex_frame("zz")
        self.assertEqual(f.error, "hex")


class ActivationTests(unittest.TestCase):
    def cap(self, tails=b""):
        p = bytes([1]) + bytes(range(16)) + bytes([2, 1, 1]) + tails
        return c.parse_encoded(c.build_frame(1, 2, 2, p))

    def test_capability_minimal(self):
        f = self.cap()
        cap = c.parse_capability(f.payload)
        self.assertEqual(cap.n_precond, 2)
        self.assertEqual(cap.trig, [1])
        self.assertEqual((cap.gpio, cap.gpio_trig, cap.hostcond, cap.enable_ms), ([], [], [], 0))
        self.assertIn("npre=2", c.summarize(f)[1])

    def test_capability_full_tails(self):
        tails = bytes([1, 0, 0x83])              # gpio: p0 <- Pin3 active-high
        tails += bytes([0])                       # no gpio trigger bindings
        tails += bytes([1, 1, 7]) + struct.pack("<H", 60) + bytes([1])  # p1 <- PROPS_WITH_THROTTLE(60) auto
        tails += struct.pack("<HH", 1500, 800)
        f = self.cap(tails)
        cap = c.parse_capability(f.payload)
        self.assertEqual(cap.gpio, [(0, 3, True)])
        self.assertEqual(cap.hostcond, [(1, 7, 60, 1)])
        self.assertEqual((cap.enable_ms, cap.disable_ms), (1500, 800))
        s = c.summarize(f)[1]
        self.assertIn("p0<-Pin3/hi", s)
        self.assertIn("p1<-PROPS_WITH_THROTTLE(60) auto", s)
        self.assertIn("en=1500ms dis=800ms", s)

    def test_status_with_and_without_ctx(self):
        p = bytes([3, 3, 3, 0xFF]) + struct.pack("<H", 0) + bytes([2, 1])
        f = c.parse_encoded(c.build_frame(1, 2, 2, p))
        ctx = c.DecodeCtx(n_precond={2: 2})
        self.assertEqual(c.summarize(f, ctx)[1],
                         "STATUS state=READY rem=3 trig=- fault=0 p0=Valid p1=Running")
        s = c.summarize(f, c.DecodeCtx())[1]
        self.assertIn("p1=Running (n inferred)", s)
        # payload_specific bytes are reported, not misread as preconditions
        ctx1 = c.DecodeCtx(n_precond={2: 1})
        self.assertIn("+1B specific", c.summarize(f, ctx1)[1])

    def test_status_fault_bits(self):
        p = bytes([3, 0xFF, 0, 0xFF]) + struct.pack("<H", 0b10001) + bytes([3])
        f = c.parse_encoded(c.build_frame(1, 2, 2, p))
        s = c.summarize(f, c.DecodeCtx(n_precond={2: 1}))[1]
        self.assertIn("state=FAULT rem=0", s)
        self.assertIn("fault=PRECONDITION_FAILED|INTERNAL_ERROR", s)

    def test_command_and_ack(self):
        f = c.parse_encoded(c.build_frame(1, 2, 2, bytes([2, 1, 3])))
        self.assertEqual(c.summarize(f)[1], "COMMAND START_PRECONDITION idx=3")
        f = c.parse_encoded(c.build_frame(1, 2, 2, bytes([2, 2])))
        self.assertEqual(c.summarize(f)[1], "COMMAND SET_ENABLED")
        f = c.parse_encoded(c.build_frame(1, 2, 2, bytes([4, 2, 0, 5])))
        self.assertEqual(c.summarize(f)[1], "ACK cmd=SET_ENABLED -> ACCEPTED state=ENABLED")

    def test_display(self):
        f = c.parse_encoded(c.build_frame(1, 2, 2, bytes([5, 0, 2])))
        self.assertEqual(c.summarize(f)[1], "HOST_DISPLAY_INFO chars=32 banners=2")
        f = c.parse_encoded(c.build_frame(1, 2, 2, bytes([6, 0xF0, 5]) + b"Ready"))
        self.assertEqual(c.summarize(f)[1], 'DISPLAY_TEXT target=banner0 "Ready"')
        f = c.parse_encoded(c.build_frame(1, 2, 2, bytes([6, 1, 0])))
        self.assertEqual(c.summarize(f)[1], "DISPLAY_TEXT target=p1 (clear)")


class RecordTests(unittest.TestCase):
    def test_st(self):
        d = c.parse_st("#ST armed=1 thr=60 flight=3 power=500 auto=1 aout=auto mv=550 gpio3=auto gpio4=1 run=0")
        self.assertEqual(d["thr"], "60")
        self.assertEqual(d["flight"], "3")
        self.assertEqual(d["gpio4"], "1")
        d = c.parse_st("#ST armed=0 thr=0 flight=1 power=0 auto=1 aout=auto mv=300 gpio3=auto gpio4=auto run=0 airframe=1 hb=0 warn=01")
        self.assertEqual((d["airframe"], d["hb"], d["warn"]), ("1", "0", "01"))

    def test_mon(self):
        d = c.parse_mon("#MON on board=G071 proto=1 maxenc=264 mask=ff")
        self.assertEqual(d["on"], "1")
        self.assertEqual(d["board"], "G071")
        self.assertEqual(c.parse_mon("#MON off board=G491 proto=1 maxenc=264 mask=f7")["on"], "0")

    def test_legacy_regex(self):
        m = c.RE_HOST_DEV_STATUS.match("[host] device 2 -> CONNECTED")
        self.assertEqual(m.groups(), ("2", "CONNECTED"))
        m = c.RE_STATUS_DEV.match("dev 2: state=READY remaining=3 preconds=2")
        self.assertEqual(m.groups(), ("2", "READY", "3", "2"))
        m = c.RE_STATUS_HOST.match("host: armed=1 throttle=60% flight=PROPS_ON_FLYING auto=on")
        self.assertEqual(m.group(3), "PROPS_ON_FLYING")


class NormaliseTests(unittest.TestCase):
    def test_record_mid_echo(self):
        self.assertEqual(normalise(b"apex> throt\r\x1b[K#RX 0401ff\r"), "#RX 0401ff")

    def test_repeated_prompts(self):
        self.assertEqual(normalise(b"apex> apex> [host] device 2 -> CONNECTED\r"),
                         "[host] device 2 -> CONNECTED")

    def test_echo_suppressed(self):
        self.assertIsNone(normalise(b"apex> throttle 60\r", inflight="throttle 60"))
        self.assertEqual(normalise(b"throttle=60%\r", inflight="throttle 60"), "throttle=60%")

    def test_empty(self):
        self.assertIsNone(normalise(b"\r"))
        self.assertIsNone(normalise(b"apex> \r"))

    def test_classify(self):
        self.assertEqual(classify("#ST x=1"), "rec")
        self.assertEqual(classify("[run] === walk complete ==="), "event")
        self.assertEqual(classify("armed"), "repl")


if __name__ == "__main__":
    unittest.main()
