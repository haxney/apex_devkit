"""Unit tests for the payload decoder's record handling (no serial, no curses).

    bazel test //host_emulator/tools:test_apex_payload_tui
    python3 -m unittest host_emulator/tools/test_apex_payload_tui.py
"""

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import apex_codec as c  # noqa: E402
from apex_payload_tui import Decoder, format_entry  # noqa: E402

# Captured from the H533 payload emulator in monitor mode.
TX_BEACON = "#TX 07ff01ff050c0102010342fb"


def rec(direction, pv, tt, dev, payload):
    return f"#{direction} " + c.build_frame(pv, tt, dev, payload).hex()


def capability(n_pre):
    # msg=1, uuid(16), n_pre, n_trig=1, trig[0]=HOST_COMMAND
    return bytes([1]) + bytes(16) + bytes([n_pre, 1, 0])


class DecoderTests(unittest.TestCase):
    def setUp(self):
        self.d = Decoder()

    def feed(self, text, kind="rec", mono=100.0):
        return self.d.on_line(kind, text, 0.0, mono)

    def test_beacon_is_tx_and_quiet(self):
        e = self.feed(TX_BEACON)
        self.assertEqual(e.kind, "tx")
        self.assertTrue(e.quiet)
        self.assertIn("VERSION_BEACON", e.text)
        self.assertEqual(self.d.counts["tx"], 1)
        self.assertIsNone(self.d.last_rx)

    def test_host_state_rx_updates_flight(self):
        e = self.feed(rec("RX", c.PV_V1, 1, c.DEV_BROADCAST, bytes([5, 3, 0])), mono=5.0)
        self.assertEqual(e.kind, "rx")
        self.assertIn("HOST_STATE flight=PROPS_ON_FLYING", e.text)
        self.assertTrue(e.quiet)
        self.assertEqual(self.d.st.flight, 3)
        self.assertEqual(self.d.rx_age(now=6.5), 1.5)

    def test_capability_sets_precondition_count_for_status(self):
        self.feed(rec("TX", c.PV_V1, 2, 2, capability(3)))
        # STATUS with 3 preconditions plus 1 payload-specific byte: needs n from CAPABILITY.
        e = self.feed(rec("TX", c.PV_V1, 2, 2, bytes([3, 3, 3, 0xFF, 0, 0, 2, 2, 2, 0x55])))
        self.assertIn("state=READY", e.text)
        self.assertIn("p2=Valid", e.text)
        self.assertIn("+1B specific", e.text)
        self.assertNotIn("inferred", e.text)

    def test_bad_crc_is_counted_and_flagged(self):
        good = c.build_frame(c.PV_V1, 1, c.DEV_BROADCAST, bytes([5, 1, 0]))
        bad = bytearray(good)
        bad[-1] ^= 0x01
        e = self.feed("#RX " + bad.hex())
        self.assertTrue(e.error)
        self.assertIn("bad crc", e.text)
        self.assertEqual(self.d.counts["rx_err"], 1)

    def test_ds_and_pre_records_update_state(self):
        self.assertIsNone(self.feed("#PRE active 1 label=THR src=gpio pin=3 level=hi ms=100 start=host"))
        self.assertIsNone(self.feed(
            "#DS link=2 id=8 state=3 rem=3 fault=0000 trig=255 pre=222 pin3=1 pin4=1 flight=3 warn=00 dirty=0 mute=0"))
        st = self.d.st
        self.assertEqual((st.link, st.dev_id, st.act_state, st.remaining), (2, 8, 3, 3))
        self.assertEqual(st.precond, [2, 2, 2])
        self.assertEqual(st.labels, {1: "THR"})
        self.assertEqual(st.flight, 3)
        self.assertEqual(self.d.ctx.n_precond[8], 3)

    def test_ds_dash_flight_keeps_unknown(self):
        self.feed("#DS link=0 id=1 state=1 rem=3 fault=0000 trig=255 pre=000 pin3=0 pin4=0 flight=- warn=00")
        self.assertIsNone(self.d.st.flight)
        self.assertEqual(self.d.st.link, 0)

    def test_link_event_updates_link(self):
        e = self.feed("[apex_dev] link -> CONNECTED id=2", kind="event")
        self.assertEqual(e.kind, "event")
        self.assertEqual((self.d.st.link, self.d.st.dev_id), (2, 2))

    def test_mon_record(self):
        e = self.feed("#MON on role=device board=H533 proto=1 maxenc=264")
        self.assertEqual(e.kind, "sys")
        self.assertTrue(self.d.st.mon_on)
        self.assertEqual(self.d.st.board, "H533")

    def test_format_entry_hex_row(self):
        e = self.feed(TX_BEACON)
        rows = format_entry(e, hex_rows=True)
        self.assertEqual(len(rows), 2)
        self.assertIn("TX pay->host", rows[0])
        self.assertIn("07ff01ff050c0102010342fb", rows[1])


if __name__ == "__main__":
    unittest.main()
