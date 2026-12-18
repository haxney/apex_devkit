"""Unit tests for the payload decoder's record handling (no serial, no curses).

    bazel test //host_emulator/tools:test_apex_payload_tui
    python3 -m unittest host_emulator/tools/test_apex_payload_tui.py
"""

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import apex_codec as c  # noqa: E402
import apex_wire as w  # noqa: E402
from apex_payload_tui import Decoder, PayloadLink, format_entry, mass_command  # noqa: E402

try:
    import serial  # noqa: F401
except ImportError:
    serial = None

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

    def test_mass_from_ds_record(self):
        self.assertIsNone(self.d.st.mass)
        self.feed("#DS link=0 id=1 state=1 rem=3 fault=0000 trig=255 pre=000 pin3=0 pin4=0 mass=500")
        self.assertEqual(self.d.st.mass, 500)

    def test_mass_from_tx_device_info(self):
        # Captured DEVICE_INFO: class=ACTIVATION ifaces=GPIO cv=1..1 mass=250 g.
        self.feed("#TX 0b010101070102020101fa031485")
        self.assertEqual(self.d.st.mass, 250)
        # A DEVICE_INFO the payload *received* (impossible, but) must not count.
        self.feed(rec("RX", 1, 1, 1, bytes([1, 2, 2, 1, 1]) + (999).to_bytes(2, "little")))
        self.assertEqual(self.d.st.mass, 250)

    def test_mass_from_tx_phys_info(self):
        phys = bytes([10]) + (1234).to_bytes(2, "little") + bytes(30)
        self.feed(rec("TX", 1, 1, 7, phys))
        self.assertEqual(self.d.st.mass, 1234)

    def test_mass_command_parsing(self):
        self.assertEqual(mass_command("500")[0], "mass 500")
        self.assertEqual(mass_command(" 500g ")[0], "mass 500")
        self.assertEqual(mass_command("65535 live")[0], "mass 65535 live")
        for bad in ("0", "65536", "-5", "abc", "500 now", "1.5"):
            self.assertIsNone(mass_command(bad)[0], bad)
        cmd, note = mass_command("")
        self.assertIsNone(cmd)
        self.assertIn("unchanged", note)

    def test_format_entry_views(self):
        e = self.feed(TX_BEACON)
        self.assertEqual(len(format_entry(e, 0)), 1)
        rows = format_entry(e, 1)
        self.assertIn("TX pay->host", rows[0])
        # Wire view: the COBS bytes plus the 0x00 delimiter.
        self.assertIn("wire 07 ff 01 ff 05 0c 01 02 01 03 42 fb 00", rows[1])
        fields = "\n".join(format_entry(e, 2))
        self.assertIn("header  PV=ff (beacon)  TT=01 (CONFIG)  ID=ff  LEN=5", fields)
        self.assertIn("ok", fields.splitlines()[-1])


BEACON = bytes.fromhex("07ff01ff050c0102010342fb")
HEARTBEAT = bytes.fromhex("0401010a038f2a")


class WireTests(unittest.TestCase):
    def test_wire_bytes_add_delimiter(self):
        self.assertEqual(w.wire_bytes(BEACON), BEACON + b"\x00")

    def test_clean_stream(self):
        data = w.wire_bytes(BEACON) + w.wire_bytes(HEARTBEAT)
        fr = w.check_stream(data)
        self.assertEqual([f.verdict for f in fr], ["ok", "ok"])
        self.assertTrue(w.verdict(fr, len(data)).startswith("looks like valid APEX"))

    def test_mid_frame_start_and_cut_end_are_not_errors(self):
        data = b"\x42\xfb\x00" + w.wire_bytes(HEARTBEAT) + BEACON[:5]
        fr = w.check_stream(data)
        self.assertEqual([f.verdict for f in fr], ["partial", "ok", "incomplete"])
        self.assertEqual(fr[1].offset, 3)
        self.assertTrue(w.verdict(fr, len(data)).startswith("looks like valid APEX"))

    def test_bad_crc_first_frame_is_reported(self):
        bad = bytearray(HEARTBEAT)
        bad[-1] ^= 0x01
        fr = w.check_stream(w.wire_bytes(bytes(bad)))
        self.assertEqual(fr[0].verdict, "crc")
        self.assertIn("BAD, expected 2a8f", "\n".join(w.field_lines(bytes(bad))))

    def test_gate_rejects_low_code_byte(self):
        self.assertIn("< 04", w.gate_reason(bytes([3, 1, 1, 1, 1])))
        self.assertIn("device-ID", w.gate_reason(bytes([5, 1, 1, 0, 1])))
        self.assertIsNone(w.gate_reason(HEARTBEAT))

    def test_no_delimiters_means_not_apex(self):
        data = bytes(range(1, 256)) * 2
        fr = w.check_stream(data)
        self.assertEqual(fr[0].verdict, "incomplete")
        self.assertIn("not APEX framing", w.verdict(fr, len(data)))

    def test_parse_hex_text_forms(self):
        want = bytes([0x07, 0xFF, 0x01])
        for s in ("07 ff 01", "07ff01", "0x07, 0xFF, 0x01", "[07,ff,01]", "00000000: 07 ff\n00000002: 01"):
            self.assertEqual(w.parse_hex_text(s), want, s)
        with self.assertRaises(ValueError):
            w.parse_hex_text("7 ff")


@unittest.skipIf(serial is None or not hasattr(os, "openpty"), "needs pyserial and a pty")
class PortLockTests(unittest.TestCase):
    def test_second_open_is_refused(self):
        master, slave = os.openpty()
        try:
            port = os.ttyname(slave)
            a = PayloadLink(port, 115200, swap=False, send_mon=False, log_path=None)
            b = PayloadLink(port, 115200, swap=False, send_mon=False, log_path=None)
            self.assertTrue(a._open())
            try:
                self.assertFalse(b._open())
                self.assertIn("in use", b._last_err)
            finally:
                a._ser.close()
        finally:
            os.close(master)
            os.close(slave)


if __name__ == "__main__":
    unittest.main()
