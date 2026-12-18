"""Unit tests for the reference-device model: records, direction swap, profile files."""

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import apex_device_model as dm  # noqa: E402  (also puts host_emulator/tools on sys.path)
import apex_codec as codec  # noqa: E402

DEFAULT_LISTING = [
    "#CFG active n=3 act=3 exec=1000 enable=0 disable=0",
    "#PRE active 0 label=SLF src=timer ms=500 start=auto",
    "#PRE active 1 label=THR src=gpio pin=3 level=hi ms=100 start=host cond=throttle param=5 auto=1",
    "#PRE active 2 label=FLY src=gpio pin=4 level=hi ms=100 start=host cond=flying param=0 auto=1",
]


def feed(model, lines):
    return [model.on_line("rec", ln, 1000.0 + i) for i, ln in enumerate(lines)]


class Records(unittest.TestCase):
    def test_ds(self):
        m = dm.DeviceModel()
        out = feed(m, ["#DS link=2 id=7 state=3 rem=2 fault=0020 trig=0 pre=221 pin3=1 pin4=0 flight=3 warn=01 dirty=1"])
        self.assertEqual(out, [None])
        s = m.ds
        self.assertTrue(s.seen)
        self.assertEqual((s.link, s.id, s.state, s.rem, s.fault, s.trig), (2, 7, 3, 2, 0x20, 0))
        self.assertEqual(s.pre, [2, 2, 1])
        self.assertEqual((s.pin3, s.pin4, s.flight, s.warn, s.dirty), (1, 0, 3, 1, True))

    def test_ds_mass(self):
        m = dm.DeviceModel()
        feed(m, ["#DS link=0 id=1 state=1 rem=3 fault=0000 trig=255 pre=000 pin3=0 pin4=0 "
                 "flight=- warn=00 dirty=0 mute=0"])
        self.assertIsNone(m.ds.mass)  # older firmware: no mass= field
        feed(m, ["#DS link=0 id=1 state=1 rem=3 fault=0000 trig=255 pre=000 pin3=0 pin4=0 "
                 "flight=- warn=00 dirty=0 mute=0 mass=500"])
        self.assertEqual(m.ds.mass, 500)

    def test_ds_no_preconditions_no_host_state(self):
        m = dm.DeviceModel()
        feed(m, ["#DS link=0 id=1 state=1 rem=255 fault=0000 trig=255 pre=- pin3=0 pin4=0 flight=- warn=00 dirty=0"])
        self.assertEqual(m.ds.pre, [])
        self.assertIsNone(m.ds.flight)
        self.assertFalse(m.ds.dirty)

    def test_malformed_ds_keeps_previous(self):
        m = dm.DeviceModel()
        feed(m, ["#DS link=2 id=7 state=3 rem=2 fault=0000 trig=0 pre=2 pin3=0 pin4=0 flight=1 warn=00 dirty=0",
                 "#DS link=x"])
        self.assertEqual(m.ds.link, 2)

    def test_an_and_mon(self):
        m = dm.DeviceModel()
        out = feed(m, ["#AN mv=1234", "#MON on role=device board=H533 proto=1 maxenc=264"])
        self.assertEqual(m.mv, 1234)
        self.assertIsNone(out[0])
        self.assertEqual(m.role, "device")
        self.assertTrue(m.host.mon_on)
        self.assertEqual(m.host.board, "H533")

    def test_repl_error_is_kept(self):
        m = dm.DeviceModel()
        e = m.on_line("repl", "?? no staged precondition 9", 1.0)
        self.assertEqual(e.kind, "repl")
        self.assertEqual((m.last_error, m.error_count), ("no staged precondition 9", 1))
        m.on_line("repl", "ok", 2.0)
        self.assertEqual(m.error_count, 1)

    def test_profile_listing(self):
        m = dm.DeviceModel()
        feed(m, DEFAULT_LISTING)
        p = m.active
        self.assertEqual(p.n, 3)
        self.assertEqual(p.settings, {"act": "3", "exec": "1000", "enable": "0", "disable": "0"})
        self.assertEqual(p.pre[1]["cond"], "throttle")
        self.assertEqual(dm.pre_spec(p.pre[0]), "label=SLF src=timer ms=500 start=auto")

    def test_relisting_replaces_rows(self):
        m = dm.DeviceModel()
        feed(m, DEFAULT_LISTING)
        feed(m, ["#CFG active n=1 act=inf exec=1000 enable=250 disable=0",
                 "#PRE active 0 label=A src=manual start=host cond=none param=0 auto=0"])
        self.assertEqual(m.active.n, 1)
        self.assertEqual(list(m.active.pre), [0])
        self.assertEqual(m.active.settings["act"], "inf")

    def test_staged_view_follows_dirty(self):
        m = dm.DeviceModel()
        feed(m, DEFAULT_LISTING + ["#CFG staged n=0 act=3 exec=1000 enable=0 disable=0"])
        self.assertIs(m.staged, m.active)     # not dirty: `apply` would change nothing
        feed(m, ["#DS link=2 id=2 state=1 rem=3 fault=0000 trig=255 pre=000 pin3=0 pin4=0 flight=1 warn=00 dirty=1"])
        self.assertEqual(m.staged.n, 0)

    def test_describe(self):
        m = dm.DeviceModel()
        feed(m, DEFAULT_LISTING)
        self.assertIn("auto-start", dm.describe_pre(m.active.pre[0]))
        self.assertIn("gpio Pin3 hi 100ms", dm.describe_pre(m.active.pre[1]))
        self.assertIn("host: throttle(5) auto", dm.describe_pre(m.active.pre[1]))


class DirectionSwap(unittest.TestCase):
    def test_device_tx_is_feed_rx(self):
        """A STATUS the device transmits shows as device -> host and updates its DeviceState."""
        m = dm.DeviceModel()
        feed(m, ["#DS link=2 id=2 state=3 rem=3 fault=0000 trig=255 pre=2 pin3=0 pin4=0 flight=1 warn=00 dirty=0"])
        # STATUS: msg 3, state READY, remaining 3, last_trigger none, fault 0x0000, 1 precondition Valid
        status = codec.build_frame(1, 2, 2, bytes([3, 3, 3, 0xFF, 0, 0, 2])).hex()
        e = m.on_line("rec", "#TX " + status, 2000.0)
        self.assertEqual(e.kind, "rx")
        self.assertEqual((m.rx_total, m.tx_total), (1, 0))
        self.assertIsNotNone(m.me())
        self.assertEqual(m.me().act_state, 3)

    def test_device_rx_is_feed_tx(self):
        m = dm.DeviceModel()
        cmd = codec.build_frame(1, 2, 2, bytes([2, 2])).hex()   # COMMAND SET_ENABLED
        e = m.on_line("rec", "#RX " + cmd, 2000.0)
        self.assertEqual(e.kind, "tx")
        self.assertEqual((m.rx_total, m.tx_total), (0, 1))


class ProfileFiles(unittest.TestCase):
    def test_round_trip(self):
        m = dm.DeviceModel()
        feed(m, DEFAULT_LISTING)
        text = dm.format_profile_file(m.active)
        cmds = dm.parse_profile_file(text)
        self.assertEqual(cmds[0], "pre clear")
        self.assertIn("set act 3", cmds)
        self.assertEqual(cmds[-1], "pre add label=FLY src=gpio pin=4 level=hi ms=100 start=host cond=flying param=0 auto=1")
        self.assertEqual(len([c for c in cmds if c.startswith("pre add")]), 3)

    def test_rejects_other_commands(self):
        with self.assertRaises(ValueError):
            dm.parse_profile_file("pre clear\nreboot\n")
        with self.assertRaises(ValueError):
            dm.parse_profile_file("# only a comment\n")

    def test_accepts_presets_and_comments(self):
        self.assertEqual(dm.parse_profile_file("# x\n\npreset nogpio\nset exec 250\n"), ["preset nogpio", "set exec 250"])


class Sessions(unittest.TestCase):
    """Device POV records: `#TX` = device -> host, `#RX` = host -> device."""

    @staticmethod
    def rec(tag, tt, dev, payload):
        return f"#{tag} " + codec.build_frame(1, tt, dev, bytes(payload)).hex()

    def test_ds_mute_flag(self):
        m = dm.DeviceModel()
        feed(m, ["#DS link=2 id=7 state=3 rem=2 fault=0000 trig=0 pre=2 pin3=0 pin4=0 flight=1 warn=00 dirty=0 mute=1"])
        self.assertTrue(m.ds.mute)
        feed(m, ["#DS link=2 id=7 state=3 rem=2 fault=0000 trig=0 pre=2 pin3=0 pin4=0 flight=1 warn=00 dirty=0"])
        self.assertFalse(m.ds.mute)   # older firmware: no field

    def test_duplicate_config_reply_keeps_the_session(self):
        # The device retried DEVICE_INFO before the first CONFIG_REPLY landed; the
        # host answers the retry with the same ACK_OK (Core §3.3.1 dedup).
        m = dm.DeviceModel()
        info = [1, 2, 0x02, 1, 1, 250, 0]
        cap = [1] + [0x5E] * 16 + [1, 1, 1] + [0, 0, 0] + [0, 0, 0, 0]
        feed(m, [
            self.rec("TX", 1, 1, info),
            self.rec("RX", 1, 1, [2, 0, 9, 1, 1, 1]),       # ACK_OK id 9
            self.rec("TX", 1, 1, info),                     # the crossed retry
            self.rec("TX", 1, 9, [6, 9]),                   # CONFIG_ACK
            self.rec("TX", 2, 9, cap),
            self.rec("RX", 1, 1, [2, 0, 9, 1, 1, 1]),       # duplicate reply
        ])
        d = m.devs[9]
        self.assertEqual(d.status, "CONNECTED")
        self.assertIsNotNone(d.cap, "CAPABILITY survives the duplicate reply")
        self.assertEqual(d.obs.info.n, 2)
        self.assertEqual(len(d.obs.config_ack), 1)
        self.assertIsNone(m.pending_info)

    def test_rediscovery_under_the_same_id_is_a_new_session(self):
        m = dm.DeviceModel()
        info = [1, 2, 0x02, 1, 1, 250, 0]
        cap = [1] + [0x5E] * 16 + [1, 1, 1] + [0, 0, 0] + [0, 0, 0, 0]
        lines = [self.rec("TX", 1, 1, info), self.rec("RX", 1, 1, [2, 0, 9, 1, 1, 1]),
                 self.rec("TX", 1, 9, [6, 9]), self.rec("TX", 2, 9, cap)]
        for i, ln in enumerate(lines):
            m.on_line("rec", ln, 1000.0 + i * 0.01)
        self.assertIsNotNone(m.devs[9].cap)
        for i, ln in enumerate(lines[:2]):                   # 10 s later: a fresh discovery, same id
            m.on_line("rec", ln, 1010.0 + i * 0.01)
        self.assertIsNone(m.devs[9].cap, "a recycled id starts a fresh session")


if __name__ == "__main__":
    unittest.main()
