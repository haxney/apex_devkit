"""apex_log_text: session-log lines to readable text, and --changes."""

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import apex_log_text as lt  # noqa: E402

# Lines from a real flight log (payload 5, 2026-12-22).
LOG = """\
2000-01-01T00:00:00.243 sys flight log session 9: times are uptime since power-up (2000-01-01 = boot)
2000-01-01T00:00:00.243 rec #MON on role=device board=H533 proto=1 maxenc=264
2000-01-01T00:00:00.243 rec #RX 06010101060207050101018ca0
2000-01-01T00:00:00.272 rec #TX 060102050b060c08534c462050454e443956
2000-01-01T00:14:06.305 rec #TX 0901021c0a030203ff0102020104025aac
2000-01-01T00:14:06.950 rec #RX 070101ff03050103bd15
2000-01-01T00:14:07.305 rec #TX 0901021c0a030203ff0102020104025aac
2000-01-01T00:14:07.951 rec #RX 070101ff03050103bd15
2000-01-01T00:14:08.100 sys flight log: event rx_error
""".splitlines()


class Convert(unittest.TestCase):
    def test_decodes_each_frame(self):
        out = list(lt.convert(LOG))
        self.assertEqual(out[0], "00:00:00.243  --        flight log session 9: times are uptime since "
                                 "power-up (2000-01-01 = boot)")
        self.assertEqual(out[1], "00:00:00.243  host>dev  CFG  CONFIG_REPLY ack=OK id=05 cv=1 host_cv=1..1")
        self.assertEqual(out[2], '00:00:00.272  dev>host  ACT  DISPLAY_TEXT target=p0 "SLF PEND"')
        self.assertIn("host>dev  CFG  HOST_STATE flight=STANDBY", out[4])
        self.assertEqual(out[-1], "00:14:08.100  --        flight log: event rx_error")

    def test_skips_emulator_records(self):
        self.assertFalse(any("#MON" in line or "MON" in line.split()[1] for line in lt.convert(LOG)))

    def test_changes_hides_repeats(self):
        full, changed = list(lt.convert(LOG)), list(lt.convert(LOG, changes=True))
        self.assertEqual(len(full), 8)
        self.assertEqual(len(changed), 6)  # the second STATUS and HOST_STATE go
        self.assertEqual(sum("HOST_STATE" in line for line in changed), 1)

    def test_keeps_real_dates(self):
        [line] = lt.convert(["2026-12-22T11:45:25.100 sys note"])
        self.assertTrue(line.startswith("2026-12-22T11:45:25.100  --"))

    def test_damaged_frame_is_shown_not_fatal(self):
        [line] = lt.convert(["2000-01-01T00:00:01.000 rec #RX 0102"])
        self.assertTrue(line.startswith("00:00:01.000  host>dev"))
        self.assertIn("??", line)


if __name__ == "__main__":
    unittest.main()
