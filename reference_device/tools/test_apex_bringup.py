"""apex_bringup's connector diagnosis: what each wiring fault looks like from
the device's side, and the name the bring-up gives it."""

import os
import sys
import unittest
import zlib

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import apex_bringup as ab  # noqa: E402

VECTORS = [(1, 0), (0, 1), (1, 1), (0, 0)]


def read(fn):
    """The device's (pin3, pin4) for each host vector, given a wiring fn."""
    return [fn(a, b) for a, b in VECTORS]


class Pins(unittest.TestCase):
    def test_good_wiring(self):
        self.assertEqual(ab.diagnose_pins(VECTORS, read(lambda a, b: (a, b))), [])

    def test_open_pin(self):
        [p] = ab.diagnose_pins(VECTORS, read(lambda a, b: (a, 0)))
        self.assertIn("Pin 4 always reads 0 (open", p)

    def test_stuck_high(self):
        [p] = ab.diagnose_pins(VECTORS, read(lambda a, b: (1, b)))
        self.assertIn("Pin 3 always reads 1", p)

    def test_crossed(self):
        problems = ab.diagnose_pins(VECTORS, read(lambda a, b: (b, a)))
        self.assertEqual(len(problems), 2)
        self.assertTrue(all("crossed" in p for p in problems))

    def test_shorted_together(self):
        problems = ab.diagnose_pins(VECTORS, read(lambda a, b: (a | b, a | b)))
        self.assertEqual(len(problems), 2)
        self.assertTrue(all("shorted to" in p for p in problems))


class Analog(unittest.TestCase):
    def test_tracks(self):
        verdict, _ = ab.diagnose_analog([(500, 470), (2000, 2050)])
        self.assertEqual(verdict, ab.PASS)

    def test_open(self):
        verdict, text = ab.diagnose_analog([(500, 12), (2000, 30)])
        self.assertEqual(verdict, ab.FAIL)
        self.assertIn("open", text)

    def test_floating_input(self):
        # Payload 4, 2026-12-21: the device read ~620 mV whatever the host set.
        verdict, text = ab.diagnose_analog([(500, 618), (2000, 620)])
        self.assertEqual(verdict, ab.FAIL)
        self.assertIn("floats", text)

    def test_wrong_level(self):
        verdict, text = ab.diagnose_analog([(500, 900), (2000, 1400)])
        self.assertEqual(verdict, ab.FAIL)
        self.assertIn("does not track", text)


class HostDac(unittest.TestCase):
    def test_h533_host_on_d13(self):
        line = "aout: manual 499mV (DAC1_OUT2 PA5/D13, sense model 0.3V + 0.5mV/W)  gpio: Pin3=auto"
        self.assertIsNone(ab.diagnose_host_dac("H533", line)[0])

    def test_old_h533_host_firmware(self):
        # Host 1, 2026-12-21: its DAC was on PA4, which no H533 header carries.
        line = "aout: auto 300mV (PA4 DAC, sense model 0.3V + 0.5mV/W)  gpio: Pin3=auto"
        verdict, text = ab.diagnose_host_dac("H533", line)
        self.assertEqual(verdict, ab.FAIL)
        self.assertIn("out of date", text)
        self.assertIn("not a payload fault", text)

    def test_g0_host_old_text_is_fine(self):
        line = "aout: auto 300mV (PA4 DAC, sense model 0.3V + 0.5mV/W)  gpio: Pin3=auto"
        self.assertIsNone(ab.diagnose_host_dac("G071", line)[0])

    def test_unknown_board_goes_ahead(self):
        self.assertIsNone(ab.diagnose_host_dac(None, "")[0])


class FlashVerdict(unittest.TestCase):
    IMG = bytes(range(256)) * 40

    def reply(self, crc, n=None):
        return f"#FWCRC len={len(self.IMG) if n is None else n} crc={crc:08x}\napex> "

    def test_same_build_skips(self):
        same, why = ab.flash_verdict(self.IMG, self.reply(zlib.crc32(self.IMG)))
        self.assertTrue(same)
        self.assertIn("already runs this build", why)

    def test_other_build_flashes(self):
        same, why = ab.flash_verdict(self.IMG, self.reply(zlib.crc32(self.IMG) ^ 1))
        self.assertFalse(same)
        self.assertIn("another build", why)

    def test_length_mismatch_flashes(self):
        self.assertFalse(ab.flash_verdict(self.IMG, self.reply(zlib.crc32(self.IMG), n=8))[0])

    def test_old_firmware_flashes(self):
        same, why = ab.flash_verdict(self.IMG, "?? unknown command 'fwcrc' (try help)\napex> ")
        self.assertFalse(same)
        self.assertIn("older firmware", why)

    def test_silent_board_flashes(self):
        self.assertFalse(ab.flash_verdict(self.IMG, "")[0])
        self.assertFalse(ab.flash_verdict(self.IMG, "\x1f")[0])


if __name__ == "__main__":
    unittest.main()
