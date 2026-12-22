"""apex_load_profiles: slot names, the load plan, and the command sequence it
sends, against a fake board."""

import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import apex_load_profiles as lp  # noqa: E402

GOOD = "# test\npre clear\nset act inf\npre add label=SLF src=timer ms=100 start=auto\n"


class FakeBoard:
    """Answers like the REPL; `refuse` maps a command prefix to a ?? reply."""

    def __init__(self, refuse=None):
        self.sent = []
        self.refuse = refuse or {}

    def cmd(self, line, until=None, timeout=1.5):
        self.sent.append(line)
        for prefix, why in self.refuse.items():
            if line.startswith(prefix):
                return f"{line}\n?? {why}\napex> "
        if line == "apply":
            return "apply\napplied: 1 precondition(s); re-enumerating\napex> "
        if line.startswith("prof save"):
            return f"{line}\nsaved\napex> "
        return f"{line}\napex> "


class Files(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()

    def tearDown(self):
        self.dir.cleanup()

    def write(self, name, text=GOOD):
        path = os.path.join(self.dir.name, name)
        with open(path, "w", encoding="utf-8") as fh:
            fh.write(text)
        return path


class SlotName(unittest.TestCase):
    def test_drops_number_and_extension(self):
        self.assertEqual(lp.slot_name("flight_test_profiles/3_gpio_handshake.txt"), "gpio_handshake")

    def test_fits_the_firmware_limit(self):
        self.assertEqual(lp.slot_name("4_flight_envelope.txt"), "flight_envelope")
        self.assertEqual(len(lp.slot_name("1_a_very_long_profile_name.txt")), lp.NAME_MAX)

    def test_replaces_characters_the_board_rejects(self):
        self.assertEqual(lp.slot_name("2_uart timers!.txt"), "uart_timers_")

    def test_name_that_is_only_a_number(self):
        self.assertEqual(lp.slot_name("7.txt"), "7")


class Plan(Files):
    def test_slots_follow_file_order(self):
        a, b = self.write("1_bare.txt"), self.write("2_uart.txt")
        steps = lp.plan([a, b], first_slot=3)
        self.assertEqual([(s, n) for s, n, _, _ in steps], [(3, "bare"), (4, "uart")])
        self.assertEqual(steps[0][3][0], "pre clear")

    def test_too_many_for_the_slots(self):
        files = [self.write(f"{i}_p.txt") for i in range(3)]
        with self.assertRaisesRegex(ValueError, "need slots up to 9"):
            lp.plan(files, first_slot=7)

    def test_bad_file_is_caught_before_the_board(self):
        bad = self.write("2_bad.txt", "pre clear\nflog erase\n")
        with self.assertRaisesRegex(ValueError, "2_bad.txt: line 2: not a profile command"):
            lp.plan([self.write("1_ok.txt"), bad])

    def test_missing_file(self):
        with self.assertRaisesRegex(ValueError, "nope.txt"):
            lp.plan([os.path.join(self.dir.name, "nope.txt")])

    def test_repo_profiles_all_parse(self):
        root = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "flight_test_profiles")
        files = sorted(os.path.join(root, f) for f in os.listdir(root) if f.endswith(".txt")) \
            if os.path.isdir(root) else []
        if not files:
            self.skipTest("flight_test_profiles not in runfiles")
        steps = lp.plan(files)
        self.assertEqual([s for s, _, _, _ in steps], list(range(1, len(files) + 1)))


class Load(Files):
    def test_stages_applies_then_saves_each(self):
        steps = lp.plan([self.write("1_bare.txt"), self.write("2_uart.txt")])
        board = FakeBoard()
        lp.load(board, steps, boot=2)
        self.assertEqual(board.sent, [
            "pre clear", "set act inf", "pre add label=SLF src=timer ms=100 start=auto",
            "apply", "prof save 1 bare",
            "pre clear", "set act inf", "pre add label=SLF src=timer ms=100 start=auto",
            "apply", "prof save 2 uart",
            "prof boot 2", "prof list",
        ])

    def test_stops_at_the_first_refusal(self):
        steps = lp.plan([self.write("1_bare.txt"), self.write("2_uart.txt")])
        board = FakeBoard(refuse={"prof save 1": "not while ENABLED: disarm first (a save stalls the CPU)"})
        with self.assertRaisesRegex(lp.Refused, "prof save 1 bare.*not while ENABLED"):
            lp.load(board, steps, boot=None)
        self.assertEqual(board.sent[-1], "prof save 1 bare")

    def test_refusal_parsing(self):
        self.assertIsNone(lp.refusal("apply\napplied: 2\napex> "))
        self.assertEqual(lp.refusal("x\n?? bad value\n"), "bad value")


if __name__ == "__main__":
    unittest.main()
