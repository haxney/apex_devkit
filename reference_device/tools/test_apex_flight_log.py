"""apex_flight_log's per-board folders: which folder a dump's logs go to."""

import os
import subprocess
import sys
import tempfile
import unittest
from types import SimpleNamespace
from unittest import mock

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import apex_flight_log as afl  # noqa: E402

SN = "005100283235511338363730"


class BoardDir(unittest.TestCase):
    def setUp(self):
        os.environ.pop("BUILD_WORKING_DIRECTORY", None)

    def test_board_gets_its_own_folder(self):
        self.assertEqual(afl.board_dir(None, SN), os.path.join("logdump", "device", SN))
        self.assertEqual(afl.board_dir("/logs", SN), os.path.join("/logs", SN))

    def test_board_name_overrides_and_is_made_safe(self):
        self.assertEqual(afl.board_dir("/logs", "payload 5/x"), "/logs/payload_5_x")

    def test_unknown_serial(self):
        self.assertEqual(afl.board_dir("/logs", None), os.path.join("/logs", afl.UNKNOWN_BOARD))

    def test_saved_dump_goes_back_to_its_board_folder(self):
        src = os.path.join("/logs", SN, "flight", "apex_flog_1.bin")
        self.assertEqual(afl.board_dir(None, None, src), os.path.join("/logs", SN))

    def test_saved_dump_with_board_or_out_dir(self):
        src = "/somewhere/apex_flog_1.bin"
        self.assertEqual(afl.board_dir("/logs", "payload5", src), "/logs/payload5")
        self.assertEqual(afl.board_dir("/logs", None, src), "/logs")
        self.assertEqual(afl.board_dir(None, None, src), os.path.join("logdump", "device"))

    def test_bazel_run_resolves_the_default_from_the_callers_directory(self):
        with mock.patch.dict(os.environ, {"BUILD_WORKING_DIRECTORY": "/repo"}):
            self.assertEqual(afl.board_dir(None, SN), os.path.join("/repo", "logdump", "device", SN))


class BoardId(unittest.TestCase):
    def test_serial_of_the_port(self):
        ports = [SimpleNamespace(device="/dev/cu.usbmodem102", serial_number="002B003E3235511138363730"),
                 SimpleNamespace(device="/dev/cu.usbmodem3102", serial_number=SN)]
        fake = SimpleNamespace(comports=lambda: ports)
        with mock.patch.object(afl.serial_link, "list_ports", fake):
            self.assertEqual(afl.board_id("/dev/cu.usbmodem3102"), SN)
            self.assertIsNone(afl.board_id("/dev/cu.usbmodem9"))

    def test_no_pyserial_port_listing(self):
        with mock.patch.object(afl.serial_link, "list_ports", None):
            self.assertIsNone(afl.board_id("/dev/cu.usbmodem3102"))


HOST_STATUS = "070101ff03050103bd15"
DEV_STATUS = "090102050a030203ff01020201010395a3"


@unittest.skipUnless(os.path.exists(os.path.join(os.path.dirname(os.path.abspath(__file__)), "flog_enc_host")),
                     "needs :flog_enc_host (bazel test)")
class TextBesideEachSession(unittest.TestCase):
    """A dump made by the firmware's own encoder, decoded with --from."""

    def dump(self, tmp):
        cmds = ["boot 1 0 1000"]
        for k in range(5):
            cmds += [f"rx {1125 + 1000 * k} {HOST_STATUS}", f"tx {1140 + 1000 * k} {DEV_STATUS}"]
        cmds += ["boot 2 0 500", f"rx 600 {HOST_STATUS}", "flush"]
        host = os.path.join(os.path.dirname(os.path.abspath(__file__)), "flog_enc_host")
        data = subprocess.run([host], input=("\n".join(cmds) + "\n").encode(),
                              capture_output=True, check=True).stdout
        board = os.path.join(tmp, "payloadX", "flight")
        os.makedirs(board)
        src = os.path.join(board, "apex_flog_1.bin")
        with open(src, "wb") as fh:
            fh.write(data)
        return src

    def logs(self, tmp, ext):
        return sorted(f for f in os.listdir(os.path.join(tmp, "payloadX")) if f.endswith(ext))

    def test_writes_readable_text_for_each_session(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertEqual(afl.main(["--from", self.dump(tmp)]), 0)
            self.assertEqual(self.logs(tmp, ".log"), [])
            txts = self.logs(tmp, ".txt")
            self.assertEqual(len(txts), 2)
            with open(os.path.join(tmp, "payloadX", txts[0]), encoding="utf-8") as fh:
                text = fh.read()
            self.assertIn("host>dev  CFG  HOST_STATE", text)
            self.assertIn("dev>host  ACT  STATUS", text)

    def test_replay_log_on_request(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertEqual(afl.main(["--from", self.dump(tmp), "--replay-log"]), 0)
            self.assertEqual(len(self.logs(tmp, ".txt")), 2)
            self.assertEqual(len(self.logs(tmp, ".log")), 2)


if __name__ == "__main__":
    unittest.main()
