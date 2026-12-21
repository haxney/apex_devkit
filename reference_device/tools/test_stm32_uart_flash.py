"""stm32_uart_flash: the sector-list erase that keeps the saved profiles.

    bazel test //reference_device/tools:test_stm32_uart_flash
"""

import unittest

import stm32_uart_flash as uf


class FakeSerial:
    """Answers every read with ACK and records what was written."""

    def __init__(self):
        self.out = bytearray()
        self.timeout = 1.0

    def write(self, b):
        self.out += b

    def read(self, n):
        return bytes([uf.ACK]) * n


def bootloader() -> uf.Bootloader:
    bl = uf.Bootloader.__new__(uf.Bootloader)
    bl.s = FakeSerial()
    return bl


class EraseTest(unittest.TestCase):
    def test_sector_list_packet(self):
        bl = bootloader()
        bl.erase_sectors(range(3))
        # command 0x44 + complement, then N-1=2, sectors 0,1,2, XOR checksum
        body = bytes([0x00, 0x02, 0x00, 0x00, 0x00, 0x01, 0x00, 0x02])
        cs = 0
        for x in body:
            cs ^= x
        self.assertEqual(bytes(bl.s.out), bytes([0x44, 0xBB]) + body + bytes([cs]))

    def test_sectors_for(self):
        self.assertEqual(uf.sectors_for(1), 1)
        self.assertEqual(uf.sectors_for(uf.SECTOR), 1)
        self.assertEqual(uf.sectors_for(uf.SECTOR + 1), 2)
        self.assertEqual(uf.sectors_for(74660), 10)

    def test_refuses_image_reaching_profile_store(self):
        big = b"\x00" * (uf.PROF_FIRST_SECTOR * uf.SECTOR + 1)
        with self.assertRaises(uf.BootloaderError):
            uf.flash_image("/dev/null-not-opened", big)

    def test_image_ending_below_store_is_fine(self):
        self.assertLessEqual(uf.sectors_for(uf.PROF_FIRST_SECTOR * uf.SECTOR), uf.PROF_FIRST_SECTOR)


if __name__ == "__main__":
    unittest.main()
