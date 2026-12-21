"""Flash an STM32 through its ROM bootloader over the ST-Link VCP (ST AN3155).

No probe software needed: the NUCLEO's ST-Link bridges USART2 (PA2/PA3) to
USB, and the STM32's built-in bootloader listens there when BOOT0 is high at
reset. On a NUCLEO-H533RE, jumper CN7 pin 5 (VDD) to CN7 pin 7 (BOOT0), press
RESET, flash, remove the jumper, press RESET again.

    bazel run //reference_device/tools:stm32_uart_flash -- --port /dev/cu.usbmodem3102
    bazel run //reference_device/tools:stm32_uart_flash -- --port PORT --image other.bin

Erases only the bank-1 sectors the image covers, writes it at 0x08000000
and reads all of it back. The saved device profiles (bank 1, sectors 30-31)
and bank 2, the H533's flight log, are left as they are. --full-erase erases
all of bank 1, saved profiles included.

Exit status: 0 flashed and verified, 1 failed, 2 usage.
"""

from __future__ import annotations

import argparse
import glob
import os
import sys
import time
from typing import Callable, Optional

try:
    import serial
except ImportError:  # pragma: no cover
    serial = None

ACK, NACK = 0x79, 0x1F
FLASH_BASE = 0x08000000
BLOCK = 256
ERASE_BANK1 = 0xFFFE
SECTOR = 8192            # STM32H533 flash sector
PROF_FIRST_SECTOR = 30   # the saved-profile store (reference_device/App/Src/dev_prof.c)
PID_H533 = 0x478  # STM32H523/H533 (DBGMCU_IDCODE DEV_ID)
HERE = os.path.dirname(os.path.abspath(__file__))


class BootloaderError(Exception):
    pass


class Bootloader:
    """The STM32 ROM bootloader's USART protocol: 115200 8E1, every command
    `c, ~c`, every reply ACK (0x79) or NACK (0x1F)."""

    def __init__(self, port: str, baud: int = 115200):
        if serial is None:
            raise BootloaderError("pyserial is not installed")
        self.s = serial.Serial(port, baud, parity=serial.PARITY_EVEN, timeout=1.0)

    def close(self) -> None:
        self.s.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def _ack(self, what: str, timeout: float = 2.0) -> None:
        self.s.timeout = timeout
        b = self.s.read(1)
        if not b:
            raise BootloaderError(f"{what}: no answer")
        if b[0] != ACK:
            raise BootloaderError(f"{what}: got {b.hex()} (NACK = 1f)")

    def _cmd(self, c: int, what: str) -> None:
        self.s.write(bytes([c, c ^ 0xFF]))
        self._ack(what)

    def _addr(self, a: int, what: str) -> None:
        b = a.to_bytes(4, "big")
        self.s.write(b + bytes([b[0] ^ b[1] ^ b[2] ^ b[3]]))
        self._ack(what)

    def sync(self) -> str:
        """0x7F sets the bootloader's baud rate. A bootloader synced earlier
        takes it as a command byte and waits for the complement: send one and
        expect a NACK."""
        self.s.timeout = 1.0
        self.s.reset_input_buffer()
        self.s.write(b"\x7f")
        b = self.s.read(1)
        if b and b[0] == ACK:
            return "synced"
        if b and b[0] == NACK:
            return "already synced"
        if not b:
            self.s.write(b"\x00")
            b = self.s.read(1)
            if b and b[0] == NACK:
                return "already synced"
        raise BootloaderError(f"no bootloader answer (got {b.hex() or 'nothing'}): "
                              "is BOOT0 high, and was RESET pressed after setting it?")

    def product_id(self) -> int:
        self._cmd(0x02, "GET_ID")
        n = self.s.read(1)
        if not n:
            raise BootloaderError("GET_ID: short reply")
        pid = self.s.read(n[0] + 1)
        self._ack("GET_ID end")
        return int.from_bytes(pid, "big")

    def erase_special(self, code: int) -> None:
        self._cmd(0x44, "EXTENDED_ERASE")
        b = code.to_bytes(2, "big")
        self.s.write(b + bytes([b[0] ^ b[1]]))
        self._ack(f"erase {code:#06x}", timeout=60.0)

    def erase_sectors(self, sectors) -> None:
        """EXTENDED_ERASE of a list of sectors: N-1 then each number, 16-bit
        big-endian, then the XOR of all of those bytes."""
        sectors = list(sectors)
        if not 1 <= len(sectors) <= 0xFFF0:
            raise BootloaderError("erase: bad sector list")
        self._cmd(0x44, "EXTENDED_ERASE")
        body = (len(sectors) - 1).to_bytes(2, "big") + b"".join(n.to_bytes(2, "big") for n in sectors)
        cs = 0
        for x in body:
            cs ^= x
        self.s.write(body + bytes([cs]))
        self._ack(f"erase sectors {sectors[0]}..{sectors[-1]}", timeout=60.0)

    def write(self, a: int, data: bytes) -> None:
        self._cmd(0x31, "WRITE")
        self._addr(a, f"WRITE address {a:#x}")
        cs = len(data) - 1
        for x in data:
            cs ^= x
        self.s.write(bytes([len(data) - 1]) + data + bytes([cs]))
        self._ack(f"WRITE data {a:#x}", timeout=5.0)

    def read(self, a: int, n: int) -> bytes:
        self._cmd(0x11, "READ")
        self._addr(a, f"READ address {a:#x}")
        self.s.write(bytes([n - 1, (n - 1) ^ 0xFF]))
        self._ack("READ length")
        out = self.s.read(n)
        if len(out) != n:
            raise BootloaderError(f"READ {a:#x}: short ({len(out)}/{n})")
        return out


def sectors_for(n_bytes: int) -> int:
    """Bank-1 sectors an image of n_bytes at 0x08000000 covers."""
    return max(1, -(-n_bytes // SECTOR))


def flash_image(port: str, image: bytes, expect_pid: Optional[int] = PID_H533,
                say: Callable[[str], None] = print, full_erase: bool = False) -> None:
    """Erase the sectors `image` covers (all of bank 1 with full_erase), write
    it at 0x08000000, read it all back. Raises BootloaderError on any
    failure."""
    n_sec = sectors_for(len(image))
    if not full_erase and n_sec > PROF_FIRST_SECTOR:
        raise BootloaderError(f"image is {len(image)} bytes: it would overwrite the saved-profile "
                              f"store at sector {PROF_FIRST_SECTOR} (use --full-erase)")
    image = image + b"\xff" * (-len(image) % BLOCK)
    with Bootloader(port) as bl:
        say(f"bootloader {bl.sync()}")
        pid = bl.product_id()
        if expect_pid is not None and pid != expect_pid:
            raise BootloaderError(f"product id {pid:#05x}, expected {expect_pid:#05x} "
                                  "(not an STM32H533: wrong board, or pass --any-chip)")
        if full_erase:
            say(f"product id {pid:#05x}; erasing bank 1 (saved profiles too)")
            bl.erase_special(ERASE_BANK1)
        else:
            say(f"product id {pid:#05x}; erasing sectors 0-{n_sec - 1} (saved profiles kept)")
            bl.erase_sectors(range(n_sec))
        t = time.monotonic()
        for off in range(0, len(image), BLOCK):
            bl.write(FLASH_BASE + off, image[off:off + BLOCK])
            if off and off % 16384 == 0:
                say(f"  wrote {off // 1024} of {len(image) // 1024} KB")
        say(f"wrote {len(image)} bytes in {time.monotonic() - t:.1f} s; verifying")
        for off in range(0, len(image), BLOCK):
            if bl.read(FLASH_BASE + off, BLOCK) != image[off:off + BLOCK]:
                raise BootloaderError(f"verify failed at {FLASH_BASE + off:#x}")
        say("verified")


def default_image() -> Optional[str]:
    """The H533 reference-device image built beside this tool (a runfile)."""
    hits = glob.glob(os.path.join(HERE, "..", "reference_device_h533.bin"))
    return os.path.normpath(hits[0]) if hits else None


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--port", required=True, help="the board's ST-Link VCP")
    ap.add_argument("--image", help="raw .bin for 0x08000000 (default: the H533 reference device)")
    ap.add_argument("--any-chip", action="store_true", help="skip the STM32H533 product-id check")
    ap.add_argument("--full-erase", action="store_true",
                    help="erase all of bank 1 first, saved device profiles included")
    args = ap.parse_args(argv)
    wd = os.environ.get("BUILD_WORKING_DIRECTORY")
    if args.image and wd and not os.path.isabs(args.image):
        args.image = os.path.join(wd, args.image)
    path = args.image or default_image()
    if not path:
        ap.error("no --image, and no reference_device_h533.bin beside this tool")
    try:
        flash_image(args.port, open(path, "rb").read(), None if args.any_chip else PID_H533,
                    full_erase=args.full_erase)
    except (BootloaderError, OSError) as e:
        sys.stderr.write(f"flash failed: {e}\n")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
