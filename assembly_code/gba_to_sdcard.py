"""Build the raw microSD image read by code/sdcard_loader/rom_loader.v.

The image starts at the descriptor sector (LBA 2048 on the card) and is
followed by the ROM, zero-padded to a whole sector:

    offset 0x000  "GBAR"                    magic
    offset 0x004  rom_length_bytes (LE32)
    offset 0x008  save_lba (LE32)           phase 2; written now, ignored today
    offset 0x00C  rom_sum (LE32)            sum of the ROM halfwords; the loader
                                            refuses to boot on a mismatch (E7)
    offset 0x200  ROM image, contiguous

This script only writes a file. It never touches a device: writing the card is
left to an explicit, reviewed `dd` command, printed at the end.
"""

import struct
import sys
from pathlib import Path

SECTOR = 512
DESC_LBA = 2048                     # must match rom_loader DESC_LBA
MAX_ROM = 32 * 1024 * 1024          # GBA maximum; must match rom_loader MAX_ROM
LOAD_RATE = 1.06e6                  # bytes/s at 8.5 MHz SCLK (8 bits per byte)


def header_checksum_ok(rom: bytes) -> bool:
    """The retail BIOS refuses to boot a ROM whose header complement is wrong."""
    if len(rom) < 0xC0:
        return False
    total = sum(rom[0xA0:0xBD])
    return rom[0xBD] == ((-(total + 0x19)) & 0xFF)


def rom_sum(rom: bytes) -> int:
    """32-bit sum of the little-endian halfwords rom_loader writes to SDRAM.

    An odd length leaves a last halfword whose high byte the loader pads with 0xFF.
    """
    padded = rom + (b"\xff" if len(rom) % 2 else b"")
    total = sum(padded[i] | (padded[i + 1] << 8) for i in range(0, len(padded), 2))
    return total & 0xFFFFFFFF


def main() -> None:
    if len(sys.argv) != 3:
        raise SystemExit(
            f"usage: {Path(sys.argv[0]).name} <input.gba> <output.img>")

    rom_path, img_path = Path(sys.argv[1]), Path(sys.argv[2])
    rom = rom_path.read_bytes()
    if not rom:
        raise SystemExit("ROM is empty")
    if len(rom) > MAX_ROM:
        raise SystemExit(f"ROM is {len(rom)} bytes; the maximum is {MAX_ROM}")

    rom_sectors = (len(rom) + SECTOR - 1) // SECTOR
    save_lba = DESC_LBA + 1 + rom_sectors          # first sector after the ROM

    descriptor = bytearray(SECTOR)
    descriptor[0:4] = b"GBAR"
    descriptor[4:8] = struct.pack("<I", len(rom))
    descriptor[8:12] = struct.pack("<I", save_lba)
    descriptor[12:16] = struct.pack("<I", rom_sum(rom))

    image = bytes(descriptor) + rom + bytes(rom_sectors * SECTOR - len(rom))
    img_path.write_bytes(image)

    print(f"{rom_path.name}: {len(rom)} bytes -> {img_path} "
          f"({1 + rom_sectors} sectors, starting at LBA {DESC_LBA})")
    print(f"estimated load time at 8.5 MHz: {len(rom) / LOAD_RATE:.1f} s")
    if not header_checksum_ok(rom):
        print("warning: GBA header checksum (0xBD) is wrong or missing; "
              "the retail BIOS will not boot this ROM")
    print()
    print("To write the card, first identify the device with `lsblk` and make")
    print("sure it is the microSD card -- dd to the wrong device destroys it:")
    print(f"    sudo dd if={img_path} of=/dev/sdX bs={SECTOR} "
          f"seek={DESC_LBA} conv=fsync")


if __name__ == "__main__":
    main()
