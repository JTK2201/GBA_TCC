"""Build the raw microSD image read by code/sdcard_loader/rom_loader.v.

The card holds up to four games. Game N (0-3, chosen on the board with
SW[1:0] at power-up / reset) occupies its own 64 MiB area starting at
LBA 2048 + N * 0x20000. The image starts at that area's descriptor sector and
is followed by the ROM, zero-padded to a whole sector:

    offset 0x000  "GBAR"                    magic
    offset 0x004  rom_length_bytes (LE32)
    offset 0x008  save_lba (LE32)           first sector after the ROM: the save
                                            region (see sdcard_save.py)
    offset 0x00C  rom_sum (LE32)            sum of the ROM halfwords; the loader
                                            refuses to boot on a mismatch (E7)
    offset 0x200  ROM image, contiguous

The save region itself is left out of the image, so re-writing the same ROM
keeps the save on the card. `--save game.sav` imports an emulator save
instead: the image then also covers slot A (header seq 1 + the save) and an
empty slot B header, so no older save on the card can override the import.

This script only writes a file. It never touches a device: writing the card is
left to an explicit, reviewed `dd` command, printed at the end.
"""

import argparse
import struct
from pathlib import Path

import sdcard_save

SECTOR = 512
DESC_LBA = sdcard_save.DESC_LBA     # game 0's descriptor; rom_loader DESC_LBA
GAME_STRIDE = sdcard_save.GAME_STRIDE   # sectors per game; rom_loader GAME_STRIDE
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
    ap = argparse.ArgumentParser(description="Build the raw microSD image for rom_loader.")
    ap.add_argument("rom", type=Path, help="input .gba")
    ap.add_argument("img", type=Path, help="output image (written at the game's area, see --game)")
    ap.add_argument("--game", type=int, default=0, choices=range(4),
                    help="game slot 0-3, selected on the board by SW[1:0] (default 0)")
    ap.add_argument("--save", type=Path, help="import this .sav into save slot A")
    args = ap.parse_args()
    desc_lba = DESC_LBA + args.game * GAME_STRIDE

    rom_path, img_path = args.rom, args.img
    rom = rom_path.read_bytes()
    if not rom:
        raise SystemExit("ROM is empty")
    if len(rom) > MAX_ROM:
        raise SystemExit(f"ROM is {len(rom)} bytes; the maximum is {MAX_ROM}")

    rom_sectors = (len(rom) + SECTOR - 1) // SECTOR
    save_lba = desc_lba + 1 + rom_sectors          # first sector after the ROM

    descriptor = bytearray(SECTOR)
    descriptor[0:4] = b"GBAR"
    descriptor[4:8] = struct.pack("<I", len(rom))
    descriptor[8:12] = struct.pack("<I", save_lba)
    descriptor[12:16] = struct.pack("<I", rom_sum(rom))

    image = bytes(descriptor) + rom + bytes(rom_sectors * SECTOR - len(rom))
    type_code = sdcard_save.save_type(rom)
    if args.save is not None:
        if type_code is None:
            raise SystemExit("--save: the ROM carries no supported save tag "
                             "(FLASH1M_V, FLASH512_V/FLASH_V, SRAM_V/SRAM_F_V)")
        name, size = sdcard_save.TYPES[type_code]
        sav = args.save.read_bytes()
        if len(sav) != size:
            raise SystemExit(f"--save: {args.save} is {len(sav)} bytes; "
                             f"a {name} save is {size}")
        slot_a = sdcard_save.header(type_code, 1, sav, rom_sum(rom)) + sav
        slot_a += bytes((sdcard_save.SLOT_STRIDE * SECTOR) - len(slot_a))
        image += slot_a + bytes(SECTOR)            # slot A, empty slot B header
    img_path.write_bytes(image)

    print(f"{rom_path.name}: {len(rom)} bytes -> {img_path} "
          f"({len(image) // SECTOR} sectors, starting at LBA {desc_lba})")
    print(f"game {args.game}: boot it with SW[1:0] = {args.game:02b} (SW1 SW0), then reset")
    print(f"estimated load time at 8.5 MHz: {len(rom) / LOAD_RATE:.1f} s")
    if type_code is None:
        print("save: none (no save tag in the ROM)")
    else:
        name = sdcard_save.TYPES[type_code][0]
        print(f"save: {name}, region at LBA {save_lba}.."
              f"{save_lba + sdcard_save.REGION_SECTORS - 1}"
              + (f"; {args.save} imported into slot A" if args.save else
                 " (not in this image: any save already on the card is kept)"))
        count = save_lba - desc_lba + sdcard_save.REGION_SECTORS
        print("to back the save up later (then sdcard_save.py extract):")
        print(f"    sudo dd if=/dev/sdX of=dump.img bs={SECTOR} skip={desc_lba} count={count}")
    if not header_checksum_ok(rom):
        print("warning: GBA header checksum (0xBD) is wrong or missing; "
              "the retail BIOS will not boot this ROM")
    print()
    print("To write the card, first identify the device with `lsblk` and make")
    print("sure it is the microSD card -- dd to the wrong device destroys it:")
    print(f"    sudo dd if={img_path} of=/dev/sdX bs={SECTOR} "
          f"seek={desc_lba} conv=fsync")


if __name__ == "__main__":
    main()
