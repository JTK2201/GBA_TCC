"""Save region of the raw microSD image (code/sdcard_loader/rom_loader.v).

The region starts at the descriptor's save_lba (the first sector after the
ROM) and holds two slots, A at save_lba and B at save_lba + 257. Each slot is
a header sector followed by the raw .sav image (32/64/128 KiB = 64/128/256
sectors). Header, little-endian:

    0x00 "GBSV" | 0x04 type (1 SRAM, 2 FLASH512, 3 FLASH1M) | 0x08 size
    0x0C seq    | 0x10 data_sum (32-bit sum of LE halfwords) | 0x14 rom_sum

The hardware restores the valid slot with the highest seq and writes the next
commit into the other one, data first and header last.

Command line -- pull the newest save off a card dump into a .sav file that
emulators (mGBA, NanoBoyAdvance) load:

    python3 sdcard_save.py extract dump.img game.sav

where dump.img is read from the game's descriptor on (LBA 2048 + game *
0x20000), e.g. for game 0
    sudo dd if=/dev/sdX of=dump.img bs=512 skip=2048 count=<printed by
    gba_to_sdcard.py>
"""

import struct
import sys
from pathlib import Path

SECTOR = 512
DESC_LBA = 2048                 # game 0's descriptor; must match rom_loader DESC_LBA
GAME_STRIDE = 0x20000           # sectors per game area; must match rom_loader GAME_STRIDE
SLOT_STRIDE = 257               # header + 256 data sectors; rom_loader SLOT_STRIDE
REGION_SECTORS = 2 * SLOT_STRIDE
MAGIC = b"GBSV"

# type code -> (name, size); the tag priority below matches rom_loader.v
TYPES = {1: ("SRAM", 0x8000), 2: ("FLASH512", 0x10000), 3: ("FLASH1M", 0x20000)}


def save_type(rom: bytes):
    """Save type code the loader picks from the ROM's library tag, or None."""
    if b"FLASH1M_V" in rom:
        return 3
    if b"FLASH512_V" in rom or b"FLASH_V" in rom:
        return 2
    if b"SRAM_V" in rom or b"SRAM_F_V" in rom:
        return 1
    return None


def halfword_sum(data: bytes) -> int:
    """32-bit sum of the little-endian halfwords (rom_loader / save_writer)."""
    return sum(struct.unpack(f"<{len(data) // 2}H", data)) & 0xFFFFFFFF


def header(type_code: int, seq: int, data: bytes, rom_sum: int) -> bytes:
    size = TYPES[type_code][1]
    hdr = MAGIC + struct.pack("<IIIII", type_code, size, seq, halfword_sum(data), rom_sum)
    return hdr + bytes(SECTOR - len(hdr))


def newest_slot(region: bytes, type_code: int, rom_sum: int):
    """(slot, seq, data) of the valid slot the loader would restore, or None."""
    best = None
    size = TYPES[type_code][1]
    for slot in (0, 1):
        base = slot * SLOT_STRIDE * SECTOR
        hdr = region[base:base + 24]
        if len(hdr) < 24 or hdr[:4] != MAGIC:
            continue
        t, sz, seq, dsum, rsum = struct.unpack("<IIIII", hdr[4:24])
        data = region[base + SECTOR:base + SECTOR + size]
        if (t, sz, rsum) != (type_code, size, rom_sum) or len(data) != size:
            continue
        if halfword_sum(data) != dsum:
            print(f"slot {'AB'[slot]}: data sum mismatch (seq {seq}); skipped")
            continue
        if best is None or seq > best[1]:
            best = (slot, seq, data)
    return best


def extract(dump_path: Path, sav_path: Path) -> None:
    dump = dump_path.read_bytes()
    if dump[:4] != b"GBAR":
        raise SystemExit("dump does not start with the GBAR descriptor "
                         "(dd skip=<the game's descriptor LBA>?)")
    rom_len, save_lba, rom_sum = struct.unpack("<III", dump[4:16])
    rom = dump[SECTOR:SECTOR + rom_len]
    type_code = save_type(rom)
    if type_code is None:
        raise SystemExit("the ROM carries no supported save tag")
    # save_lba is absolute; the dump starts at this game's descriptor.
    desc_lba = DESC_LBA + ((save_lba - DESC_LBA) // GAME_STRIDE) * GAME_STRIDE
    off = (save_lba - desc_lba) * SECTOR
    region = dump[off:off + REGION_SECTORS * SECTOR]
    best = newest_slot(region, type_code, rom_sum)
    if best is None:
        raise SystemExit("no valid save on the card")
    slot, seq, data = best
    sav_path.write_bytes(data)
    print(f"{TYPES[type_code][0]} save, slot {'AB'[slot]} seq {seq}: "
          f"{len(data)} bytes -> {sav_path}")


def main() -> None:
    if len(sys.argv) != 4 or sys.argv[1] != "extract":
        raise SystemExit(f"usage: {Path(sys.argv[0]).name} extract <dump.img> <out.sav>")
    extract(Path(sys.argv[2]), Path(sys.argv[3]))


if __name__ == "__main__":
    main()
