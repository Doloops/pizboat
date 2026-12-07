#!/usr/bin/env python3
"""ELF → UF2 for the RP2040 (no extra tool needed). Usage: elf2uf2.py in.elf out.uf2"""
import struct, sys

FAMILY_RP2040 = 0xE48BFF56
FLASH = range(0x10000000, 0x11000000)

def segments(elf):
    phoff, = struct.unpack_from('<I', elf, 28)
    phnum, = struct.unpack_from('<H', elf, 44)
    for i in range(phnum):
        p_type, off, _va, pa, filesz, *_ = struct.unpack_from('<8I', elf, phoff + 32 * i)
        if p_type == 1 and filesz and pa in FLASH:
            yield pa, elf[off:off + filesz]

def main(src, dst):
    elf = open(src, 'rb').read()
    assert elf[:4] == b'\x7fELF' and elf[4] == 1, 'not a 32-bit ELF'
    pages = {}  # 256-byte aligned address → bytearray
    for addr, data in segments(elf):
        for i, b in enumerate(data):
            a = addr + i
            pages.setdefault(a & ~0xFF, bytearray(256))[a & 0xFF] = b
    assert 0x10000000 in pages, 'no boot2 at the start of flash'
    out = bytearray()
    for n, base in enumerate(sorted(pages)):
        out += struct.pack('<8I', 0x0A324655, 0x9E5D5157, 0x2000, base, 256, n, len(pages), FAMILY_RP2040)
        out += pages[base] + bytes(476 - 256) + struct.pack('<I', 0x0AB16F30)
    open(dst, 'wb').write(out)
    print(f'{dst}: {len(pages)} blocks, {len(pages) * 256} bytes of flash')

if __name__ == '__main__':
    main(*sys.argv[1:3])
