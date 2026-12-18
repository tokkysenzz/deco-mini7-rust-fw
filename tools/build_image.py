#!/usr/bin/env python3
"""Convert a compiled MIPS32 ELF (`mini7-fw`) into flash-ready `.bin` and Intel `.hex` images.

Enforces hardware & bootloader safety invariants for XP-Pen Deco Mini 7 v01 Rev C (PIC32MX230F128H):
- Entry point == 0x9D007000
- App Flash segments strictly within 0x9D006000..0x9D01DFFF (DFU magic page 0x9D01E000..0x9D01EFFF kept 0xFF)
- Exact 102,400-byte binary image and bit-verified Intel HEX round-trip (physical 0x1D006000..0x1D01EFFF)
- No `.got` section; `.usb_bdt` placed at 0xA0000800 (512-byte aligned)
- Optional static Capstone check ensuring zero `$gp` / `jalr $t9` PIC stubs
"""

import argparse
import hashlib
import struct
from pathlib import Path

FLASH_BASE = 0x9D006000
PHYS_BASE = 0x1D006000
FLASH_TOTAL = 102400  # 0x19000 bytes (0x1D006000..0x1D01EFFF)
DFU_PAGE_START = 0x9D01E000


def write_intel_hex(image: bytes, phys_base: int, hex_path: Path) -> None:
    lines: list[str] = []
    cur_upper = None
    for off in range(0, len(image), 16):
        phys = phys_base + off
        upper = phys >> 16
        if upper != cur_upper:
            rec = bytes([2, 0, 0, 4, (upper >> 8) & 0xFF, upper & 0xFF])
            csum = (-sum(rec)) & 0xFF
            lines.append(":" + (rec + bytes([csum])).hex().upper())
            cur_upper = upper
        chunk = image[off : off + 16]
        low = phys & 0xFFFF
        rec = bytes([len(chunk), (low >> 8) & 0xFF, low & 0xFF, 0]) + chunk
        csum = (-sum(rec)) & 0xFF
        lines.append(":" + (rec + bytes([csum])).hex().upper())
    lines.append(":00000001FF")
    hex_path.write_text("\n".join(lines) + "\n", encoding="ascii")


def verify_intel_hex(hex_path: Path, expected: bytes, phys_base: int) -> None:
    decoded = bytearray([0xFF] * len(expected))
    upper = 0
    for line in hex_path.read_text(encoding="ascii").splitlines():
        if not line.startswith(":"):
            continue
        raw = bytes.fromhex(line[1:])
        assert (sum(raw) & 0xFF) == 0, f"Bad Intel HEX checksum on line: {line}"
        cnt, addr, rtype = raw[0], (raw[1] << 8) | raw[2], raw[3]
        if rtype == 0:
            phys = upper + addr
            if phys_base <= phys < phys_base + len(expected):
                start = phys - phys_base
                decoded[start : start + cnt] = raw[4 : 4 + cnt]
        elif rtype == 4:
            upper = ((raw[4] << 8) | raw[5]) << 16
        elif rtype == 1:
            break
    assert bytes(decoded) == expected, f"{hex_path.name}: Intel HEX round-trip mismatch!"


def extract_and_verify(elf_path: Path, bin_path: Path | None, hex_path: Path | None) -> tuple[bytes, dict]:
    elf = elf_path.read_bytes()
    assert elf[:4] == b"\x7fELF" and elf[4] == 1 and elf[5] == 1, "Not a 32-bit little-endian ELF"
    e_entry, e_phoff, e_shoff = struct.unpack_from("<III", elf, 24)
    e_phentsize, e_phnum, e_shentsize, e_shnum, e_shstrndx = struct.unpack_from("<HHHHH", elf, 42)
    assert e_entry == 0x9D007000, f"Unexpected entry 0x{e_entry:08X} (expected 0x9D007000)"

    image = bytearray([0xFF] * FLASH_TOTAL)
    max_flash_end = FLASH_BASE
    for idx in range(e_phnum):
        off = e_phoff + idx * e_phentsize
        p_type, p_offset, p_vaddr, p_paddr, p_filesz, p_memsz, p_flags, p_align = struct.unpack_from("<8I", elf, off)
        if p_type == 1 and p_filesz > 0 and FLASH_BASE <= p_paddr < FLASH_BASE + FLASH_TOTAL:
            seg_end = p_paddr + p_filesz
            assert seg_end <= DFU_PAGE_START, (
                f"Flash segment 0x{p_paddr:08X}..0x{seg_end:08X} overlaps DFU page 0x{DFU_PAGE_START:08X}!"
            )
            start_idx = p_paddr - FLASH_BASE
            image[start_idx : start_idx + p_filesz] = elf[p_offset : p_offset + p_filesz]
            max_flash_end = max(max_flash_end, seg_end)

    assert all(b == 0xFF for b in image[DFU_PAGE_START - FLASH_BASE :]), "DFU page is not erased (0xFF)!"

    shstr_off, shstr_sz = struct.unpack_from("<II", elf, e_shoff + e_shstrndx * e_shentsize + 16)
    shstr = elf[shstr_off : shstr_off + shstr_sz]
    sections: dict[str, tuple[int, int, int]] = {}
    print(f"=== {elf_path.name} (flash used: {max_flash_end - FLASH_BASE} B, ends 0x{max_flash_end:08X}) ===")
    for idx in range(e_shnum):
        off = e_shoff + idx * e_shentsize
        sh_name, sh_type, sh_flags, sh_addr, sh_offset, sh_size, _, _, sh_addralign, _ = struct.unpack_from("<10I", elf, off)
        nm = shstr[sh_name : shstr.find(b"\x00", sh_name)].decode("ascii", "replace")
        if sh_size > 0 or sh_addr != 0:
            sections[nm] = (sh_addr, sh_size, sh_addralign)
            if not nm.startswith(".debug_"):
                print(f"  {nm:16s} addr=0x{sh_addr:08X} size=0x{sh_size:05X} ({sh_size:5d} B) align={sh_addralign}")

    assert ".got" not in sections, "Unexpected .got section in static bare-metal binary!"
    assert sections.get(".usb_bdt") == (0xA0000800, 0x200, 512), f"Bad .usb_bdt: {sections.get('.usb_bdt')}"

    try:
        from capstone import Cs, CS_ARCH_MIPS, CS_MODE_MIPS32, CS_MODE_LITTLE_ENDIAN

        md = Cs(CS_ARCH_MIPS, CS_MODE_MIPS32 | CS_MODE_LITTLE_ENDIAN)
        txt_start = sections[".reset"][0]
        txt_end = sections[".text"][0] + sections[".text"][1]
        for va in range(txt_start, txt_end, 4):
            ins = next(md.disasm(image[va - FLASH_BASE : va - FLASH_BASE + 4], va), None)
            if ins:
                assert "$gp" not in ins.op_str, f"Unexpected $gp reference at 0x{va:08X}"
                assert not (ins.mnemonic == "jalr" and "$t9" in ins.op_str), f"Unexpected PIC jalr $t9 at 0x{va:08X}"
        print("  [OK] Capstone static check: zero $gp / PIC jalr $t9 stubs.")
    except ImportError:
        print("  [INFO] capstone not installed; skipping optional $gp/PIC static disassembly scan.")

    flat = bytes(image)
    if bin_path is not None:
        bin_path.parent.mkdir(parents=True, exist_ok=True)
        bin_path.write_bytes(flat)
        sha_bin = hashlib.sha256(flat).hexdigest().upper()
        print(f"  Wrote {bin_path} ({len(flat)} B) SHA-256={sha_bin}")
    if hex_path is not None:
        hex_path.parent.mkdir(parents=True, exist_ok=True)
        write_intel_hex(flat, PHYS_BASE, hex_path)
        verify_intel_hex(hex_path, flat, PHYS_BASE)
        sha_hex = hashlib.sha256(hex_path.read_bytes()).hexdigest().upper()
        print(f"  Wrote {hex_path} ({hex_path.stat().st_size} B) SHA-256={sha_hex}")

    return flat, sections


def main() -> None:
    ap = argparse.ArgumentParser(description="Build & verify Deco Mini 7 Rev C .bin and Intel .hex images from ELF.")
    ap.add_argument(
        "--elf",
        type=Path,
        default=Path("target/mipsel-unknown-none/release/mini7-fw"),
        help="Path to compiled MIPS32 ELF binary",
    )
    ap.add_argument("--bin", type=Path, default=Path("dist/mini7_rust_fw.bin"), help="Output 102,400-byte raw .bin path")
    ap.add_argument("--hex", type=Path, default=Path("dist/mini7_rust_fw.hex"), help="Output Intel .hex path")
    args = ap.parse_args()
    extract_and_verify(args.elf, args.bin, args.hex)


if __name__ == "__main__":
    main()
