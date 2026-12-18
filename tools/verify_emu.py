#!/usr/bin/env python3
"""Self-contained MIPS32 M4K + PIC32MX230F128H peripheral + EMR physics emulator for `mini7-fw`.

Zero external dependencies beyond Python 3.10+ standard library.
Verifies 5 end-to-end hardware & protocol stages before ever flashing real silicon:
  [1/5] Boot, AFE/ADC1(0x0701)/CVRCON/CM3CON/OC1/RPB5R/CNPU init & TX-off safety assertions
  [2/5] USB Full-Speed enumeration (GetDevice, SetAddress, SetConfiguration) & silent idle
  [3/5] EMR hover lock, motion/frequency-shift tracking, heavy detune re-track, and edge LUT corners
  [4/5] Hardware ExpressKey (K3 -> 0xF0) & out-of-range leave (0xC0) reports
  [5/5] Safe DFU bootloader reboot recovery (0x03C8 -> NVM write 0x1212 @ 0x1D01E000 -> 0xBFC00000)
"""

import argparse
import math
import struct
from pathlib import Path

from build_image import extract_and_verify

X_COILS = [
    0xF2, 0xF1, 0xF0, 0xF3, 0xF5, 0xF7, 0xF6, 0xF4,
    0xEA, 0xE9, 0xE8, 0xEB, 0xED, 0xEF, 0xEE, 0xEC,
    0xDA, 0xD9, 0xD8, 0xDB, 0xDD, 0xDF, 0xDE, 0xDC,
    0xBA, 0xB9, 0xB8, 0xBB, 0xBD, 0xBF, 0xBE, 0xBC,
    0x7A,
]
Y_COILS = [
    0x32, 0x31, 0x30, 0x33, 0x35, 0x37, 0x36, 0x34,
    0x2A, 0x29, 0x28, 0x2B, 0x2D, 0x2F, 0x2E, 0x2C,
    0x1A, 0x19, 0x18, 0x1B, 0x1D,
]
PWM_PR2_SET0 = [
    0x85, 0x84, 0x83, 0x82, 0x81, 0x80, 0x7F, 0x7E,
    0x7D, 0x7C, 0x7B, 0x7A, 0x79, 0x78, 0x77, 0x76,
    0x75, 0x74, 0x73, 0x72, 0x71, 0x70, 0x6F, 0x6E,
    0x6D, 0x6C, 0x6B, 0x6A, 0x69, 0x68, 0x67, 0x66,
]


def run_emulator_suite(flat: bytes) -> None:
    ram = bytearray([0xAA] * 0x4000)
    dfu_page = bytearray([0xFF] * 0x1000)
    mmio = {
        0xBF881060: 0x00000000,  # IEC0
        0xBF881070: 0x00000080,  # IEC1 dirty from loader
        0xBF881030: 0x00000000,  # IFS0
        0xBF881040: 0x00000080,  # IFS1 dirty
        0xBF882000: 0x00000040,  # BMXCON
        0xBF800E00: 0x00008000,  # T5CON active from loader
        0xBF806000: 0x00008800,  # U1MODE
        0xBF885070: 0x00000080,  # U1OTGCON stale
        0xBF885080: 0x00000001,  # U1PWRC
        0xBF885250: 0x00000001,  # U1CON
        0xBF885210: 0x0000009F,  # U1IE
        0xBF886420: 0x0000003F,  # PORTE K3..K8 released
        0xBF886520: 0x00000003,  # PORTF K1..K2 released
        0xBF886110: 0x0000FFFF,  # TRISB reset default
        0xBF886310: 0x0000FFFF,  # TRISD reset default
        0xBF886510: 0x0000FFFF,  # TRISF reset default
    }

    sim_state = {
        "in_range": False,
        "coil_x": 16.3,
        "coil_y": 11.7,
        "freq_idx": 15.4,
        "keys_mask": 0x00,
    }

    tmr4_ticks = 0
    tmr5_ticks = 0
    total_ms = 0
    attached = False
    boot_jump = None
    nvm_keys: list[int] = []
    trn_clear_insn_idx = -100
    hw_out_ppbi = [0] * 16
    hw_in_ppbi = [0] * 16
    insn_count = 0

    last_tx_x = None
    last_tx_y = None
    last_tx_fi = None
    last_tx_cycles = 0
    cur_burst_cycles = 0
    tx_events = 0

    def trans(va: int):
        if 0x9D006000 <= va < 0x9D01E000:
            return ("flash", va - 0x9D006000)
        if 0xBD006000 <= va < 0xBD01E000:
            return ("flash", va - 0xBD006000)
        if 0x9D01E000 <= va < 0x9D01F000 or 0xBD01E000 <= va < 0xBD01F000:
            return ("dfu", va & 0xFFF)
        if 0xA0000000 <= va < 0xA0004000:
            return ("ram", va - 0xA0000000)
        if 0x80000000 <= va < 0x80004000:
            return ("ram", va - 0x80000000)
        if 0xBF800000 <= va < 0xBF900000:
            return ("mmio", va)
        raise RuntimeError(f"Unmapped address 0x{va:08X}")

    def decode_active_mux():
        latb = (mmio.get(0xBF886130, 0xFF00) >> 8) & 0xFF
        latd = mmio.get(0xBF886330, 0x00FF) & 0x3F
        xi = X_COILS.index(latb) + 1 if latb in X_COILS else 0
        yi = Y_COILS.index(latd) + 1 if latd in Y_COILS else 0
        return xi, yi

    def decode_pr2_idx():
        pr2 = mmio.get(0xBF800820, 0x77)
        return PWM_PR2_SET0.index(pr2) if pr2 in PWM_PR2_SET0 else 14

    def compute_adc_sample():
        if (mmio.get(0xBF886530, 0x8) & 0x8) != 0:
            return 2
        xi_rx, yi_rx = decode_active_mux()
        noise = 12 if (xi_rx != 0 or yi_rx != 0) else 3
        if not sim_state["in_range"] or last_tx_cycles == 0:
            return noise
        fi = last_tx_fi if last_tx_fi is not None else 15
        df = abs(fi - sim_state["freq_idx"])
        res_gain = 1.0 / (1.0 + (df / 1.8) ** 2)

        tx_gain = 0.0
        if last_tx_x and last_tx_y:
            dx = last_tx_x - sim_state["coil_x"]
            dy = last_tx_y - sim_state["coil_y"]
            tx_gain = math.exp(-0.35 * (dx * dx + dy * dy))
        elif last_tx_x:
            dx = last_tx_x - sim_state["coil_x"]
            tx_gain = 0.75 * math.exp(-0.45 * dx * dx)
        elif last_tx_y:
            dy = last_tx_y - sim_state["coil_y"]
            tx_gain = 0.75 * math.exp(-0.45 * dy * dy)

        if xi_rx == 0 and yi_rx == 0:
            rx_gain = 0.0
        elif xi_rx != 0 and yi_rx == 0:
            dx = xi_rx - sim_state["coil_x"]
            rx_gain = math.exp(-0.55 * dx * dx)
        elif yi_rx != 0 and xi_rx == 0:
            dy = yi_rx - sim_state["coil_y"]
            rx_gain = math.exp(-0.55 * dy * dy)
        else:
            dx = xi_rx - sim_state["coil_x"]
            dy = yi_rx - sim_state["coil_y"]
            rx_gain = max(math.exp(-0.45 * dx * dx), math.exp(-0.45 * dy * dy))

        amp = int(round(noise + 850.0 * res_gain * tx_gain * rx_gain))
        return min(1023, max(0, amp))

    def rd32(va: int) -> int:
        nonlocal tmr4_ticks, tmr5_ticks, total_ms
        if va & 3:
            raise RuntimeError(f"Unaligned lw 0x{va:08X}")
        k, o = trans(va)
        if k == "flash":
            return struct.unpack_from("<I", flat, o)[0]
        if k == "dfu":
            return struct.unpack_from("<I", dfu_page, o)[0]
        if k == "ram":
            return struct.unpack_from("<I", ram, o)[0]
        if o in (0xBF885200, 0xBF885240):
            elapsed = insn_count - trn_clear_insn_idx
            assert elapsed >= 6, f"SILICON VIOLATION: read 0x{o:08X} {elapsed} insns after TRNIF!"
        if o == 0xBF881030:
            ifs = mmio.get(0xBF881030, 0)
            if mmio.get(0xBF800800, 0) & 0x8000:
                ifs |= 1 << 9
                mmio[0xBF881030] = ifs
            return ifs
        if o == 0xBF800C10:
            if mmio.get(0xBF800C00, 0) & 0x8000:
                pr = (mmio.get(0xBF800C20, 59999) + 1)
                tmr4_ticks += 300
                while tmr4_ticks >= pr:
                    tmr4_ticks -= pr
                    total_ms += 1
            return tmr4_ticks
        if o == 0xBF800E10:
            if mmio.get(0xBF800E00, 0) & 0x8000:
                pr = (mmio.get(0xBF800E20, 59999) + 1)
                tmr5_ticks = (tmr5_ticks + 12000) % pr
            return tmr5_ticks
        if o == 0xBF886420:
            return (~(sim_state["keys_mask"] >> 2)) & 0x3F
        if o == 0xBF886520:
            return (~sim_state["keys_mask"]) & 0x03
        return mmio.get(o, 0)

    def wr32(va: int, val: int) -> None:
        nonlocal attached, trn_clear_insn_idx, tmr4_ticks
        nonlocal last_tx_x, last_tx_y, last_tx_fi, last_tx_cycles, cur_burst_cycles, tx_events
        val &= 0xFFFFFFFF
        if va & 3:
            raise RuntimeError(f"Unaligned sw 0x{va:08X}")
        k, o = trans(va)
        if k == "ram":
            struct.pack_into("<I", ram, o, val)
            return
        if 0xBF885040 <= o < 0xBF885400:
            assert (o & 0xF) == 0, f"Invalid USB atomic offset write at 0x{o:08X}"
            if o in (0xBF885200, 0xBF885220):
                mmio[o] = mmio.get(o, 0) & ~val
                if o == 0xBF885200 and (val & 8):
                    trn_clear_insn_idx = insn_count
                return
            if o == 0xBF885250:
                if val & 0x02:
                    hw_out_ppbi[:] = [0] * 16
                    hw_in_ppbi[:] = [0] * 16
                if val & 1:
                    assert (mmio.get(0xBF885080, 0) & 1) == 1
                    attached = True
            mmio[o] = val
            return
        if o == 0xBF80F410:
            nvm_keys.append(val)
            return
        if 0xBF80FA00 <= o < 0xBF80FD00:
            mmio[o] = val
            return

        base_reg, sub = o & ~0xF, o & 0xF
        prev_ad1 = mmio.get(0xBF809000, 0) if base_reg == 0xBF809000 else 0
        if sub == 0:
            mmio[base_reg] = val
        elif sub == 4:
            mmio[base_reg] = mmio.get(base_reg, 0) & ~val
        elif sub == 8:
            mmio[base_reg] = mmio.get(base_reg, 0) | val
        elif sub == 12:
            mmio[base_reg] = mmio.get(base_reg, 0) ^ val

        if base_reg == 0xBF800C10:
            tmr4_ticks = val

        if base_reg == 0xBF803020:
            if val > 0:
                last_tx_x, last_tx_y = decode_active_mux()
                last_tx_fi = decode_pr2_idx()
                cur_burst_cycles = 1
                tx_events += 1
            else:
                last_tx_cycles = cur_burst_cycles
                cur_burst_cycles = 0

        if o == 0xBF881034 and (val & (1 << 9)):
            if cur_burst_cycles > 0:
                cur_burst_cycles += 1
                assert cur_burst_cycles <= 50, f"SAFETY VIOLATION: TX burst exceeded 50 cycles ({cur_burst_cycles})!"

        if base_reg == 0xBF809000:
            ad1 = mmio.get(0xBF809000, 0)
            if (prev_ad1 & 2) != 0 and (ad1 & 0x8000) != 0 and (ad1 & 2) == 0:
                assert mmio.get(0xBF803020, 0) == 0, "SAFETY VIOLATION: ADC sampled while OC1RS != 0!"
                assert (mmio.get(0xBF886330, 0) & 0x0300) == 0, "AFE RD8/RD9 still clamped high during RX!"
                assert (mmio.get(0xBF886130, 0) & 0x0080) == 0, "AFE RB7 still high during RX!"
                assert mmio.get(0xBF809020, 0) == 0x0701, "AD1CON3 changed from safe 0x0701!"
                assert mmio.get(0xBF809040, 0) == 0x00170000, "AD1CHS not AN23!"
                assert (mmio.get(0xBF886330, 0) & 0x0800) == 0x0800, "RD11 not high (0x0800)!"
                assert (mmio.get(0xBF886310, 0) & 0x0080) == 0x0080, "RD7 not input!"
                mmio[0xBF809070] = compute_adc_sample()
                mmio[0xBF809000] = ad1 | 1

        if o == 0xBF80F408 and (val & 0x8000):
            if nvm_keys[-2:] == [0xAA996655, 0x556699AA]:
                op = mmio.get(0xBF80F400, 0) & 0xF
                if mmio.get(0xBF80F420, 0) == 0x1D01E000:
                    if op == 4:
                        dfu_page[:] = b"\xFF" * 0x1000
                    elif op == 1:
                        struct.pack_into("<I", dfu_page, 0, mmio.get(0xBF80F430, 0))
            mmio[0xBF80F400] &= ~0x8000

    def rd8(va: int) -> int:
        k, o = trans(va)
        if k == "flash":
            return flat[o]
        if k == "ram":
            return ram[o]
        if k == "dfu":
            return dfu_page[o]
        return (rd32(va & ~3) >> ((va & 3) * 8)) & 0xFF

    def wr8(va: int, val: int) -> None:
        k, o = trans(va)
        assert k == "ram", f"Bad write8 0x{va:08X}"
        ram[o] = val & 0xFF

    def sx16(x: int) -> int:
        return x - 0x10000 if x & 0x8000 else x

    def s32(x: int) -> int:
        return x - 0x100000000 if x & 0x80000000 else x

    regs = [0] * 32
    regs[29], regs[31] = 0xA0003FC0, 0x9D0026B0
    lo = hi = 0
    cp0 = {(12, 0): 0x00400001}
    pc, next_pc = 0xBD007000, None

    def step_cpu(max_steps: int) -> str:
        nonlocal pc, next_pc, lo, hi, boot_jump, insn_count
        for _ in range(max_steps):
            if pc == 0xBFC00000:
                boot_jump = pc
                return "BOOT"
            insn = struct.unpack_from("<I", flat, trans(pc)[1])[0]
            insn_count += 1
            op = (insn >> 26) & 0x3F
            rs, rt, rd, sa, fn = (insn >> 21) & 31, (insn >> 16) & 31, (insn >> 11) & 31, (insn >> 6) & 31, insn & 0x3F
            imm = insn & 0xFFFF
            simm = sx16(imm)
            fall_pc = (pc + 4) & 0xFFFFFFFF
            bt = None

            if op == 0:
                if insn in (0, 0x000000C0):
                    pass
                elif fn == 0x00: regs[rd] = (regs[rt] << sa) & 0xFFFFFFFF
                elif fn == 0x02: regs[rd] = (regs[rt] >> sa) & 0xFFFFFFFF
                elif fn == 0x03: regs[rd] = (s32(regs[rt]) >> sa) & 0xFFFFFFFF
                elif fn == 0x04: regs[rd] = (regs[rt] << (regs[rs] & 31)) & 0xFFFFFFFF
                elif fn == 0x06: regs[rd] = (regs[rt] >> (regs[rs] & 31)) & 0xFFFFFFFF
                elif fn == 0x07: regs[rd] = (s32(regs[rt]) >> (regs[rs] & 31)) & 0xFFFFFFFF
                elif fn == 0x08: bt = regs[rs]
                elif fn == 0x09: regs[rd] = (pc + 8) & 0xFFFFFFFF; bt = regs[rs]
                elif fn == 0x0A:
                    if regs[rt] == 0: regs[rd] = regs[rs]
                elif fn == 0x0B:
                    if regs[rt] != 0: regs[rd] = regs[rs]
                elif fn == 0x10: regs[rd] = hi
                elif fn == 0x11: hi = regs[rs]
                elif fn == 0x12: regs[rd] = lo
                elif fn == 0x13: lo = regs[rs]
                elif fn == 0x18: p = s32(regs[rs]) * s32(regs[rt]); lo, hi = p & 0xFFFFFFFF, (p >> 32) & 0xFFFFFFFF
                elif fn == 0x19: p = regs[rs] * regs[rt]; lo, hi = p & 0xFFFFFFFF, (p >> 32) & 0xFFFFFFFF
                elif fn == 0x1A and s32(regs[rt]):
                    q = int(s32(regs[rs]) / s32(regs[rt]))
                    lo, hi = q & 0xFFFFFFFF, (s32(regs[rs]) - q * s32(regs[rt])) & 0xFFFFFFFF
                elif fn == 0x1B and regs[rt]:
                    lo, hi = (regs[rs] // regs[rt]) & 0xFFFFFFFF, (regs[rs] % regs[rt]) & 0xFFFFFFFF
                elif fn == 0x21: regs[rd] = (regs[rs] + regs[rt]) & 0xFFFFFFFF
                elif fn == 0x23: regs[rd] = (regs[rs] - regs[rt]) & 0xFFFFFFFF
                elif fn == 0x24: regs[rd] = regs[rs] & regs[rt]
                elif fn == 0x25: regs[rd] = regs[rs] | regs[rt]
                elif fn == 0x26: regs[rd] = regs[rs] ^ regs[rt]
                elif fn == 0x27: regs[rd] = (~(regs[rs] | regs[rt])) & 0xFFFFFFFF
                elif fn == 0x2A: regs[rd] = 1 if s32(regs[rs]) < s32(regs[rt]) else 0
                elif fn == 0x2B: regs[rd] = 1 if regs[rs] < regs[rt] else 0
                else: raise RuntimeError(f"Unimplemented fn=0x{fn:x} at 0x{pc:08X}")
            elif op == 0x01:
                s = s32(regs[rs])
                if (rt == 0 and s < 0) or (rt == 1 and s >= 0):
                    bt = (fall_pc + (simm << 2)) & 0xFFFFFFFF
            elif op == 0x02: bt = (fall_pc & 0xF0000000) | ((insn & 0x03FFFFFF) << 2)
            elif op == 0x03: regs[31] = (pc + 8) & 0xFFFFFFFF; bt = (fall_pc & 0xF0000000) | ((insn & 0x03FFFFFF) << 2)
            elif op == 0x04 and regs[rs] == regs[rt]: bt = (fall_pc + (simm << 2)) & 0xFFFFFFFF
            elif op == 0x05 and regs[rs] != regs[rt]: bt = (fall_pc + (simm << 2)) & 0xFFFFFFFF
            elif op == 0x06 and s32(regs[rs]) <= 0: bt = (fall_pc + (simm << 2)) & 0xFFFFFFFF
            elif op == 0x07 and s32(regs[rs]) > 0: bt = (fall_pc + (simm << 2)) & 0xFFFFFFFF
            elif op in (0x04, 0x05, 0x06, 0x07): pass
            elif op == 0x09: regs[rt] = (regs[rs] + simm) & 0xFFFFFFFF
            elif op == 0x0A: regs[rt] = 1 if s32(regs[rs]) < simm else 0
            elif op == 0x0B: regs[rt] = 1 if regs[rs] < (simm & 0xFFFFFFFF) else 0
            elif op == 0x0C: regs[rt] = regs[rs] & imm
            elif op == 0x0D: regs[rt] = regs[rs] | imm
            elif op == 0x0E: regs[rt] = regs[rs] ^ imm
            elif op == 0x0F: regs[rt] = (imm << 16) & 0xFFFFFFFF
            elif op == 0x10:
                sel = insn & 7
                if rs == 0: regs[rt] = cp0.get((rd, sel), 0)
                elif rs == 4: cp0[(rd, sel)] = regs[rt]
                elif rs == 0x0B and rd == 0x0C and fn in (0, 0x20):
                    old = cp0.get((12, 0), 0); regs[rt] = old
                    cp0[(12, 0)] = (old & ~1) if fn == 0 else (old | 1)
            elif op == 0x1C and fn == 2: regs[rd] = (s32(regs[rs]) * s32(regs[rt])) & 0xFFFFFFFF
            elif op == 0x1C and fn == 0x20:
                v = regs[rs] & 0xFFFFFFFF
                regs[rd] = 32 if v == 0 else (32 - v.bit_length())
            elif op == 0x1C and fn == 0x21:
                v = (~regs[rs]) & 0xFFFFFFFF
                regs[rd] = 32 if v == 0 else (32 - v.bit_length())
            elif op == 0x1F:
                if fn == 0: regs[rt] = (regs[rs] >> sa) & ((1 << (rd + 1)) - 1)
                elif fn == 4:
                    m = ((1 << (rd - sa + 1)) - 1) << sa
                    regs[rt] = (regs[rt] & ~m) | ((regs[rs] << sa) & m)
                elif fn == 0x20 and sa == 0x10:
                    b = regs[rt] & 0xFF; regs[rd] = (b - 256 if b & 0x80 else b) & 0xFFFFFFFF
                elif fn == 0x20 and sa == 0x18:
                    h = regs[rt] & 0xFFFF; regs[rd] = (h - 65536 if h & 0x8000 else h) & 0xFFFFFFFF
                else: raise RuntimeError(f"Unimplemented op=0x1F fn=0x{fn:x} sa=0x{sa:x} at 0x{pc:08X}")
            elif op == 0x20:
                b = rd8((regs[rs] + simm) & 0xFFFFFFFF); regs[rt] = (b - 256 if b & 0x80 else b) & 0xFFFFFFFF
            elif op == 0x21:
                va = (regs[rs] + simm) & 0xFFFFFFFF; h = rd8(va) | (rd8(va + 1) << 8)
                regs[rt] = (h - 65536 if h & 0x8000 else h) & 0xFFFFFFFF
            elif op == 0x22:
                va = (regs[rs] + simm) & 0xFFFFFFFF; shift = (va & 3) * 8; w = rd32(va & ~3)
                regs[rt] = (regs[rt] & ((1 << (24 - shift)) - 1)) | ((w << (24 - shift)) & 0xFFFFFFFF)
            elif op == 0x23: regs[rt] = rd32((regs[rs] + simm) & 0xFFFFFFFF)
            elif op == 0x24: regs[rt] = rd8((regs[rs] + simm) & 0xFFFFFFFF)
            elif op == 0x25:
                va = (regs[rs] + simm) & 0xFFFFFFFF; regs[rt] = rd8(va) | (rd8(va + 1) << 8)
            elif op == 0x26:
                va = (regs[rs] + simm) & 0xFFFFFFFF; shift = (va & 3) * 8; w = rd32(va & ~3)
                keep = (0xFFFFFFFF << (32 - shift)) if shift else 0
                regs[rt] = (regs[rt] & (keep & 0xFFFFFFFF)) | (w >> shift)
            elif op == 0x28: wr8((regs[rs] + simm) & 0xFFFFFFFF, regs[rt])
            elif op == 0x29:
                va = (regs[rs] + simm) & 0xFFFFFFFF; wr8(va, regs[rt] & 0xFF); wr8(va + 1, (regs[rt] >> 8) & 0xFF)
            elif op == 0x2A:
                va = (regs[rs] + simm) & 0xFFFFFFFF; n = va & 3
                for i in range(n + 1): wr8((va & ~3) + i, (regs[rt] >> (24 - (n - i) * 8)) & 0xFF)
            elif op == 0x2B: wr32((regs[rs] + simm) & 0xFFFFFFFF, regs[rt])
            elif op == 0x2E:
                va = (regs[rs] + simm) & 0xFFFFFFFF; n = va & 3
                for i in range(4 - n): wr8(va + i, (regs[rt] >> (i * 8)) & 0xFF)
            else:
                raise RuntimeError(f"Unimplemented op=0x{op:02x} at 0x{pc:08X}")
            regs[0] = 0
            if next_pc is not None:
                pc, next_pc = next_pc, bt
            else:
                pc = fall_pc
                if bt is not None:
                    next_pc = bt
        return "OK"

    step_cpu(900000)
    assert attached
    assert (mmio[0xBF809000] & ~1) == 0xA000 and mmio[0xBF809020] == 0x0701 and mmio[0xBF809040] == 0x00170000
    assert mmio[0xBF809800] == 0x8020 and mmio[0xBF80A020] == 0x4051
    assert (mmio[0xBF80FB58] & 0xF) == 0xC and mmio[0xBF803000] == 0x8006
    assert mmio[0xBF800C20] == 59999, f"Expected PR4 = 59999, got {mmio.get(0xBF800C20)}"
    assert (mmio[0xBF886400] == 0x40) and (mmio[0xBF886450] == 0x3F) and (mmio[0xBF886550] == 0x03)
    assert (mmio[0xBF886530] & 0x8) == 0, "RF3 active-low AFE power not enabled!"
    assert mmio[0xBF803020] == 0, "OC1RS non-zero while idle!"
    print("  [1/5] Boot, AFE/ADC1(0x0701)/PR4(59999)/CVRCON/CM3CON/OC1/RPB5R/CNPU init & safety PASSED!")

    def bdt(idx: int):
        return struct.unpack_from("<2I", ram, 0x800 + idx * 8)

    mmio[0xBF885200] = 0x01
    step_cpu(2000)
    assert mmio[0xBF885300] == 0x0D

    def prep_setup(bm, br, wv, wi, wl):
        odd = hw_out_ppbi[0]
        idx = (0 << 2) | (0 << 1) | odd
        st0, paddr0 = bdt(idx)
        assert (st0 & 0x80) != 0
        ram[paddr0 : paddr0 + 8] = struct.pack("<BBHHH", bm, br, wv, wi, wl)
        struct.pack_into("<I", ram, 0x800 + idx * 8, (8 << 16) | (0x0D << 2))
        mmio[0xBF885250] |= 0x20
        mmio[0xBF885240] = (0 << 4) | (0 << 3) | (odd << 2)
        hw_out_ppbi[0] ^= 1
        mmio[0xBF885200] |= 0x08

    def host_ep0_in():
        odd = hw_in_ppbi[0]
        idx = (0 << 2) | (1 << 1) | odd
        st_in, pa_in = bdt(idx)
        assert (st_in & 0x80) != 0 and (st_in & 0x04) == 0
        cnt = (st_in >> 16) & 0x3FF
        data = bytes(ram[pa_in : pa_in + cnt])
        struct.pack_into("<I", ram, 0x800 + idx * 8, st_in & ~0x80)
        mmio[0xBF885240] = (0 << 4) | (1 << 3) | (odd << 2)
        hw_in_ppbi[0] ^= 1
        mmio[0xBF885200] |= 0x08
        step_cpu(2500)
        return data

    def host_ep0_out_zlp():
        odd = hw_out_ppbi[0]
        idx = (0 << 2) | (0 << 1) | odd
        assert (bdt(idx)[0] & 0x80) != 0
        struct.pack_into("<I", ram, 0x800 + idx * 8, 0x04)
        mmio[0xBF885240] = (0 << 4) | (0 << 3) | (odd << 2)
        hw_out_ppbi[0] ^= 1
        mmio[0xBF885200] |= 0x08
        step_cpu(1500)

    def poll_ep3_in(max_loops=40):
        for _ in range(max_loops):
            odd = hw_in_ppbi[3]
            idx = (3 << 2) | (1 << 1) | odd
            st, pa = bdt(idx)
            if st & 0x80:
                cnt = (st >> 16) & 0x3FF
                pkt = bytes(ram[pa : pa + cnt])
                struct.pack_into("<I", ram, 0x800 + idx * 8, st & ~0x80)
                mmio[0xBF885240] = (3 << 4) | (1 << 3) | (odd << 2)
                hw_in_ppbi[3] ^= 1
                mmio[0xBF885200] |= 0x08
                step_cpu(5000)
                return pkt
            step_cpu(20000)
        return None

    prep_setup(0x80, 0x06, 0x0100, 0, 18); step_cpu(2000)
    assert host_ep0_in()[8:12] == bytes.fromhex("BD282809")
    host_ep0_out_zlp()
    prep_setup(0x00, 0x05, 0x0003, 0, 0); step_cpu(2000)
    assert host_ep0_in() == b"" and mmio[0xBF885260] == 3
    prep_setup(0x00, 0x09, 0x0001, 0, 0); step_cpu(2000)
    assert host_ep0_in() == b""

    assert poll_ep3_in(6) is None, "Spurious pen report while out of range!"
    print("  [2/5] USB enumeration + silent idle (no phantom pen reports) PASSED!")

    sim_state.update({"in_range": True, "coil_x": 16.3, "coil_y": 11.7, "freq_idx": 15.4})
    pkt = poll_ep3_in(120)
    assert pkt is not None and len(pkt) == 12 and pkt[0] == 0x02 and pkt[1] == 0xA0
    for _ in range(4):
        pkt = poll_ep3_in(40)
    x, y, p = struct.unpack_from("<HHH", pkt, 2)
    tx, ty = struct.unpack_from("<bb", pkt, 8)
    print(f"  [3/5] Hover lock: status=0x{pkt[1]:02X} X={x} Y={y} P={p} tilt=({tx},{ty}) tx_events={tx_events}")
    assert pkt[1] == 0xA0 and p == 0 and 0 <= tx <= 127 and 0 <= ty <= 127 and pkt[10] == 0 and pkt[11] == 0
    assert 18000 <= x <= 19300 and 9700 <= y <= 11000

    sim_state.update({"coil_x": 16.6, "coil_y": 12.1, "freq_idx": 17.47})
    for _ in range(6):
        pkt = poll_ep3_in(40)
    x2, y2, p2 = struct.unpack_from("<HHH", pkt, 2)
    print(f"        Move/Press: status=0x{pkt[1]:02X} X={x2} Y={y2} P={p2}")
    assert pkt[1] == 0xA0 and p2 == 0 and x2 < x and y2 < y

    sim_state.update({"freq_idx": 4.5})
    for _ in range(12):
        pkt = poll_ep3_in(50)
    x3, y3, p3 = struct.unpack_from("<HHH", pkt, 2)
    print(f"        Retrack 1 : status=0x{pkt[1]:02X} X={x3} Y={y3} P={p3}")
    assert pkt[1] == 0xA0 and p3 == 0 and abs(x3 - x2) < 400 and abs(y3 - y2) < 400

    sim_state.update({"coil_x": 3.0, "coil_y": 2.0, "freq_idx": 10.1})
    for _ in range(12):
        pkt = poll_ep3_in(50)
    x4, y4, p4 = struct.unpack_from("<HHH", pkt, 2)
    print(f"        Edge Retrk: status=0x{pkt[1]:02X} X={x4} Y={y4} P={p4}")
    assert pkt[1] == 0xA0 and p4 == 0 and x4 > x2 and y4 > y2

    sim_state["keys_mask"] = 0x04
    key_pkt = None
    for _ in range(12):
        r = poll_ep3_in(30)
        if r and r[1] == 0xF0:
            key_pkt = r
            break
    assert key_pkt is not None and key_pkt[2] == 0x04
    print(f"  [4/5] ExpressKey K3: {key_pkt.hex(' ')}")

    sim_state["in_range"] = False
    sim_state["keys_mask"] = 0x00
    leave_pkt = None
    for _ in range(20):
        r = poll_ep3_in(30)
        if r and r[1] == 0xC0:
            leave_pkt = r
            break
    assert leave_pkt is not None
    print(f"        Leave OOR  : {leave_pkt.hex(' ')}")

    prep_setup(0x80, 0x06, 0x03C8, 0, 4)
    res = step_cpu(50000)
    magic, = struct.unpack_from("<I", dfu_page, 0)
    assert res == "BOOT" and magic == 0x1212
    assert mmio[0xBF803020] == 0
    print("  [5/5] DFU reboot recovery (0x03C8 -> 0x1D01E000=0x1212 -> 0xBFC00000) PASSED!")


def main() -> None:
    ap = argparse.ArgumentParser(description="Run full 5-stage MIPS32/USB/EMR emulation check on mini7-fw.")
    ap.add_argument(
        "--elf",
        type=Path,
        default=Path("target/mipsel-unknown-none/release/mini7-fw"),
        help="Path to compiled ELF binary",
    )
    args = ap.parse_args()
    flat, _ = extract_and_verify(args.elf, None, None)
    run_emulator_suite(flat)


if __name__ == "__main__":
    main()
