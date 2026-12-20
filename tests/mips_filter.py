"""Verify the actual linked MIPS coordinate routine against Rust host output.

This is a deterministic function test in Unicorn with conventional o32 argument
and return registers for this specific build. It never opens a tablet.
"""
from pathlib import Path
import argparse
import sys
import tempfile

import numpy as np
from unicorn import mips_const as mc

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from benchmark import build_replay, replay, noise
from simulate import Board

def test_data():
    rng = np.random.default_rng(977)
    cases = []
    for pos in [[0,0],[35560,0],[0,22219],[35560,22219],[14120,10510]]:
        a = np.broadcast_to(pos,(960,2)).copy()
        a[300:510] += np.where(np.array(pos)>16000,-8,8)
        a[510:750] += np.where(np.array(pos)>16000,-16,16)
        cases.append(a.clip([0,0],[35560,22219]))
    for kind in ['quiet','nominal','strong','correlated','tone','slow tone']:
        a = noise(4000,kind,9805)
        t = np.arange(len(a))
        theta = t*.024
        radius = np.select([t<700,t<1700,t<1800,t<3500],[0.,16.,3.,1150.],0.)
        x = a+np.stack([np.cos(theta),np.sin(theta)],axis=1)*radius[:,None]
        cases.append(np.round(x+[14000,11100]))
    cases.append(np.tile([[0,22219],[35560,0],[35560,22219],[0,0]],(256,1)))
    cases.append(rng.integers([0,0],[35561,22220],size=(12000,2)))
    return np.vstack([np.vstack((a,[65535,65535])) for a in cases]).astype(np.uint16)

def verify(image, raw):
    board = Board(image,cpi=1)
    if not board.filter_pc:
        raise RuntimeError('No linked CoordFilter::filter in ELF')
    cpu = board.cpu
    stop = 0x9d01dff0
    with tempfile.TemporaryDirectory(prefix='mini7-target-') as tmp:
        host = replay(build_replay(tmp),raw)[:,1].astype(int)
    instructions = []
    resets = 0
    # Fresh zero storage has initialized=false. The first call seeds all fields.
    cpu.mem_write(0x1000,bytes(512))
    for k,(x,y) in enumerate(raw):
        if x==y==65535:
            cpu.mem_write(0x1000,bytes(512))
            resets += 1
            continue
        cpu.reg_write(mc.UC_MIPS_REG_SP,0xa0003f00)
        cpu.reg_write(mc.UC_MIPS_REG_A0,0xa0001000)
        cpu.reg_write(mc.UC_MIPS_REG_A1,int(x))
        cpu.reg_write(mc.UC_MIPS_REG_A2,int(y))
        cpu.reg_write(mc.UC_MIPS_REG_RA,stop)
        before = board.clock
        cpu.emu_start(board.filter_pc,stop,count=4000)
        if cpu.reg_read(mc.UC_MIPS_REG_PC)!=stop or cpu.reg_read(mc.UC_MIPS_REG_SP)!=0xa0003f00:
            raise RuntimeError(f'Bad return after #{k}')
        result = cpu.reg_read(mc.UC_MIPS_REG_V0),cpu.reg_read(mc.UC_MIPS_REG_V1)
        if tuple(host[k]) != result:
            raise AssertionError(f'XY mismatch at #{k}, {x} {y}. Host {host[k]} MIPS {result}')
        instructions.append(int(board.clock-before))
    if board.nvm_writes or board.adc_reads:
        raise RuntimeError('Unexpected peripheral access')
    print(f'PASS MIPS vs host, {len(instructions)} identical XY, {resets} segment ends')
    print('Model block instruction counts (min, p50, max)',min(instructions),
          int(np.median(instructions)),max(instructions))

if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--elf',type=Path,default=ROOT/'target/mipsel-unknown-none/release/mini7-fw')
    verify(parser.parse_args().elf,test_data())
