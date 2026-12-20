"""Characterize host timing at the EP3 enqueue boundary, separate from the
strict, fixed edge_model matrix. Compare every MIPS filter return to the
sequence the simulated host actually received, excluding two exit repeats.

3 ticks per instruction and host phases are stress parameters, not hardware
timestamps. An interval spanning two SOFs is always printed. The program fails
if coordinates are missing, changed, duplicated or reordered in the stream,
or if a gap spans more than two SOFs. --strict also fails for a single 2-SOF
interval. --v36 requires the ELF for v36. No device I/O.
"""
import argparse
from collections import Counter
from pathlib import Path
import struct
from edge_model import MovingBoard, mc


class Instrumented(MovingBoard):
    def __init__(self,*args,**kw):
        self.return_pc = None
        self.xy = []
        super().__init__(*args,**kw)

    def block(self,cpu,pc,size,user):
        super().block(cpu,pc,size,user)
        if pc == self.filter_pc:
            assert self.return_pc is None
            self.return_pc = cpu.reg_read(mc.UC_MIPS_REG_RA)
        elif pc == self.return_pc:
            self.return_pc = None
            self.xy.append((cpu.reg_read(mc.UC_MIPS_REG_V0),cpu.reg_read(mc.UC_MIPS_REG_V1)))

    def check(self):
        self.cpu.emu_start(self.entry,0xbfc00000,count=18_000_000)
        assert self.cpu.reg_read(mc.UC_MIPS_REG_PC)==0xbfc00000
        assert self.read(0x1d01e000)==0x1212 and [x[1] for x in self.nvm_writes]==[4,1]
        assert self.usb_ready and self.reg(0x9020)==0x701
        assert self.host_reports[-1][1][1]==0xc0 and 40<=len(self.pen)<=44
        assert len(self.xy)==len(self.filter_times) and self.return_pc is None
        for _,pkt in self.pen:
            assert pkt[:2]==b'\x02\xa0' and pkt[6:8]==pkt[10:]==bytes(2)
            if self.mode=='normal':
                assert pkt[8:10]==bytes(2)
        assert self.pen[-1][1]==self.pen[-2][1]==self.pen[-3][1]
        seen = [struct.unpack_from('<HH',p,2) for _,p in self.pen[:-2]]
        gaps = [(i,b[0]-a[0]) for i,(a,b) in enumerate(zip(self.pen,self.pen[1:])) if b[0]!=a[0]+1]
        if self.mode=='paired':
            assert all(p[8:10]!=bytes(2) for _,p in self.pen[8:-2])
        # Do not infer sensor loss from the host time grid or a 2-bit counter.
        # Compare ordered XY lists for this entire proximity event.
        return gaps,seen


def main():
    if not __debug__:
        raise RuntimeError('Assertions must be enabled')
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--elf',type=Path,default=Path(__file__).resolve().parents[1]/'target/mipsel-unknown-none/release/mini7-fw')
    parser.add_argument('--v36',action='store_true',help='verify a reference v36 ELF supplied with --elf')
    parser.add_argument('--strict',action='store_true')
    parser.add_argument('--phase',type=int,action='append',choices=range(60000),metavar='TICKS')
    parser.add_argument('--mode',choices=('normal','paired','both'),default='both')
    a=parser.parse_args()
    modes=('normal','paired') if a.mode=='both' else [a.mode]
    phases=a.phase or [0,4000,30000,55000,*range(56500,60000,100),59999]
    print('MIPS model only. Release',36 if a.v36 else 37,'clock 3 ticks/instruction, 60000 ticks/SOF, fi=14.')
    failed=0
    for mode in modes:
        stats=Counter()
        for phase in phases:
            b=Instrumented(a.elf,anchor=(2,20),mode=mode,cpi=3,freq=14,phase=phase)
            if a.v36:
                b.expected_tag='26-12-18_mini7-v36'
            gaps,seen=b.check()
            matches=b.xy==seen
            error=not matches or any(width!=2 for _,width in gaps)
            stats.update(runs=1,returns=len(b.xy),received=len(seen),different=int(not matches),
                         onset=sum(i==0 for i,width in gaps),later=sum(i>0 for i,width in gaps),
                         intervals=len(b.pen)-1,uniform=int(not gaps))
            print(mode,phase,'returns/seen',len(b.xy),len(seen),'match',matches,'gaps (index, SOFs)',gaps,flush=True)
            failed+=int(error or (a.strict and bool(gaps)))
        print('TOTAL',mode,dict(stats),flush=True)
    return int(bool(failed))


if __name__=='__main__':
    raise SystemExit(main())
