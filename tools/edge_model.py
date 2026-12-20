"""Additional MIPS tests. Model host polling near SOF, tablet edges and sharp turns.

All peripheral responses, including the final exit to the simulated loader,
are confined to a Unicorn instance. This module has no physical device I/O.
"""
import argparse
import math
from pathlib import Path
import traceback
from simulate import Board, X, Y, trace, mc

class MovingBoard(Board):
    def __init__(self, path, *, anchor, mode, **kwargs):
        super().__init__(path,**kwargs)
        self.anchor=anchor
        self.mode=mode

    def on_report(self,pkt):
        if self.mode=='switch' or pkt[1]!=0xa0:
            return super().on_report(pkt)
        self.pen.append((self.sof,pkt))
        n=len(self.pen)
        if self.mode=='paired' and n==5:
            self.cmd.append((3,trace(2)))
        assert n<70

    def sample(self):
        if not self.usb_ready or len(self.pen)>=40:
            return 8
        xc=X.get((self.reg(0x86130)>>8)&255)
        yc=Y.get(self.reg(0x86330)&63)
        assert bool(xc)^bool(yc)
        n=max(0,len(self.frame_times)-1)
        # Angled triangular motion, one hard stop then a direction change.
        u,v=self.anchor
        f=min(n,15)-min(15,max(0,n-21))
        x=u+.037*f
        y=v-.023*f
        dist=(xc-x if xc else yc-y)
        fi=133-self.reg(0x820)
        return 8+round(260*math.exp(-.60*dist*dist)/(1+.18*(fi-self.freq)**2))

    def measure(self):
        self.cpu.emu_start(self.entry,0xbfc00000,count=18_000_000)
        assert self.cpu.reg_read(mc.UC_MIPS_REG_PC)==0xbfc00000
        assert self.read(0x1d01e000)==0x1212 and [x[1] for x in self.nvm_writes]==[4,1]
        assert self.usb_ready and self.reg(0x9020)==0x701
        assert self.host_reports[-1][1][1]==0xc0 and 40<=len(self.pen)<=44
        assert all(pkt[:2]==b'\x02\xa0' and pkt[6:8]==pkt[10:]==bytes(2) for _,pkt in self.pen)
        assert all(int.from_bytes(pkt[2:4],'little')<=35560 and int.from_bytes(pkt[4:6],'little')<=22219 for _,pkt in self.pen)
        assert len({p[2:6] for _,p in self.pen})>=8
        if self.mode=='normal':
            assert all(p[8:10]==bytes(2) for _,p in self.pen)
        else:
            paired=self.pen[19:24] if self.mode=='switch' else self.pen[8:-2]
            assert all(p[8:10]!=bytes(2) for _,p in paired)
            slots=[(p[8]>>6)+2*(p[9]>>6) for _,p in paired]
            assert all((b-a)%4==1 for a,b in zip(slots,slots[1:])),slots
        assert self.pen[-1][1]==self.pen[-2][1]==self.pen[-3][1]
        assert self.host_reports[-1][0]-self.pen[-3][0]==3
        gaps=[(i,a[0],b[0]) for i,(a,b) in enumerate(zip(self.pen,self.pen[1:])) if b[0]!=a[0]+1]
        assert not gaps, gaps
        assert len(self.pen)-len(self.filter_times)==2, (len(self.pen),len(self.filter_times))
        times=[int(t-max(j for j in self.frame_times if j<=t)) for t,sof,n in self.arm_times if 5<=n<=38]
        assert len(times)>=32
        assert max(times)<60000
        return max(times)

def checks():
    for anchor in [(2,2),(31,20),(16.4,11.3)]:
        for mode in ['normal','paired','switch']:
            yield dict(anchor=anchor,mode=mode,cpi=3,freq=14,phase=0)
    for phase in [90,300,600,900,1200,1800,4300,8000,16000,32000,52000,58500]:
        yield dict(anchor=(2,20),mode='paired',cpi=3,freq=14,phase=phase)
    for freq in range(15,20):
        yield dict(anchor=(31,2),mode='switch',cpi=3,freq=freq,phase=0)

def main():
    if not __debug__:
        raise RuntimeError('Assertions must be enabled')
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--elf',type=Path,default=Path(__file__).resolve().parents[1]/'target/mipsel-unknown-none/release/mini7-fw')
    p.add_argument('--case',type=int,action='append')
    a=p.parse_args()
    passed=failed=0
    for i,opts in enumerate(checks()):
        if a.case and i not in a.case:continue
        b=MovingBoard(a.elf,**opts)
        try:
            t=b.measure()
        except Exception:
            failed+=1
            print('FAIL',i,opts,len(b.pen),len(b.filter_times),flush=True)
            traceback.print_exc()
        else:
            passed+=1
            print('PASS',i,opts,'max scan through EP3 enqueue (model ticks)',t,flush=True)
    print('Moving MIPS cases passed',passed,'failed',failed)
    return int(bool(failed) or not passed)
if __name__=='__main__':
    raise SystemExit(main())
