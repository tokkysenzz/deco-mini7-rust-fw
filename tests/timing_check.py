"""Check USB event order and quiet time before the priming burst in the MIPS model."""
import sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from simulate import Board
from edge_model import MovingBoard


def check_events():
    class Fixture:
        usb_ready=True
        tsof=0
        next_in=None
        def __init__(self,phase):
            self.events=[]
            self.phase=phase
        def in_token(self):
            self.events.append(('IN',self.next_in))
            self.next_in=None
        def sof_event(self):
            self.tsof+=60000
            self.events.append(('SOF',self.tsof))
            self.next_in=self.tsof+self.phase
    for phase in (0,1,100,30000,59980,59999):
        for tick in (59999,60000,60030,120000,120012,180001,240000):
            f=Fixture(phase)
            Board.usb_events(f,tick)
            Board.usb_events(f,tick)
            want=[(e,t) for sof in range(60000,tick+1,60000)
                  for e,t in [('SOF',sof),('IN',sof+phase)] if t<=tick]
            assert f.events==want,(phase,tick,f.events,want)
    print('PASS 42 USB model boundary cases, including IN at tick 59999 before another SOF')


def main():
    if not __debug__: raise RuntimeError('Assertions must be enabled')
    check_events()
    elf=ROOT/'target/mipsel-unknown-none/release/mini7-fw'
    count=0
    for cpi in [1.5,2,3]:
        for fi in range(14,20):
            b=MovingBoard(elf,anchor=(31,2),mode='switch',freq=fi,cpi=cpi,phase=0)
            b.measure()
            start=b.tsof-b.sof*60000
            # Initial acquisition runs freely. Only examine locked motion.
            bursts=b.bursts[1:39]
            assert len(bursts)==38 and all(len(row)==11 for row in bursts)
            offset=[(row[0]-start)%60000 for row in bursts]
            guard={14:600,15:900}.get(fi,1200)
            assert min(offset)>=guard,(fi,cpi,offset)
            assert max(offset)<6000,(fi,cpi,offset)
            frames=[(row[0]-start)//60000 for row in bursts]
            assert all(y-x==1 for x,y in zip(frames,frames[1:]))
            assert all(a[-1]<b[0] for a,b in zip(bursts,bursts[1:]))
            print('PASS',cpi,'ticks/instruction, fi',fi,'guard',guard,'first burst min/max',
                  min(offset),max(offset),flush=True)
            count+=len(bursts)
    print('PASS checked',count,'locked 11-burst scans')


if __name__=='__main__':
    main()
