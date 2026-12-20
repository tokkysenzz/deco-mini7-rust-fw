"""Execute linked mini7-fw MIPS code on a mock PIC32 using Unicorn.
This is a functional integration test, not a cycle-accurate silicon model.
No Win32, HID, DFU or physical device access. Requires unicorn and pyelftools.
"""
from pathlib import Path
import math
import struct
import argparse
from unicorn import Uc, UC_ARCH_MIPS, UC_MODE_MIPS32, UC_MODE_LITTLE_ENDIAN
from unicorn import UC_HOOK_BLOCK, UC_MEM_READ
from unicorn import mips_const as mc
from elftools.elf.elffile import ELFFile

FLASH=0x1d000000
APP=FLASH+0x6000
IO=0x1f800000
IR=0x85200
STAT=0x85240
CON=0x85250
ADC=0x9000
BDT=0x800
UOWN=128
TRN=8
def muxes(n,mask):
    return {((mask ^ (8<<(i//8)))|[2,1,0,3,5,7,6,4][i%8]): i+1 for i in range(n)}
X=muxes(33,248)
Y=muxes(21,56)
def setup(bm,req,val,idx,n):
    return struct.pack('<BBHHH',bm,req,val,idx,n)
def trace(mode):
    return b'\x02\xf9M7TRACE\x24'+bytes([mode,0])

class Board:
    expected_tag = '26-12-19_mini7-v37'

    def __init__(self, path, cpi=2., recovery=False, legacy=False, verbose=False,
                 freq=16, fringe=False, phase=0, events=False, reset=False,
                 approach=False, weak_entry=False):
        self.cpu=Uc(UC_ARCH_MIPS, UC_MODE_MIPS32|UC_MODE_LITTLE_ENDIAN)
        self.cpu.ctl_set_cpu_model(mc.UC_CPU_MIPS32_M14K)
        for start,size in [(0,0x4000),(FLASH,0x20000),(0x1fc00000,0x1000)]:
            self.cpu.mem_map(start,size)
        self.sfr={}
        self.cpu.mmio_map(IO,0x90000,self.io_read,None,self.io_write,None)
        self.cpu.mem_write(FLASH,b'\xff'*0x20000)
        self.cpu.mem_write(0,b'\xac'*0x4000)
        with open(path,'rb') as f:
            elf=ELFFile(f)
            self.entry=elf.header.e_entry
            for sec in elf.iter_sections():
                if sec['sh_flags']&2 and sec['sh_type']!='SHT_NOBITS' and sec.data():
                    addr=sec['sh_addr']&0x1fffffff
                    assert APP<=addr and addr+sec.data_size<=FLASH+0x1e000
                    self.cpu.mem_write(addr,sec.data())
            self.sym={s.name:s.entry.st_value for s in elf.get_section_by_name('.symtab').iter_symbols()}
        self.poll_pc=next(a for n,a in self.sym.items() if n.endswith('3usb4poll'))
        self.send_pc=next(a for n,a in self.sym.items() if n.endswith('send_ep3_in'))
        self.send_return=None
        self.frame_pc=next(a for n,a in self.sym.items() if n.endswith('scan_xy_uniform'))
        self.burst_pc=next(a for n,a in self.sym.items() if n.endswith('tx_sample_fast'))
        self.filter_pc=next((a for n,a in self.sym.items() if n.endswith('11CoordFilter6filter')),None)
        self.recovery=recovery
        self.legacy=legacy
        self.verbose=verbose
        self.cpi=cpi
        self.freq=freq
        self.fringe=fringe
        self.phase=phase
        self.approach=approach
        self.weak_entry=weak_entry
        self.n_scans_on_entry=None
        self.events=events
        self.reset=reset
        self.did_reset=False
        self.reset_at=None
        self.stall_at=None
        self.keys=[]
        self.next_in=None
        self.clock=0.
        self.block_pc=self.entry
        self.block_time=0.
        self.last_pc=self.entry
        self.tmr={0x810:0,0xc10:0,0xe10:0}
        self.t2_clear=0
        self.adc_ready=0
        self.adc_reads=0
        self.ir=0
        self.attach=False
        self.usb_ready=False
        self.prepared=False
        self.trnstat=0
        self.plan=[]
        self.pp={}
        self.received={}
        self.cmd=[]
        self.frame_times=[]
        self.filter_times=[]
        self.arm_times=[]
        self.host_reports=[]
        self.pen=[]
        self.bursts=[]
        self.nvm_writes=[]
        self.sof=0
        self.tsof=0.
        self.done=False
        self.boot_mode='normal'
        self.stacks=[]
        self.fault=None
        self.setreg(0x86520,0xfffe if recovery else 0xffff)
        self.setreg(0x86420,0xffdf if recovery else 0xffff)
        self.setreg(0x86530,0)
        self.write(0x1d01e000,0xffffffff)
        self.cpu.hook_add(UC_HOOK_BLOCK,self.block)
        self.plan_enum()

    def write(self,addr,v): self.cpu.mem_write(addr,struct.pack('<I',int(v)&0xffffffff))
    def read(self,addr):return int.from_bytes(self.cpu.mem_read(addr,4),'little')
    def setreg(self,off,v):self.sfr[off]=v&0xffffffff
    def reg(self,off):return self.sfr.get(off,0)
    def io_read(self,cpu,off,size,user):
        self.mmio(cpu,UC_MEM_READ,IO+off,size,0,user)
        return self.reg(off)
    def io_write(self,cpu,off,size,v,user):
        self.mmio(cpu,0,IO+off,size,v,user)
        self.setreg(off,v)

    def plan_enum(self):
        def get(name,desc,n,idx=0,bm=128):
            self.plan.append(('setup',setup(bm,6,desc,idx,n)))
            for i in range((n+63)//64):self.plan.append(('in',name))
            self.plan.append(('status',b''))
        get('device',0x0100,18)
        self.plan += [('setup',setup(0,5,11,0,0)),('in','address')]
        get('config',0x0200,91)
        get('build',0x0305,38,0x409)
        get('info',0x0364,14,0x409)
        self.plan += [('setup',setup(0,9,1,0,0)),('in','configured')]
        for iface,length in enumerate([177,109,36]):
            get('hid%d'%iface,0x2200,length,iface,129)
        self.plan.append(('out',b'\x02\xb0\x04'+bytes(9)))

    def bd(self,ep,tx):
        odd=self.pp.get((ep,tx),0)
        bdt=BDT+(ep*4+int(tx)*2+odd)*8
        return odd,bdt,self.read(bdt),self.read(bdt+4)
    def submit(self,ep,tx,data,pre=False):
        odd,bdt,flag,ptr=self.bd(ep,tx)
        assert flag&UOWN,(ep,tx,self.pp,hex(flag),repr(data))
        assert not flag&4,(ep,'stall',hex(flag))
        assert ptr<0x4000
        n=flag>>16
        if tx:
            d=bytes(self.cpu.mem_read(ptr,n))
        else:
            assert len(data)<=n
            if data:self.cpu.mem_write(ptr,data)
            d=data
        pid=13 if pre else 9 if tx else 1
        self.write(bdt,(len(d)<<16)|(pid<<2))
        self.pp[(ep,tx)]=1-odd
        self.trnstat=(ep<<4)|(int(tx)<<3)|(odd<<2)
        assert not self.ir&TRN
        self.ir|=TRN
        if pre:self.setreg(CON,self.reg(CON)|32)
        return d

    def host(self):
        if not self.attach or (self.ir&(1|TRN)):return
        if not self.usb_ready:
            if self.plan:
                kind,data=self.plan.pop(0)
                if self.verbose:print('enum',kind,data)
                if kind=='in':
                    d=self.submit(0,True,b'')
                    self.received[data]=self.received.get(data,b'')+d
                else:
                    self.submit(3 if kind=='out' else 0,False,data,kind=='setup')
                return
            assert self.reg(0x85260)==11
            assert self.received['device'][8:12]==bytes.fromhex('bd 28 28 09')
            assert len(self.received['config'])==91
            assert self.received['info'][2:6]==bytes.fromhex('e8 8a cb 56')
            assert [len(self.received['hid%d'%i]) for i in range(3)]==[177,109,36]
            assert self.reg(0x85270)==8
            tag=self.received['build'][2:].decode('utf-16le')
            assert tag==('21-08-17_Release01' if self.legacy else self.expected_tag),tag
            self.usb_ready=True
            self.tsof=self.block_time
            if self.verbose: print('enumerated',tag)
        if self.cmd:
            ep,data=self.cmd.pop(0)
            self.submit(ep,False,data,ep==0)
            return
    def sof_event(self):
        # A SOF/in token can arrive in the middle of a scan, even if software
        # hasn't polled the USB peripheral yet. One IN opportunity per ms.
        self.sof+=1
        self.tsof+=60000.
        self.ir|=4
        self.next_in=self.tsof+self.phase
        if self.stall_at is not None:
            dt=self.sof-self.stall_at
            self.setreg(0x86420,0xfffe if 1<=dt<=6 else 0xffff)
            if 1<=dt<=5:
                self.next_in=None
        if self.reset_at is not None and self.sof==self.reset_at:
            # Interrupt tracking while paired trace is active. The new
            # connection must start from a cold filter and plain reports.
            self.ir=1
            self.pp.clear()
            self.received.clear()
            self.cmd.clear()
            self.pen.clear()
            self.frame_times.clear()
            self.filter_times.clear()
            self.arm_times.clear()
            self.next_in=None
            self.usb_ready=False
            self.reset_at=None
            self.did_reset=True
            self.plan_enum()

    def in_token(self):
        self.next_in=None
        if not self.ir&TRN:
            if self.bd(3,True)[2]&UOWN:
                pkt=self.submit(3,True,b'')
                self.host_reports.append((self.sof,pkt))
                if self.verbose:print('in',self.sof, pkt.hex())
                self.on_report(pkt)

    def on_report(self,pkt):
        if pkt[1]==0xb1:
            assert pkt[:3]==b'\x02\xb1\x04'
            if self.recovery:self.request_dfu()
        elif pkt[1]==0xa0:
            assert len(pkt)==12 and pkt[0]==2 and pkt[6:8]==pkt[10:]==b'\0\0'
            self.pen.append((self.sof,pkt))
            n=len(self.pen)
            if n==1:self.n_scans_on_entry=len(self.frame_times)
            if not self.legacy:
                if n==5:self.cmd.append((3,trace(1)))
                if n==16:self.cmd.append((3,trace(2)))
                if self.reset and not self.did_reset and n==23:self.reset_at=self.sof+1
                if n==26:self.cmd.append((3,trace(0)))
                if n==29:self.cmd.append((3,b'\x02\xf9'+bytes(10)))
                if self.events and n==30:self.stall_at=self.sof
            assert n<70, 'missing LEAVE'
        elif pkt[1]==0xf0:
            assert self.events and len(pkt)==12 and pkt[3:]==bytes(9)
            self.keys.append(pkt[2])
        elif pkt[1]==0xc0:
            self.request_dfu()
        else:raise AssertionError(pkt)
    def request_dfu(self):
        # Only inject this transaction into the virtual device.
        self.cmd.append((0,setup(128,6,0x03c8,0x409,20)))

    def sample(self):
        if not self.usb_ready or (len(self.pen)>=36 and not self.fringe):return 8
        xc=X.get((self.reg(0x86130)>>8)&255)
        yc=Y.get(self.reg(0x86330)&63)
        assert bool(xc)^bool(yc), (xc,yc)
        n=len(self.pen)
        d=xc-(17+min(n,25)*.008) if xc else yc-11
        fi=133-self.reg(0x820)
        if n>=36:
            d=xc-17.62 if xc else yc-11
            return 8+round(13*math.exp(-.60*d*d))
        if self.weak_entry and len(self.frame_times)<=4:
            return 8+round(18*math.exp(-.60*d*d)/(1+.18*(fi-self.freq)**2))
        if self.approach:
            # Start on an unusual carrier and move two bins toward the
            # stronger resonance. A second sweep here used to lose 4 SOFs.
            f=13 if n<6 else 15
            return 8+round((70 if n<6 else 280)*math.exp(-.60*d*d)/(1+.18*(fi-f)**2))
        return 8+round(260*math.exp(-.60*d*d)/(1+.18*(fi-self.freq)**2))

    def usb_events(self, now):
        # A basic block can span the last IN poll of one frame and the
        # beginning of the next. Consume the earlier event before replacing
        # next_in. A poll at phase zero belongs to the new frame.
        while self.usb_ready and now >= self.tsof+60000:
            if self.next_in is not None:
                assert self.tsof <= self.next_in < self.tsof+60000
                self.in_token()
            self.sof_event()
        if self.usb_ready and self.next_in is not None and now >= self.next_in:
            self.in_token()

    def block(self,cpu,pc,size,user):
        self.last_pc=pc
        self.block_pc=pc
        self.block_time=self.clock
        self.clock+=size//4*self.cpi
        if pc==self.send_pc:
            self.send_return=cpu.reg_read(mc.UC_MIPS_REG_RA)
        elif pc==self.send_return:
            self.send_return=None
            if cpu.reg_read(mc.UC_MIPS_REG_V0)&1 and self.bd(3,True)[2]&UOWN:
                self.arm_times.append((self.block_time,self.sof,len(self.pen)))
        if self.usb_ready:
            self.usb_events(self.block_time)
        if pc==self.poll_pc:
            if self.attach and self.usb_ready:
                self.stacks.append(cpu.reg_read(mc.UC_MIPS_REG_SP))
            self.host()
        elif pc==self.frame_pc:
            self.frame_times.append(self.block_time)
            self.bursts.append([])
        elif pc==self.burst_pc and self.bursts:
            self.bursts[-1].append(self.block_time)
        elif pc==self.filter_pc:
            self.filter_times.append(self.block_time)

    def mmio(self,cpu,mode,addr,size,value,user):
        off=addr-IO
        pc=cpu.reg_read(mc.UC_MIPS_REG_PC)
        t=int(self.block_time+((pc-self.block_pc)//4)*self.cpi)
        if mode==UC_MEM_READ:
            if off in self.tmr:
                # Fast-forward only long boot waits, outside tracking.
                if off==0xc10 and (not self.adc_reads or (self.reg(0x85210)==0 and self.adc_reads>=2072 and not self.attach)):
                    self.clock+=1703
                self.setreg(off,(t-self.tmr[off])%(1+self.reg(off+16)))
            elif off==0x81030:
                period=self.reg(0x820)+1
                self.setreg(off,512 if (t-self.tmr[0x810])//period>(self.t2_clear-self.tmr[0x810])//period else 0)
            elif off==ADC and t>=self.adc_ready:self.setreg(off,self.reg(off)|1)
            elif off==0x9070:
                self.setreg(off,self.sample())
                self.adc_reads+=1
            elif off==IR:self.setreg(off,self.ir)
            elif off==STAT:self.setreg(off,self.trnstat)
            return
        if off in self.tmr:self.tmr[off]=t-value
        elif off==0x820:
            self.tmr[0x810]=t-(t-self.tmr[0x810])%(self.reg(off)+1)
        elif off==IR:self.ir &= ~value
        elif off==CON:
            if value&2:self.pp.clear()
            if value&1 and not self.attach:
                self.attach=True
                self.ir=1
        elif off==0x81034 and value&512:self.t2_clear=t
        elif off&15 in (4,8,12) and off not in (0xfb58,):
            base=off&~15
            v=self.reg(base)
            if off&15==4:v&=~value
            elif off&15==8:v|=value
            else:v^=value
            if off==ADC+4 and value&2:
                v&=~1
                self.adc_ready=t+48
            if off==0xf408 and value&0x8000:
                self.nvm_writes.append((self.reg(0xf420),v&15,self.reg(0xf430)))
                assert self.reg(0xf420)==FLASH+0x1e000 and (v&15) in (1,4)
                self.write(FLASH+0x1e000,0xffffffff if (v&15)==4 else self.reg(0xf430))
                v&=~0x8000
            self.setreg(base,v)

    def run(self):
        try:
            self.cpu.emu_start(self.entry,0xbfc00000,count=18_000_000)
        except Exception:
            self.status()
            raise
        self.status()
        assert self.cpu.reg_read(mc.UC_MIPS_REG_PC)==0xbfc00000
        assert self.read(FLASH+0x1e000)==0x1212
        assert [x[1] for x in self.nvm_writes]==[4,1]
        assert self.usb_ready and self.host_reports
        if self.recovery:
            assert not self.frame_times and self.adc_reads==0
        else:
            assert self.reg(0x9020)==0x701
            assert self.did_reset==self.reset
            if self.weak_entry: assert self.n_scans_on_entry>=5
            assert self.host_reports[-1][1][1]==0xc0
            assert 36<=len(self.pen)<=40
            assert len(self.pen)>=30
            if not self.legacy:
                assert all(pkt[8:10]==b'\0\0' for _,pkt in self.pen[:5]+self.pen[30:])
                assert any(pkt[8:10]!=b'\0\0' for _,pkt in self.pen[8:15])
                assert all(pkt[8:10]!=b'\0\0' for _,pkt in self.pen[19:25])
                slots=[(p[8]>>6)+2*(p[9]>>6) for _,p in self.pen[19:25]]
                assert all((b-a)%4==1 for a,b in zip(slots,slots[1:])),slots
                if self.events:
                    assert self.keys==[4,0],self.keys
                    assert len(self.filter_times)>len(self.pen)
                elif not self.reset:
                    assert len(self.pen)-len(self.filter_times)==2
                assert all(b[0]==a[0]+1 for a,b in zip(self.pen[4:29],self.pen[5:30]))
                assert self.pen[-1][1]==self.pen[-2][1]==self.pen[-3][1]
                assert self.host_reports[-1][0]-self.pen[-3][0]==3
            assert all(p[0]==2 and p[1]==0xa0 for _,p in self.pen)
            print('active SOF deltas', sorted(set(b[0]-a[0] for a,b in zip(self.pen[4:30],self.pen[5:31]))))
            if self.filter_times:
                scan=[f-max(a for a in self.frame_times if a<=f) for f in self.filter_times if f>self.frame_times[0]]
                print('scan to filter (ticks) min/max',min(scan),max(scan))
            ticks=[int(t-max(j for j in self.frame_times if j<=t)) for t,sof,n in self.arm_times if 5<=n<=30 and self.frame_times[0]<t]
            assert len(ticks)>=20
            print('scan through EP3 enqueue (model ticks)', min(ticks),max(ticks))
        print('PASS')
    def status(self):
        print('MIPS model',self.cpi,'cycles/instruction, recovery',self.recovery, 'pc',hex(self.cpu.reg_read(mc.UC_MIPS_REG_PC)), 'stack',hex(min(self.stacks or [0])), 'USB',self.attach, self.usb_ready, 'frames',len(self.frame_times),'ADC reads',self.adc_reads, 'PEN',len(self.pen),'SOF',self.sof,'NVM simulated',self.nvm_writes)
if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument('--elf',type=Path,default=Path(__file__).resolve().parents[1]/'target/mipsel-unknown-none/release/mini7-fw')
    p.add_argument('--cpi',type=float,default=2)
    p.add_argument('--legacy',action='store_true')
    p.add_argument('--recovery',action='store_true')
    p.add_argument('--freq',type=int,default=16)
    p.add_argument('--fringe',action='store_true')
    p.add_argument('--events',action='store_true')
    p.add_argument('--reset',action='store_true')
    p.add_argument('--approach',action='store_true')
    p.add_argument('--weak-entry',action='store_true')
    p.add_argument('--phase',type=int,default=0,choices=range(60000),metavar='TICKS')
    p.add_argument('--verbose',action='store_true')
    a=p.parse_args()
    Board(a.elf,a.cpi,a.recovery,a.legacy,a.verbose,a.freq,a.fringe,a.phase,a.events,a.reset,a.approach,a.weak_entry).run()
