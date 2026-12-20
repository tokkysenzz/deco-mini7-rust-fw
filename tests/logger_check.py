"""Offline data path and Win32 state machine with fake handles. Never opens a device."""
import contextlib
import csv
import ctypes
from ctypes import wintypes as w
from io import BytesIO, StringIO
import json
from pathlib import Path
import struct
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import osu
import osu_io as log
import osu_report
from osu_stats import analyze, recover_paired
from analyze import read

PEN = bytes.fromhex('02 A0 45 12 67 21 00 00 00 00 00 00')
LEAVE = bytes([2,192])+bytes(10)
KEYS = bytes([2,240,132])+bytes(9)
RELEASE = '26-12-19_mini7-v37'


def matrix(n=1000):
    a = np.zeros((n,7))
    a[:,0] = np.arange(n)
    a[:,1] = a[:,0]*1000
    a[:,2:4] = [1000,2000]
    return a


def paired(n=1000):
    a = matrix(n)
    slot = np.arange(n)%4
    a[:,4] = 31 + ((slot&1)<<6)
    a[:,5] = 31 + ((slot&2)<<5)
    return a


class Pipeline(unittest.TestCase):
    def setUp(self):
        tmp=tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root=Path(tmp.name)
        self.meta=dict(mode='normal',version=37,firmware=RELEASE)
    def sample(self,n=1001):
        raw,stream=log.reserve(self.root,'stamp',37,'normal','')
        with stream, contextlib.closing(log.Recorder(stream,self.meta)) as writer:
            for i in range(n):
                writer.add((i+12)*1000000,i%2,PEN)
            writer.add((n+12)*1000000,False,LEAVE)
        return raw
    def test_known_report_layout(self):
        self.assertEqual(log.decode(PEN),('PEN',160,0x1245,0x2167,0,0,0,0,0))
        self.assertEqual(log.decode(KEYS)[2],132)
        self.assertEqual(log.decode(LEAVE)[0],'LEAVE')
        self.assertEqual(log.decode(bytes(12))[0],'OTHER')
        self.assertEqual(log.decode(PEN[:8]+bytes([128,255,1,2]))[-4:],(-128,-1,1,2))
        with self.assertRaises(ValueError):log.decode(PEN[:10])
    def test_csv_and_timestamps(self):
        raw=self.sample()
        dest=log.export(raw,'timer',1002)
        m,e,c=read(dest)
        self.assertEqual(c,{'PEN':1001,'LEAVE':1})
        self.assertEqual(m[-1,1],1e6)
        self.assertEqual(e,[(1000,1001000.,0)])
        data=json.loads(log.metadata_path(dest).read_text('utf-8'))
        self.assertEqual(data['first_offset_s'],.012)
        self.assertEqual(data['immediate'],500)
        self.assertEqual(data['sha256'],log.file_digest(dest))
        with dest.open(encoding='utf-8') as f:self.assertEqual(next(csv.reader(f)),log.HEADER)
    def test_partial_tail_recovery_never_overwrites(self):
        raw=self.sample(12599)
        a=log.export(raw,'timer',12600)
        with raw.open('ab') as f:f.write(bytes(5))
        b=log.export(raw)
        self.assertNotEqual(a,b)
        self.assertEqual(a.read_bytes(),b.read_bytes())
        self.assertEqual(json.loads(log.metadata_path(b).read_text('utf-8'))['incomplete_bytes'],5)
    def test_bad_prefix_and_invalid_tag(self):
        with self.assertRaises(ValueError):
            log.reserve(self.root,'stamp',37,'normal','../foo')
        p=self.root/'foo.m7raw'
        p.write_bytes(b'bad')
        with self.assertRaises(ValueError):log.export(p)
        self.assertFalse(p.with_suffix('.csv').exists())
    def test_disk_error_visible(self):
        class Disk(BytesIO):
            def write(self,block):
                if self.tell(): raise OSError('disk error')
                return super().write(block)
        w=log.Recorder(Disk(),self.meta)
        w.add(1,False,PEN)
        with self.assertRaises(OSError):w.close()
        self.assertFalse(w.thread.is_alive())
    def test_menu_default_does_not_capture(self):
        with patch.object(osu,'record') as record,patch.object(osu.sys.stdin,'isatty',return_value=True),\
                patch('builtins.input',return_value=''),contextlib.redirect_stdout(StringIO()):
            self.assertEqual(osu.main([]),0)
            record.assert_not_called()
    def test_analysis_independent_of_usb(self):
        p=log.export(self.sample(),'timer')
        with contextlib.redirect_stdout(StringIO()),patch.object(osu,'record',side_effect=AssertionError):
            self.assertEqual(osu.main(['--analyze',str(p)]),0)
            self.assertEqual(osu.main(['--analyze',str(p)]),0)
            self.assertEqual(len(list(self.root.glob('*.osu.html'))),1)
            r=json.loads(p.with_suffix('.osu.json').read_text('utf-8'))
            self.assertEqual(r['timing']['hz'],1000.)
            self.assertEqual(r['origin'],'metadata')
            self.assertEqual(r['version'],37)
            self.assertEqual(r['quiet']['constant'],5)
            self.assertEqual(r['exits'][0]['equal'],1000)
    def test_file_name_is_not_a_version(self):
        p=log.export(self.sample(),'manual')
        other=self.root/'pen_old_v35_check.csv'
        other.write_bytes(p.read_bytes())
        with contextlib.redirect_stdout(StringIO()):
            self.assertIsNone(osu.process(other,console_only=True)['version'])
            with self.assertRaises(ValueError):osu.process(p,version=35)
            with self.assertRaises(ValueError):osu.process(p,mode='paired')
        with p.open('ab') as f:f.write(b'\n')
        with self.assertRaises(ValueError):osu.process(p)
    def test_relative_gaps_and_leave(self):
        m=matrix(120)
        m[20:35,1]=34000+np.arange(15)*20
        m[80:,1]+=4000
        a=analyze(m,[],{'PEN':120})
        gaps=a['timing']['gaps']
        self.assertEqual([x['state'] for x in gaps],['recovered','shift'])
        self.assertEqual(gaps[1]['residual'],4000)
        m[80:,6]=1
        a=analyze(m,[(79,79500.,0)],{'PEN':120,'LEAVE':1})
        self.assertEqual(a['timing']['n'],118)
        self.assertEqual(len(a['timing']['gaps']),1)
    def test_includes_over_15ms_and_keeps_all_short_reads(self):
        m=matrix(200)
        m[30:46,1]=45500+np.arange(16)*20
        a=analyze(m,[],{'PEN':len(m)})
        self.assertEqual(a['timing']['over15'],1)
        self.assertEqual(a['timing']['hz'],1000.)
        self.assertEqual(a['timing']['us'][-1],16500.)
        self.assertEqual(a['windows'],0)
    def test_window_does_not_cross_events(self):
        m=matrix()
        m[199:,6]+=1
        m[250:,0]+=1
        a=analyze(m,[],{'PEN':1000,'KEYS':1})
        self.assertEqual(a['windows'],3)
        self.assertEqual(a['quiet']['n'],3)
    def test_reversal_does_not_cross_proximity(self):
        m=matrix()
        m[500,2]+=28
        a=analyze(m,[],{'PEN':1000})
        self.assertEqual(a['motion']['reversal_seq'],[500])
        m[501:,6]+=1
        a=analyze(m,[],{'PEN':1000})
        self.assertEqual(a['motion']['reversals'],0)
    def test_high_speed_pair_and_saturation(self):
        a=paired()
        a[:,2]+=np.arange(len(a))*11
        a[:,3]+=np.arange(len(a))*3
        a[300,5]=0
        raw,ok,r=recover_paired(a,37)
        self.assertFalse(ok[0])
        self.assertFalse(ok[300])
        self.assertEqual(r['clipped'],1)
        self.assertTrue(np.all(raw[ok]-a[ok,2:4]==[5,1]))
        info=analyze(a,[],{'PEN':len(a)},'paired',37)
        self.assertEqual(info['moving'][0]['low'],6)
        with self.assertRaises(ValueError):recover_paired(matrix(),37)
    def test_fixed_output_distinguishes_drift_reversal_and_missing_data(self):
        a=paired(181)
        a[21:41,4]+=9
        a[41:61,4]+=8
        a[61:121,2]+=1
        a[81:101,5]+=9
        a[101:121,5]-=9
        a[121:,2]+=2
        a[141:,4]+=11
        a[161,4]=0
        fixed=analyze(a,[],{'PEN':len(a)},'paired',37)['fixed_output']
        self.assertEqual(fixed['runs'],2)
        self.assertEqual([x['drift'] for x in fixed['top']],[8.,0.])
        self.assertEqual(fixed['top'][0]['samples'],60)
        self.assertEqual(fixed['top'][0]['duration_ms'],59.)
        self.assertEqual(fixed['top'][0]['seq'],1)
        a[42:,6]=1
        fixed=analyze(a,[],{'PEN':len(a)},'paired',37)['fixed_output']
        self.assertEqual(fixed['runs'],1)
        self.assertEqual(fixed['top'][0]['drift'],0.)
    def test_guided_uses_actual_wall_offset(self):
        m=paired(16000)
        r=analyze(m,[],{'PEN':16000},'paired',37,True,2)
        self.assertEqual(r['phases'][0]['pen'],13000)
        self.assertEqual(r['phases'][1]['pen'],3000)
        self.assertEqual(r['hold_raw']['n'],59)
        self.assertEqual(r['hold']['constant'],59)
        self.assertEqual(r['pairs']['usable'],15999)
    def test_guided_keeps_movement_inside_hold_phase(self):
        m=paired(4000)
        m[:,2]+=np.arange(len(m))
        r=analyze(m,[],{'PEN':len(m)},'paired',37,True)
        self.assertNotIn('quiet',r)
        self.assertGreater(r['hold']['radial'][0],0)
    def test_empty_short_and_escaped_html(self):
        for n in (0,1,2,3,200):
            m=matrix(n)
            r=analyze(m,[],{'PEN':n})
            r.update(file='<i>&',sha256='abcd')
            page=osu_report.html(r,m)
            self.assertIn('&lt;i&gt;&amp;',page)
            self.assertNotIn('<script',page)
            self.assertNotIn('nan',page.lower().replace('font-variant',''))
            self.assertTrue(osu_report.summary(r))
    def test_early_stop_and_duration(self):
        class Fake:
            current=0
            def now(self):return self.current
            def next(self):
                self.current+=1_000_000
                return self.current,False,PEN
        fake=Fake()
        with contextlib.closing(log.Recorder(BytesIO(),self.meta)) as w:
            self.assertEqual(log.record_loop(fake,w,1,False,True,lambda:False,fake.now),'timer')
            self.assertEqual(w.count,999)
            self.assertEqual(log.record_loop(fake,w,0,False,True,lambda:True,fake.now),'manual')
            self.assertEqual(w.count,999)
    def test_metadata_cannot_claim_a_different_firmware(self):
        csv_path=log.export(self.sample(),'timer')
        sidecar=log.metadata_path(csv_path)
        meta=json.loads(sidecar.read_text('utf-8'))
        for update in (dict(version=36),dict(firmware='v37'),
                       dict(mode='paired',firmware='26-12-01_mini7-v37'),
                       dict(guided='false'),dict(guided=True)):
            sidecar.write_text(json.dumps({**meta,**update}),encoding='utf-8')
            with self.assertRaises(ValueError):
                osu.process(csv_path,console_only=True)

    def test_game_reanalysis_uses_metadata_and_shows_both_checks(self):
        meta=dict(firmware=RELEASE,version=37,mode='paired',guided=False)
        raw,stream=log.reserve(self.root,'game',37,'paired','check')
        with stream, contextlib.closing(log.Recorder(stream,meta)) as writer:
            for i,row in enumerate(paired(1300)):
                data=struct.pack('<BBHHHbbBB',2,160,*map(int,row[2:4]),0,*map(int,row[4:6]),0,0)
                writer.add(i*1000000,False,data)
        csv_path=log.export(raw,'manual')
        mock_check=dict(n=275,exact=275,worst=0,warmup=1024,speed=[],
                        first_check=dict(n=999,exact=990,worst=3,warmup=300))
        with patch('osu_compare.compare',return_value=mock_check) as mock,contextlib.redirect_stdout(StringIO()):
            result=osu.process(csv_path)
            mock.assert_called_once()
            self.assertEqual(mock.call_args.args[1],37)
        self.assertIn('990/999',result['warnings'][0])
        html=csv_path.with_suffix('.osu.html').read_text('utf-8')
        self.assertIn('Первые 1024',html)
        self.assertIn('990/999',html)

    def test_replay_warmup_is_global_and_never_relaxes_the_error_bound(self):
        from osu_compare import validated
        m=paired(1000)
        raw=m[:,2:4]
        out=np.stack([raw,raw],axis=1)
        tr=[(m,raw,out),(m,raw,out.copy()),(m[:100],raw[:100],out[:100].copy())]
        result,checked=validated(tr,37)
        self.assertEqual((result['warmup'],result['n'],len(checked)),(300,2100,3))
        self.assertNotIn('first_check',result)
        out[723,1,1]+=3
        result,checked=validated(tr,37)
        self.assertEqual((result['warmup'],result['n'],result['worst']),(1024,552,0))
        self.assertEqual(result['first_check'],dict(n=2100,exact=2099,worst=3,segments=3,warmup=300))
        self.assertEqual([len(x) for x,_,_ in checked],[276,276])
        out[724,1,1]+=2
        with self.assertRaises(ValueError):validated(tr,37)
        with self.assertRaises(ValueError):validated([(m[:900],raw[:900],out[:900])],37)


class Overlapped(ctypes.Structure):
    _fields_=[('Internal',ctypes.c_size_t),('InternalHigh',ctypes.c_size_t),('hEvent',w.HANDLE)]


class FakeKernel:
    def __init__(self):
        self.events=[]
        self.synchronous=False
        self.timeout=False
        self.was_read=0
        self.length=12
        self.disconnected=False
    def CreateFileW(self,*args):self.events.append('open');return 5
    def CloseHandle(self,h):self.events.append(('close',h));return True
    def CreateEventW(self,*_):return 42
    def ResetEvent(self,event):return True
    def CancelIoEx(self,*args):self.events.append('cancel');return True
    def WaitForSingleObject(self,event,timeout):return 258 if self.timeout else 0
    def GetOverlappedResult(self,h,ov,n,wait):
        self.events.append(('drain',wait))
        return not self.disconnected
    def ReadFile(self,h,data,size,n,ov):
        self.was_read+=1
        ctypes.memmove(data,PEN,len(PEN))
        ctypes.cast(n,ctypes.POINTER(w.DWORD))[0]=self.length
        return self.synchronous


class Win32State(unittest.TestCase):
    def setUp(self):
        self.k=FakeKernel()
        self.m=SimpleNamespace(kernel32=self.k,OVERLAPPED=Overlapped,ERROR_IO_PENDING=997,
                              WAIT_TIMEOUT=258,WAIT_OBJECT_0=0,INVALID_HANDLE_VALUE=-1,
                              FILE_SHARE_READ_WRITE=3,OPEN_EXISTING=3)
        self.control=SimpleNamespace(TAG=RELEASE,identity=lambda m:('path',RELEASE),
                                    send_mode=lambda m,h,n:self.k.events.append(('mode',n)))
        for p in (patch.object(ctypes,'GetLastError',return_value=997,create=True),
                  patch.object(ctypes,'WinError',side_effect=lambda *a: OSError('fake USB error'),create=True)):
            p.start()
            self.addCleanup(p.stop)
    def test_normal_does_not_open_writer(self):
        with log.diagnostic(self.m,'path',RELEASE,'normal',self.control):
            self.assertEqual(self.k.events,[])
        self.assertEqual(self.k.events,[])
    def test_paired_works_on_both_exact_releases_only(self):
        for release in ('26-12-18_mini7-v36',RELEASE):
            self.k.events.clear()
            self.control.identity=lambda m:('path',release)
            with log.diagnostic(self.m,'path',release,'paired',self.control):
                self.assertEqual(self.k.events,['open',('mode',2)])
            self.assertEqual(self.k.events,['open',('mode',2),('mode',0),('close',5)])
        self.k.events.clear()
        for release in ('26-12-18_mini7-v35','26-12-19_mini7-v36','26-12-20_mini7-v37','26-12-19_mini7-v38'):
            with self.assertRaises(ValueError):
                with log.diagnostic(self.m,'path',release,'paired',self.control):
                    self.fail('accepted unsupported release')
        self.assertEqual(self.k.events,[])
    def test_diagnostic_cleanup_on_interruption(self):
        with self.assertRaises(KeyboardInterrupt):
            with log.diagnostic(self.m,'path',RELEASE,'paired',self.control):
                raise KeyboardInterrupt
        self.assertEqual(self.k.events,['open',('mode',2),('mode',0),('close',5)])
    def test_reject_different_build_or_replaced_device(self):
        with self.assertRaises(ValueError):
            with log.diagnostic(self.m,'path','wrong','paired',self.control):pass
        self.assertFalse(self.k.events)
        with self.assertRaises(RuntimeError):
            with log.diagnostic(self.m,'changed',RELEASE,'paired',self.control):pass
        self.assertEqual(self.k.events,['open',('close',5)])
    def test_sync_and_pending_and_timeout(self):
        with contextlib.closing(log.Reader(self.m,99)) as r:
            self.k.synchronous=True
            self.assertEqual(r.next()[1:],(True,PEN))
            self.k.synchronous=False
            self.k.timeout=True
            self.assertIsNone(r.next())
            self.assertIsNone(r.next())
            self.k.timeout=False
            self.assertEqual(r.next()[1:],(False,PEN))
            self.assertEqual(self.k.was_read,2)
        self.assertEqual(self.k.events,[('drain',False),('close',42)])
    def test_pending_cancel_before_close(self):
        r=log.Reader(self.m,99)
        self.k.timeout=True
        self.assertIsNone(r.next())
        r.close()
        r.close()
        self.assertEqual(self.k.events,['cancel',('drain',True),('close',42)])
    def test_disconnect_and_invalid_length(self):
        with self.assertRaises(OSError):
            with contextlib.closing(log.Reader(self.m,99)) as r:
                self.k.disconnected=True
                r.next()
        self.assertEqual(self.k.events[-1],('close',42))
        self.k.disconnected=False
        self.k.length=8
        with self.assertRaises(OSError):
            with contextlib.closing(log.Reader(self.m,99)) as r:r.next()
    def test_from_mock_device_to_report_and_cleanup(self):
        self.control.load_logger=lambda root:self.m
        caps=SimpleNamespace(UsagePage=0xff0a,Usage=1,InputReportByteLength=12,OutputReportByteLength=12)
        self.m.open_vendor_hid=lambda *args: (99,'path',caps)
        self.m.hid=SimpleNamespace(HidD_GetNumInputBuffers=lambda *args:False)
        self.control.VID,self.control.PID,self.control.MI='28bd','0928','mi_02'
        def fake_loop(reader,writer,seconds,guided,quiet,stop):
            for i in range(1000):
                _,instant,data=reader.next()
                writer.add(i*1000000,instant,data)
            return 'manual'
        with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(StringIO()), \
                patch.dict(sys.modules,{'capture':self.control,'msvcrt':SimpleNamespace()}), \
                patch.object(log,'record_loop',side_effect=fake_loop), patch.object(sys,'platform','win32'):
            root=Path(tmp)
            src,ok=log.record(root,root,'normal',0,'abc',False,True)
            self.assertTrue(ok)
            self.assertIn('_v37_osu_abc.csv',src.name)
            self.assertFalse(src.with_suffix('.m7raw').exists())
            doc=osu.process(src)
            self.assertEqual(doc['timing']['hz'],1000)
            self.assertEqual(doc['firmware'],RELEASE)
            self.assertIn(('close',99),self.k.events)
            self.assertNotIn('open',self.k.events)
    def test_replay_rejects_wrong_reference(self):
        from osu_compare import summarize
        m=paired()
        raw=m[:,2:4]
        out=np.stack([raw,raw],axis=1)
        tr=[(m,raw,out)]
        self.assertEqual(summarize(tr,37)['exact'],1000)
        out[25,1,1]+=3
        with self.assertRaises(ValueError):summarize(tr,37)
    def test_mod_four_ambiguous_gap(self):
        from analyze import split_pairs
        m=paired()
        m[100:,1]+=4000
        m[251:,0]+=1
        a,ok,spans=split_pairs(m,37)
        self.assertFalse(ok[100])
        self.assertFalse(ok[251])
        self.assertTrue(ok[101] and ok[252])
    def test_missing_coverage(self):
        a=matrix()
        r=analyze(a,[],{'PEN':1000},'paired',37)
        self.assertNotIn('pairs',r)
        self.assertTrue(r['warnings'])

class Comparison(unittest.TestCase):
    def test_replay_checks_the_origin_column(self):
        from osu_compare import summarize
        m=paired()
        raw=m[:,2:4]
        for version, idx in [(35,2),(36,0),(37,1)]:
            out=np.stack([raw+9,raw-7,raw+4],axis=1)
            out[:,idx]=raw
            result=summarize([(m,raw,out)],version)
            self.assertEqual((result['exact'],result['versions']),(1000,[36,37]))
            self.assertEqual(len(result['changes']),2)
            out[40,idx,1]+=3
            with self.assertRaises(ValueError):
                summarize([(m,raw,out)],version)
    def test_half_response_counts_misses_instead_of_skipping_them(self):
        from osu_compare import sustained_half_response
        d=np.zeros((5,160,2))
        d[:,1:5]=8  # four isolated samples must not count
        d[:2,10:,0]=4
        d[:3,-5:,1]=4
        self.assertEqual(sustained_half_response(d,8),([None,156],[3,2]))
    def test_probes_are_balanced_and_never_mutate_input(self):
        from osu_compare import corrections
        def direct(exe,z):
            self.assertTrue((z[:,-1]==65535).all())
            a=z.reshape(-1,2).astype(float)
            return np.stack([a,a],axis=1)
        m=paired(2900)
        raw=m[:,2:4].copy()
        with patch('osu_compare.replay',side_effect=direct) as call:
            result=corrections('',[(m,raw,None)])
            self.assertEqual(call.call_count,13)
            self.assertEqual([z['size'] for z in result],[4,8,16])
            self.assertTrue(all(z['median']==[1,1] and z['trials']==4*z['windows'] for z in result))
            self.assertTrue(np.array_equal(raw,m[:,2:4]))
            self.assertFalse(corrections('',[(m,raw[:400],None)]))
            self.assertFalse(corrections('',[(m,raw*0,None)]))
            self.assertFalse(corrections('',[(m,raw*0+[35560,22219],None)]))
            self.assertFalse(corrections('',[(m,raw+np.arange(len(m))[:,None],None)]))
            self.assertEqual(call.call_count,13)
    def test_game_diagnostic_menu_requires_explicit_choice(self):
        with patch.object(sys.stdin,'isatty',return_value=True), patch.object(osu,'record') as record, \
                patch.object(osu,'process',return_value={'pairs':{},'compare':{}}) as process, \
                contextlib.redirect_stdout(StringIO()):
            record.return_value=(Path('synthetic.csv'),True)
            with patch('builtins.input',side_effect=['4','0']):
                self.assertEqual(osu.main([]),0)
            record.assert_not_called()
            with patch('builtins.input',side_effect=['4','']):
                self.assertEqual(osu.main([]),0)
            self.assertEqual(record.call_args.args[2:6],('paired',300,'game',False))
            self.assertTrue(process.call_args.kwargs['compare'])
    def test_cross_error_is_separate_from_lag(self):
        from osu_compare import summarize
        m=paired(600)
        m[:,2]+=2*np.arange(len(m))
        raw=m[:,2:4]
        out=np.stack([raw+[-4,3],raw],axis=1)
        s=summarize([(m,raw,out)],37)['speed'][0]
        self.assertEqual(s['lag'],[2.,0.])
        self.assertEqual(s['cross'],[3.,0.])


if __name__=='__main__':
    unittest.main(verbosity=2)
