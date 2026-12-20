"""Offline test of v37 CSV decoding, resets, saturation and loss handling."""
from pathlib import Path
import contextlib
import io
import sys
import tempfile
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from benchmark import build_replay,replay
from analyze import split_pairs,paired,gap_residuals

def check_gaps():
    seq=np.arange(100)
    m=np.column_stack((seq,seq*1000,np.zeros((100,5))))
    m[20:25,1]=24000+np.arange(5)*25
    assert gap_residuals(m)==[(20,.024,5000.,0.)]
    m[20:,1]=seq[20:]*1000+4000
    assert gap_residuals(m)==[(20,.024,5000.,4000.)]
    m[30:,0]+=1
    assert gap_residuals(m)[0][-1] is None
    m[20:,6]=1
    assert not gap_residuals(m)
    print('PASS host timing, catch-up, persistent shift, interruptions and leave')

def encode(raw,out):
    n=len(raw)
    half=np.trunc(np.diff(out,axis=0,prepend=out[:1])/2).astype(int)
    code=np.clip(raw-out-half+31,0,63).astype(int)
    slot=np.arange(n)%4
    code[:,0]|=(slot&1)<<6
    code[:,1]|=(slot&2)<<5
    return np.column_stack((np.arange(n),np.arange(n)*1000,out,code,np.zeros(n)))

def main():
    if not __debug__: raise RuntimeError('Assertions must be enabled')
    check_gaps()
    rng=np.random.default_rng(42)
    with tempfile.TemporaryDirectory() as tmp:
        exe=build_replay(tmp)
        t=np.arange(10000)
        radius=3500
        clean=np.column_stack((np.sin(t*.02),np.cos(t*.02)))*radius + [13000,10000]
        raw=(clean+rng.normal(0,4,size=clean.shape)).round().astype(int)
        out=replay(exe,raw)[:,1].astype(int)
        log=encode(raw,out)
        dec,ok,segments=split_pairs(log)
        assert np.array_equal(dec[ok],raw[ok]) and ok.sum()>9800
        assert not ok[0] and len(segments)>0
        lost=np.delete(log,500,axis=0)
        dropped,good,seg=split_pairs(lost)
        assert not good[500]
        assert np.array_equal(dropped[good],np.delete(raw,500,axis=0)[good])
        held=np.insert(log,1000,log[999],axis=0)
        _,good,_=split_pairs(held)
        assert not good[1000] and good[1001]
        log[2000,4]=0
        log[2100,5]=127
        log[3000:,6]+=1
        _,good,_=split_pairs(log)
        assert not good[2000] and not good[2100] and not good[3000]
        with contextlib.redirect_stdout(io.StringIO()):
            traces=paired(log,exe)
        diff=np.vstack([q[:,1]-m[:,2:4] for m,_,q in traces])
        assert len(diff)>7000 and np.abs(diff).max()<=1
        print('PASS v37 paired trace, clipped fields, lost packets, holds and resets')
if __name__=='__main__':main()
