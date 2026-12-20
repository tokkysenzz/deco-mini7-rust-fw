"""Two five-minute synthetic games through paired capture and automatic analysis.

Both releases see identical generated inputs. All reports stay inside a
temporary folder. A constructed read pause, an absent packet, clipping and
a short dropout test independent aspects of the logger. No physical HID.
"""
from pathlib import Path
import contextlib
import io
import json
import struct
import sys
import tempfile

import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from benchmark import build_replay,replay
from osu import process
from osu_io import Recorder,reserve,export
from replay_check import encode


def game():
    t=np.arange(300000)
    phase=t%12000
    rng=np.random.default_rng(71983)
    tilt=.014*t
    r=np.interp(phase,[0,1600,2400,4600,5400,7400,8200,10500,11200,11999],
                [0,0,80,80,1350,1350,360,360,0,0])
    path=r[:,None]*np.column_stack((np.sin(tilt),np.cos(tilt)))
    path+=(np.clip((phase-6500)/36,0,1)-np.clip((phase-7500)/29,0,1))[:,None]*[800,-380]
    return np.round(path+[15000,11300]+rng.normal(0.,3.2,path.shape)).astype(int)


def check(root,raw,out,v,tag):
    name,stream=reserve(root,'simulated',v,'paired','game')
    meta=dict(firmware=tag,version=v,mode='paired',guided=False,duration_s=300)
    coded=encode(raw,out)
    with stream, contextlib.closing(Recorder(stream,meta)) as writer:
        for i,row in enumerate(coded):
            if i==145000:
                continue
            # One exact repeated measurement, followed by the original packet.
            if i==250000:
                writer.add(i*1000000-450000,False,pkt)
            pkt=struct.pack('<BBHHHbbBB',2,160,*map(int,row[2:4]),0,*map(int,row[4:6]),0,0)
            immediate=80000<i<80009
            ns=i*1000000 if not 80000<=i<80009 else 80008000000+10000*(i-80000)
            writer.add(ns,immediate,pkt)
    src=export(name,'timer',writer.count)
    with contextlib.redirect_stdout(io.StringIO()):
        result=process(src)
    assert result['origin']=='metadata' and result['firmware']==tag
    assert result['counts']=={'PEN':300000} and not result['guided']
    assert result['timing']['hz']==1000 and result['timing']['gaps'][0]['state']=='recovered'
    assert result['immediate']==8 and result['pairs']['repeats']==1
    assert result['pairs']['advances']['2']>=1
    assert result['pairs']['clipped']>0
    assert 'compare' in result, result['warnings']
    ab=result['compare']
    assert ab['n']>160000 and ab['worst']<=1 and ab['versions']==[36,37]
    assert len(ab['corrections'])==3 and ab['corrections'][1]['trials']==512
    assert json.loads(src.with_suffix('.osu.json').read_text('utf-8'))==result
    page=src.with_suffix('.osu.html').read_text('utf-8')
    assert tag in page and 'v36' in page and 'v37' in page and '<script' not in page
    assert 'fixed_output' in result and result['fixed_output']['runs']>0
    print(f'PASS simulated v{v} game, 300000 reports, warmup {ab["warmup"]}, '
          f'exact {ab["exact"]}/{ab["n"]}, worst {ab["worst"]}, 512 trials/size')


def main():
    if not __debug__:
        raise RuntimeError('Assertions must be enabled')
    with tempfile.TemporaryDirectory(prefix='mini7-game-') as tmp:
        tmp=Path(tmp)
        raw=game()
        out=replay(build_replay(tmp),raw).astype(int)
        for i,tag in enumerate(['26-12-18_mini7-v36','26-12-19_mini7-v37']):
            check(tmp,raw,out[:,i],36+i,tag)


if __name__=='__main__':
    main()
