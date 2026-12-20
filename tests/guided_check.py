"""90 seconds of simulated v37 pen reports through the entire offline logging pipeline."""
import contextlib
import json
from itertools import groupby
from pathlib import Path
import struct
import sys
import tempfile

import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from benchmark import build_replay,replay
from osu import process
from osu_io import Recorder,reserve,export
from replay_check import encode


def main():
    if not __debug__:
        raise RuntimeError('Assertions must be enabled')
    with tempfile.TemporaryDirectory(prefix='mini7-guided-') as tmp:
        tmp=Path(tmp)
        rng=np.random.default_rng(413)
        t=np.arange(90000)
        angle=t*.011
        radius=np.select([t<15000,t<35000,t<55000,t<75000],
                         [0.,150.,50.*((t//200)%2),1750.],40.)
        raw=(np.column_stack((np.sin(angle),np.cos(angle)))*radius[:,None]
             + [17000.,10800.]+rng.normal(0.,3.,(len(t),2))).round().astype(int)
        exe=build_replay(tmp)
        data,stream=reserve(tmp,'simulated',37,'paired','check')
        meta=dict(firmware='26-12-19_mini7-v37',version=37,mode='paired',guided=True)
        expected=0
        with stream, contextlib.closing(Recorder(stream,meta)) as writer:
            for start,end in [(0,76500),(77000,82000),(82500,89999)]:
                x=raw[start:end]
                out=replay(exe,x)[:,1].astype(int)
                rows=encode(x,out)
                ok=~np.isin(rows[:,4:6].astype(int)&63,[0,63]).any(1)
                ok[0]=False
                expected+=sum(max(0,len(list(group))-300) for good,group in groupby(ok) if good)
                for i,row in enumerate(rows):
                    b=struct.pack('<BBHHHbbBB',2,160,*map(int,row[2:4]),0,*map(int,row[4:6]),0,0)
                    writer.add((start+i)*1000000,False,b)
                writer.add(end*1000000,False,bytes([2,192])+bytes(10))
        csv=export(data,'timer',writer.count)
        result=process(csv)
        assert result['counts']=={'PEN':88999,'LEAVE':3}
        assert result['timing']['hz']==1000 and result['phases'][-1]['leaves']==3
        assert result['hold']['n']==65
        assert result['hold_raw']['radial'][0]>result['hold']['radial'][0]
        assert result['compare']['n']==expected and result['compare']['worst']<=1
        assert result['compare']['exact']>=.999*expected
        assert json.loads(csv.with_suffix('.osu.json').read_text('utf-8'))==result
        page=csv.with_suffix('.osu.html').read_text('utf-8')
        assert 'v36' in page and 'v37' in page and '<script' not in page
        print('PASS 90-second simulated v37 telemetry, CSV, metadata, control stages, HTML and Rust comparison')


if __name__=='__main__':
    main()
