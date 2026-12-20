"""Analyze logger CSV without discarding long active gaps.
PEN pairs are separated only by an explicit LEAVE. Host timestamps do not
measure sensor latency. Paired replay requires a v35, v36 or v37 paired trace and rustc.
"""
from pathlib import Path
from array import array
import argparse
from collections import Counter
import csv
import tempfile
import numpy as np
from benchmark import build_replay, replay

def read(path):
    # Float64 rows avoid retaining millions of Python tuples after a long game.
    pen=array('d')
    leaves=[]
    counts=Counter()
    group=0
    with path.open(encoding='utf-8-sig',newline='') as f:
        rows=csv.reader(f)
        header=next(rows)
        if header!=['seq','t_us','dt_us','kind','status_hex','x','y','pressure','tilt_x','tilt_y','dbg0','dbg1']:
            raise ValueError('not a pen_logger CSV')
        previous=-1
        last_time=0.
        for seq,t,dt,kind,status,x,y,p,tx,ty,d0,d1 in rows:
            i,ts=int(seq),float(t)
            if i<=previous or not (last_time<=ts<float('inf')):
                raise ValueError(f'Invalid time or sequence at {seq}')
            previous,last_time=i,ts
            counts[kind]+=1
            if kind=='LEAVE':
                leaves.append((len(pen)//7-1,ts,group))
                group+=1
            if kind=='PEN':
                if int(status,16)!=0xa0 or any(map(int,(p,d0,d1))):
                    raise ValueError(f'not an XY-only report at {seq}')
                pen.extend((i,ts,int(x),int(y),int(tx),int(ty),group))
    return np.frombuffer(pen,dtype=np.float64).reshape(-1,7),leaves,counts

def windows(mask):
    return np.flatnonzero(np.diff(np.r_[False,mask,False])).reshape(-1,2)

def gap_residuals(m,threshold=2350.,after=30):
    """Local shift of the host timestamp grid, not a count of lost scans.

    Compare median t[i]-1000*i just before a long gap and near 30 reports
    after it. Exclude boundaries, overlapping long gaps and non-pen events.
    """
    if len(m)<2:
        return []
    seq,t,g=m[:,0],m[:,1],m[:,6]
    dt=np.diff(t)
    phase=t-1000*np.arange(len(t))
    result=[]
    for i in np.flatnonzero((dt>threshold)&(np.diff(g)==0)):
        l=i-4
        h=i+after
        shift=None
        if (l>=0 and h<len(t) and g[l]==g[h] and seq[h]-seq[l]==h-l
                and np.sum(dt[l:h]>threshold)==1):
            shift=round(float(np.median(phase[h-4:h+1])-np.median(phase[l:i+1])),1)
        result.append((int(seq[i+1]),round(float(t[i+1]/1e6),4),round(float(dt[i]),1),shift))
    return result

def basic(m,leaves,counts,mode):
    print('Reports',dict(counts))
    if len(m)<2:
        print('Insufficient pen data.')
        return
    seq,t,x,y,a,b,g=m.T
    valid=np.diff(g)==0
    step=np.linalg.norm(np.diff(m[:,2:4],axis=0),axis=1)
    dt=np.diff(t)
    if not valid.any() or dt[valid].sum()<=0:
        print('No adjacent pen measurements in the same range.')
        return
    d=dt[valid]
    print('Active intervals',len(d),'seconds',round(d.sum()/1e6,6),'Hz',round(len(d)*1e6/d.sum(),5),
          'us p50/p95/p99/p99.9/max', np.percentile(d,[50,95,99,99.9,100]).round(2))
    print('Gaps >1.5 / 2.35 / 15 ms',*(int((d>v).sum()) for v in [1500,2350,15000]),
          'short <600 us',int((d<600).sum()))
    gaps=gap_residuals(m)
    if gaps:
        print('Host gaps (seq, time s, gap us, local phase shift us after 30 reports or None)',gaps[:20])
    print('Step length p50/p95/p99/p99.9/max counts',np.percentile(step[valid],[50,95,99,99.9,100]).round(2))
    print('Bounds X/Y',np.min(m[:,2:4],axis=0),np.max(m[:,2:4],axis=0))
    if (x<0).any() or (x>35560).any() or (y<0).any() or (y>22219).any():
        raise ValueError('XY out of bounds')
    for title,metric in [('Longest gaps',dt),('Largest steps',step)]:
        print(title,'(t s, dt us, counts)',[(round(float(t[j+1]/1e6),4),round(float(dt[j]),1),
              round(float(step[j]),1)) for j in np.argsort(np.where(valid,metric,-1))[-min(5,len(d)):][::-1]])
    if mode=='normal':
        print('Nonzero tilt',int(((a!=0)|(b!=0)).sum()))
    else:
        a=a.astype(int)
        b=b.astype(int)
        if (a<0).any() or (b<0).any():
            raise ValueError('invalid trace')
        if mode=='coils':
            slots=(a&15)+12*((a>>4)&1)
            modulus=24
            print('fi',dict(Counter(b[(a&15)==0].tolist())),'AFC change',int(((a&32)>0).sum()),
                  'overrun flag',int(((a&64)>0).sum()))
        else:
            slots=(a>>6)+2*(b>>6)
            modulus=4
        ds=np.diff(slots)%modulus
        same=(np.diff(m[:,2:6],axis=0)==0).all(axis=1)&valid
        runs=windows(same)
        print('Slot advances mod',modulus,dict(Counter(ds[valid].tolist())),
              'exact repeats',int(same.sum()),'longest run of repeats',max([int(v-u) for u,v in runs] or [0]))
    exits=[]
    for j,ts,group in leaves:
        if j<0 or int(g[j])!=group:continue
        k=j
        while k>0 and g[k-1]==group and np.array_equal(m[k-1,2:6],m[j,2:6]):k-=1
        exits.append((round(float(ts/1e6),4),j-k,round(float(ts-t[k]),1),
                      round(float(step[k-1]),1) if k>0 and valid[k-1] else None))
    if exits:
        print('Leaves (time s, equal repeats, us since last different frame, last step)',exits[:20])
        print('Repeat counts at exit',dict(Counter(row[1] for row in exits)))
    total=len(m)//200
    if total:
        w=m[:total*200].reshape(-1,200,7)
        w=w[w[:,0,6]==w[:,-1,6]]
        if len(w):
            xy=w[:,:,2:4]
            std=xy.std(1)
            span=np.ptp(xy,axis=1)
            j=np.argmin((std**2).sum(1))
            print('Quietest 200 reports by variance (selected, not guaranteed stationary) at',
                  round(float(w[j,0,1]/1e6),3),'p-p',span[j],'std',std[j].round(3))
            print('200-frame radial std p1/p5/p25/p50',np.percentile(np.linalg.norm(std,axis=1),[1,5,25,50]).round(3))

def split_pairs(m,version=37):
    diag=m[:,4:6].astype(np.int32)
    slot=(diag[:,0]>>6)+2*(diag[:,1]>>6)
    codes=diag&63
    raw=m[:,2:4].astype(np.int32)+codes-31
    exact=((codes!=0)&(codes!=63)&(diag>=0)&(diag<128)).all(1)
    continuous=((np.diff(slot)%4)==1)&(np.diff(m[:,6])==0)
    if version in (36,37) and len(m):
        # A four-slot counter cannot identify a run of four lost reports.
        continuous&=(np.diff(m[:,0])==1)&(np.diff(m[:,1])<2350)
        half=np.trunc(np.diff(m[:,2:4],axis=0)/2.).astype(np.int32)
        raw[1:]+=np.where(continuous[:,None],half,0)
        # A first packet or a gap has no verifiable preceding measurement.
        exact[0]=False
        exact[1:]&=continuous
    exact&=((raw>=0)&(raw<=[35560,22219])).all(1)
    edge=exact[:-1]&exact[1:]&continuous
    segments=[(int(l),int(h)+1) for l,h in windows(edge)]
    return raw,exact,segments

def paired(m,exe,warmup=300,version=37):
    raw,exact,segments=split_pairs(m,version)
    segments=[(a,b) for a,b in segments if b-a>warmup]
    print('Exact pairs',int(exact.sum()),'of',len(exact),'segments longer than',warmup,len(segments))
    if not segments:
        return []
    stream=np.vstack([np.vstack((raw[a:b],[65535,65535])) for a,b in segments])
    out=replay(exe,stream,include_v35=version==35)
    i=0
    traces=[]
    for a,b in segments:
        pred=out[i+warmup:i+b-a]
        i+=b-a+1
        traces.append((m[a+warmup:b],raw[a+warmup:b].astype(float),pred))
    index={35:2,36:0,37:1}[version]
    error=np.vstack([pred[:,index]-points[:,2:4] for points,_,pred in traces])
    print('Replay after warmup',len(error),'both axes exact',int((error==0).all(1).sum()),
          'max abs',int(np.abs(error).max()),'MAE',np.abs(error).mean(0).round(5))
    return traces

def summarize(traces):
    """Same inputs for both filters. A centered local line is only a proxy."""
    windows200=[]
    motion=[]
    for m,raw,pred in traces:
        pred=pred[:,:2]
        n=len(raw)//200
        if n:
            w=raw[:n*200].reshape(n,10,20,2).mean(2)
            # Select relative stillness using only input variation, never
            # whichever filter happens to output a steadier coordinate.
            quiet=np.linalg.norm(np.ptp(w,axis=1),axis=1)<=15
            windows200.extend(pred[:n*200].reshape(n,200,2,2)[quiet])
        if len(raw)<25:continue
        x=np.lib.stride_tricks.sliding_window_view(raw,25,axis=0)
        t=np.arange(-12,13)
        v=(x@t)/(t@t)
        speed=np.linalg.norm(v,axis=1)
        err=x.mean(-1)[:,None,:]-pred[12:-12]
        lag=(err*v[:,None,:]).sum(2)/np.maximum(.001,speed[:,None]**2)
        motion.append(np.column_stack((speed,lag)))
    print('Each column pair is [v36, v37]. Units are counts and frames.')
    if windows200:
        w=np.asarray(windows200)
        std=np.linalg.norm(w.std(1),axis=2)
        print('Quiet 200-measurement windows',len(w),'radial std p50 and p90',
              np.percentile(std,[50,90],axis=0).round(3))
        print('XY changes in these windows (%)',
              (100*np.any(np.diff(w,axis=1)!=0,axis=3).mean((0,1))).round(3))
    if motion:
        p=np.vstack(motion)
        for low,high in [(1,3),(3,6),(6,12),(12,25)]:
            q=p[(p[:,0]>=low)&(p[:,0]<high),1:]
            if len(q)>0:
                print('Speed',low,'to',high,'N',len(q),'median projected error / speed',
                      np.median(q,axis=0).round(3))

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv',type=Path)
    parser.add_argument('--mode',choices=['normal','coils','paired'],default='normal')
    parser.add_argument('--version',type=int,choices=[35,36,37],default=37,help='Build that recorded this paired trace')
    args=parser.parse_args()
    m,leaves,counts=read(args.csv)
    basic(m,leaves,counts,args.mode)
    if args.mode=='paired' and len(m)>1:
        with tempfile.TemporaryDirectory(prefix='mini7-pairs-') as tmp:
            traces=paired(m,build_replay(tmp),version=args.version)
        if traces:
            summarize(traces)
        else:
            raise SystemExit('No continuous trace for comparison')

if __name__=='__main__':
    main()
