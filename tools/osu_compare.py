"""Paired CSV replay against the two Rust filters. No tablet access."""
from contextlib import redirect_stdout
import io
import tempfile

import numpy as np
from analyze import paired
from benchmark import build_replay, replay

WARMUP = 300
LONG_WARMUP = 1024


def sustained_half_response(difference, size):
    """First run of five samples at >= half a step. Keep censored trials."""
    hit = np.lib.stride_tricks.sliding_window_view(difference >= size/2, 5, axis=1).all(-1)
    limit = difference.shape[1]
    times = np.where(hit.any(1), hit.argmax(1)+1, limit+1)
    # Use an order statistic so a miss never becomes a fictitious in-range time.
    med = np.quantile(times, .5, axis=0, method='inverted_cdf')
    return [int(x) if x<=limit else None for x in med], (times>limit).sum(0).tolist()


def corrections(exe, traces):
    """Apply identical virtual offsets to quiet, contiguous inputs in two passes."""
    before, after = 300, 160
    windows = []
    for _, raw, _ in traces:
        for i in range(before, len(raw)-after+1, 200):
            block = raw[i-before:i+after]
            local = block[-400:].reshape(20,20,2).mean(1)
            if np.linalg.norm(np.ptp(local, axis=0)) > 15:
                continue
            if (block[before:] < 16).any() or (block[before:] > [35544,22203]).any():
                continue
            windows.append(block)
    if len(windows) < 5:
        return []
    # Bound batch memory even for very long captures. Select evenly in time.
    windows = np.stack([windows[i] for i in np.linspace(0,len(windows)-1,min(128,len(windows)),dtype=int)])
    n = len(windows)
    def run(x):
        data = np.full((n,before+after+1,2),65535,dtype=np.uint16)
        data[:,:-1] = x
        return replay(exe,data).reshape(n,before+after+1,2,2)[:,before:-1]
    ref = run(windows)
    rows = []
    for size in (4,8,16):
        delta = []
        for axis in (0,1):
            for sign in (-1,1):
                shifted = windows.copy()
                shifted[:,before:,axis] += sign*size
                delta.append(sign*(run(shifted)[:,:,:,axis]-ref[:,:,:,axis]))
        med, misses = sustained_half_response(np.concatenate(delta),size)
        rows.append(dict(size=size,windows=n,trials=n*4,limit=after,median=med,misses=misses))
    return rows


def check_replay(traces, version, warmup=WARMUP):
    """Compare both coordinates of the recorded build, independent of the other build."""
    if version not in (35,36,37):
        raise ValueError('Ожидается v35, v36 или v37')
    if not traces:
        raise ValueError(f'Нет непрерывной серии для сравнения после {warmup} отсчётов прогрева.')
    index = {35:2,36:0,37:1}[version]
    err = np.vstack([out[:,index]-m[:,2:4] for m,_,out in traces])
    exact = int(np.all(err==0,axis=1).sum())
    worst = int(np.abs(err).max())
    return dict(n=len(err), exact=exact, worst=worst, segments=len(traces), warmup=warmup)


def summarize(traces, version, warmup=WARMUP):
    """Check the replay against the installed filter before showing the A/B result."""
    check = check_replay(traces,version,warmup)
    if check['worst']>1 or check['n']<200:
        raise ValueError(f'Воспроизведение v{version} не подтверждено после {warmup} отсчётов. '
                         f'Точек {check["n"]}, максимум ошибки {check["worst"]}.')
    result = dict(versions=[36,37], **check, speed=[])
    quiet, motion = [], []
    for _,raw,out in traces:
        out = out[:,:2]
        count = len(raw)//200
        if count:
            means = raw[:count*200].reshape(-1,10,20,2).mean(2)
            mask = np.linalg.norm(np.ptp(means,axis=1),axis=1) <= 15
            if mask.any():
                quiet.append(out[:count*200].reshape(-1,200,2,2)[mask])
        if len(raw)<25:
            continue
        x = np.lib.stride_tricks.sliding_window_view(raw,25,axis=0)
        t = np.arange(-12,13)
        v = (x@t)/(t@t)
        speed = np.linalg.norm(v,axis=1)
        error = x.mean(axis=-1)[:,None,:]-out[12:-12]
        lag = (error*v[:,None,:]).sum(2)/np.maximum(.001,speed[:,None]**2)
        cross = np.abs(error[:,:,0]*v[:,1,None]-error[:,:,1]*v[:,0,None])/np.maximum(.001,speed[:,None])
        motion.append(np.column_stack((speed,lag,cross)))
    if quiet:
        xy = np.concatenate(quiet)
        std = np.linalg.norm(xy.std(1),axis=2)
        result.update(windows=len(xy),radial=np.median(std,axis=0).round(4).tolist(),
                      p90=np.percentile(std,90,axis=0).round(4).tolist(),
                      changes=(100*np.any(np.diff(xy,axis=1)!=0,axis=3).mean((0,1))).round(4).tolist())
    if motion:
        z = np.vstack(motion)
        for low,high in ((.5,1),(1,3),(3,6),(6,12),(12,25)):
            samples = z[(z[:,0]>=low)&(z[:,0]<high),1:]
            if len(samples)>=25:
                result['speed'].append(dict(low=low,high=high,n=len(samples),
                                            lag=np.median(samples[:,:2],axis=0).round(4).tolist(),
                                            cross=np.median(samples[:,2:],axis=0).round(4).tolist()))
    return result


def validated(traces, version):
    """At a gap, the device retains state that cannot be reconstructed from a CSV.

    Try one longer, fixed warmup (four 256-frame time constants) on *every*
    segment. Never remove individual outliers or choose the better A/B result.
    Preserve the original check even when the second check passes.
    """
    initial = check_replay(traces,version)
    if initial['worst']<=1 or initial['n']<200:
        return summarize(traces,version),traces
    skip = LONG_WARMUP-WARMUP
    trimmed = [(m[skip:],raw[skip:],out[skip:]) for m,raw,out in traces if len(m)>skip]
    try:
        result = summarize(trimmed,version,LONG_WARMUP)
    except ValueError as exc:
        raise ValueError(f'После {WARMUP} отсчётов совпало {initial["exact"]}/{initial["n"]}, '
                         f'максимальная ошибка {initial["worst"]} ед. {exc}') from exc
    result['first_check'] = initial
    return result,trimmed


def compare(m, version):
    with tempfile.TemporaryDirectory(prefix='mini7-compare-') as tmp:
        exe = build_replay(tmp)
        with redirect_stdout(io.StringIO()):
            traces = paired(m,exe,warmup=WARMUP,version=version)
        result,traces = validated(traces,version)
        result['corrections'] = corrections(exe,traces)
        return result
