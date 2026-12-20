"""Reproducible virtual flick and correction trials on two recorded noise backgrounds.

The stationary reference and imposed movement are synthetic. This measures the
two Rust filters, not physical hand-to-display latency. Requires the original
v35 paired CSV, which is not included in the source archive.
"""
import argparse
from pathlib import Path
import tempfile

import numpy as np
from scipy.ndimage import gaussian_filter1d

from analyze import split_pairs
from benchmark import build_replay, replay
from game_proxy import recording

COUNT, N, START = 60, 448, 300
SIZES = np.array([4, 8, 12, 20])


def trials(exe, xy, seed):
    # Reuse the same 60 residual windows for both filters, both starting
    # states and every amplitude. Samples within a block can overlap.
    z = xy - gaussian_filter1d(xy, sigma=25, axis=0)
    rng = np.random.default_rng(seed)
    offsets = rng.integers(len(z)-N, size=COUNT)
    noise = np.stack([z[q:q+N] for q in offsets])
    alpha = rng.uniform(-np.pi, np.pi, size=COUNT)[:,None,None]
    forward = np.concatenate((np.cos(alpha),np.sin(alpha)),axis=2)
    sideways = np.concatenate((-np.sin(alpha),np.cos(alpha)),axis=2)
    t = np.arange(N)
    origin = [13500.,11100.]
    progress = .5-.5*np.cos(np.clip((t-(START-58))/34,0,1)*np.pi)
    start = np.stack([np.broadcast_to(origin,noise.shape),
                      origin-950*(1-progress)[None,:,None]*forward])
    ramp = np.clip((t-START+1)/5,0,1)
    clean = start[:,None]+np.r_[0,SIZES][None,:,None,None,None]*sideways*ramp[None,:,None]
    data = np.round(clean+noise)
    if not ((data>=0) & (data<=[35560,22219])).all():
        raise ValueError('Trial outside calibrated range')
    buf = np.full((*data.shape[:-2],N+1,2),65535,dtype=np.uint16)
    buf[...,:N,:] = data
    # Dimensions: two starts, five amplitudes, 60 draws, time, build, axis.
    y = replay(exe,buf).reshape(*buf.shape[:-1],2,2)[:,:,:,START:-1]
    error = y-clean[:,:,:,START:,None,:]
    along = (error*forward[:,:,None,:]).sum(-1)
    # A correction is perpendicular to the earlier flick. Cross-track error
    # for the correction is the component parallel to that earlier flick.
    cross = np.sqrt(np.mean(along[:,1:,:,:30]**2,axis=(2,3)))
    total = np.sqrt(np.mean((error[:,1:,:,:30]**2).sum(-1),axis=(2,3)))
    idle = np.sqrt(np.mean((error[:,0]**2).sum(-1),axis=(1,2)))
    delta = ((y[:,1:]-y[:,:1])*sideways[:,:,None,:]).sum(-1)
    hits = delta >= .5*SIZES[None,:,None,None,None]
    held = np.lib.stride_tricks.sliding_window_view(hits,5,axis=3).all(-1)
    times = np.where(held.any(3),held.argmax(3)+1,N-START+1)
    return cross, total, idle, times


def run(csv):
    p = recording(csv,'b9cb1ca54f502492aba80f8e97d1ff075d3c4fd3f7e8274592f731116b26a7fc')
    raw, exact, segments = split_pairs(p,35)
    outputs = []
    with tempfile.TemporaryDirectory(prefix='mini7-micro-') as tmp:
        exe = build_replay(tmp)
        for lo,hi,seed in [(3000,12000,415),(76100,86000,825)]:
            if not exact[lo:hi].all() or not any(a<=lo and b>=hi for a,b in segments):
                raise ValueError(f'Background {lo}..{hi} is incomplete')
            outputs.append(trials(exe,raw[lo:hi].astype(float),seed))
    cross,total,idle,times = (np.stack(series) for series in zip(*outputs))
    print('Simulation only. Each pair is [v36, v37]. 2 x 60 trials per start and size.')
    print('950-count raised cosine over 34 frames, rest 24, then a five-frame perpendicular move.')
    print('First 30 frames: RMS error in counts averaged across the two backgrounds.')
    for j,label in enumerate(['rest','after-flick']):
        print(label,'without correction, RMS over 148 frames',idle[:,j].mean(0).round(3))
        for i,size in enumerate(SIZES):
            q = times[:,j,i].reshape(-1,2)
            half = np.quantile(q,.5,axis=0,method='inverted_cdf')
            print(label,'size',size,'cross',cross[:,j,i].mean(0).round(3),
                  'total',total[:,j,i].mean(0).round(3),
                  '5-in-row median (149 = censored)',half,'misses',(q>N-START).sum(0))
    print('After flick, mean of 8 cross-track RMS values',cross[:,1].mean((0,1)).round(4))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv',type=Path,help='capture.csv')
    run(parser.parse_args().csv)
