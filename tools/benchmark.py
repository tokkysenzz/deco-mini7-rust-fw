"""Run both real Rust implementations on common synthetic inputs. Requires numpy and rustc."""
from pathlib import Path
import subprocess
import sys
import tempfile
import numpy as np

def build_replay(dest):
    exe=Path(dest).resolve()/("replay.exe" if sys.platform=="win32" else "replay")
    subprocess.run(["rustc","--edition=2024","-O",str(Path(__file__).with_name("replay.rs").resolve()),"-o",str(exe)],check=True,cwd=dest)
    return exe

def replay(exe,xy,include_v35=False):
    r=subprocess.run([str(exe)]+(['--v35'] if include_v35 else []),input=np.asarray(xy,dtype="<u2").tobytes(),stdout=subprocess.PIPE,check=True)
    return np.frombuffer(r.stdout,dtype="<u2").reshape(-1,3 if include_v35 else 2,2).astype(float)

def noise(n,kind,seed):
    t=np.arange(n)
    rng=np.random.default_rng(seed)
    z=rng.normal(size=(n,2))
    if kind=="quiet": return z*[3,4]
    if kind=="nominal": return z*[6,8]
    if kind=="strong": return z*[10,12]
    if kind=="correlated": return (z+np.roll(z,1,axis=0)*.35)*[8,9]
    if kind=="tone": return z*[5,6]+np.sin(t[:,None]*2*np.pi*.25146+[.1,.46])*[6,10] + (-1.)**t[:,None]*[4,6]
    if kind=="slow tone": return z*[6,8]+np.sin(t[:,None]*2*np.pi*.0575+[.1,.46])*[6,10] + (-1.)**t[:,None]*[4,6]
    raise ValueError(kind)

def benchmark(exe):
    series={}
    def add(key,x):
        series[key]=x
    for v in [.25,.5,1,2,3,4,5,8,10,20,40,80]:
        add(("line",v),np.clip(np.arange(460)-160,0,240)[:,None]*np.array([[v,0.]]))
    for step in [4,8,12,16,20,32,50,100,200]:
        add(("step",step),(np.arange(360)>=160)[:,None]*np.array([[step,0.]]))
    for kind in ["quiet","nominal","strong","correlated","tone","slow tone"]:
        add(("static",kind),noise(120000,kind,827))
    for v in [1,2,3,5,8,12,20,35]:
        w=.01
        t=np.arange(36000)
        clean=np.stack((np.sin(t*w),np.cos(t*w)),axis=-1)*v/w
        add(("circle",v),clean+noise(len(t),"nominal",822))
    # Every trace is a fresh proximity. No acceleration or noise is shared across resets.
    raw=np.vstack([np.vstack((np.round(x)+[12000,10000],[65535,65535])) for x in series.values()])
    out=replay(exe,raw)-[12000,10000]
    i=0
    print("Every pair is [v36, v37]. Units are counts and frames at 1000 Hz.")
    for (kind,v),x in series.items():
        r=out[i:i+len(x)]
        i+=len(x)+1
        if kind=="line":
            err=x[:,0,None]-r[:,:,0]
            print(kind,v,"lag",(err[340:400].mean(0)/v).round(3),"peak error",err.max(0),"overshoot",np.maximum(0,-err[400:].min(0)))
        if kind=="step":
            y=r[160:,:,0]
            def first_hit(fraction):
                hits=y>=v*fraction
                return np.where(hits.any(0),np.argmax(hits,axis=0)+1,np.nan)
            print(kind,v,"t50",first_hit(.5),"t90",first_hit(.9),"overshoot",np.maximum(0,y.max(0)-v))
        if kind=="static":
            radius=np.linalg.norm(r[300:],axis=2)
            print(kind,v,"rms",np.sqrt((radius**2).mean(0)).round(3),"p99.9",np.percentile(radius,99.9,axis=0).round(3),"max",radius.max(0).round(3))
        if kind=="circle":
            clean=x-noise(len(x),"nominal",822)
            vel=np.diff(clean,axis=0)[599:]/v
            err=clean[600:,None,:]-r[600:]
            radial=np.linalg.norm(r[600:],axis=2)-v/.01
            print(kind,v,"lag",((err*vel[:,None,:]).sum(2).mean(0)/v).round(3),"radial std",radial.std(0).round(3),"rmse",np.sqrt((err**2).sum(2).mean(0)).round(3))
if __name__=="__main__":
    with tempfile.TemporaryDirectory(prefix="mini7-bench-") as tmp:
        benchmark(build_replay(tmp))
