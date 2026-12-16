"""Check sensor distributions against a later KSC recording window."""
import argparse
from itertools import islice
import numpy as np
from calibrate import points

p=argparse.ArgumentParser(description=__doc__)
p.add_argument("recording")
p.add_argument("runs",nargs='+')
p.add_argument("--skip",type=int,default=5000)
p.add_argument("--count",type=int,default=500)
args=p.parse_args()


def report(name,r):
    if not len(r): raise ValueError('no scans')
    q=[10,50,90]
    print(name,'rotations',len(r),'valid returns',np.percentile((r>0).sum(axis=1),q),
          'range (m)',np.percentile(r[r>0],q).round(3))


real=np.stack([s[:,4] for s in islice(points(args.recording,args.skip+args.count),args.skip,None)])
report('KSC',real)
for run in args.runs:
    with np.load(run+'/raw.npz') as data:
        ptr=data['scan_ptr']
        r=np.zeros((len(ptr)-1,len(data['beams'])),np.float32)
        r[np.repeat(np.arange(len(r)),np.diff(ptr)),data['beam']]=np.linalg.norm(data['pts_mm'],axis=1)/1000
        report(run,r)
