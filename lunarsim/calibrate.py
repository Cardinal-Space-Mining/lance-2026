"""Estimate angular return rates from LANCE PointCloud2 MCAPs."""
import argparse
import numpy as np
from mcap.reader import make_reader


def points(path,n):
    with open(path,'rb') as f:
        reader=make_reader(f)
        for i,(_,_,msg) in enumerate(reader.iter_messages(topics=['/multiscan/lidar_scan'])):
            if i>=n: break
            # CDR little-endian PointCloud2 from LANCE driver, 52 bytes per point.
            b=msg.data
            count=int.from_bytes(b[32:36],'little')
            if len(b)!=364+52*count:
                raise ValueError((len(b),count,b[304:365]))
            arr=np.frombuffer(b[360:-4],'<u4').reshape(count,13)
            yield np.c_[arr[:,:7].view('<f4'),arr[:,7],arr[:,10]+arr[:,11].astype(float)*2**32]


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('recording')
    ap.add_argument('--scans',type=int,default=200)
    args=ap.parse_args()
    scans=list(points(args.recording,args.scans))
    s=scans[0]
    if len(s)!=5040: raise ValueError("expected KSC 14-layer profile")
    t=(s[:,8]-s[:,8].min())*1e-6
    print("sweep seconds",t.max(),"layers",np.unique(s[:,7]))
    r=np.stack([q[:,4] for q in scans])
    print("valid returns p10/50/90",np.percentile((r>0).sum(axis=1),[10,50,90]))
    print("range p10/50/90",np.percentile(r[r>0],[10,50,90]))
    # Stable, near-field returns only. Reject any slots with intermittent misses.
    self_hits=(np.ptp(r,axis=0)<.04)&(r.min(0)>.05)&(r.max(0)<.55)
    print("static occluders",self_hits.sum())
    np.savez_compressed("ksc136.npz",angles=s[:,5:7],layer=s[:,7],time=t,
                        housing=np.where(self_hits,np.median(r,axis=0),0),
                        dropout=np.array([np.mean(r[:,s[:,7]==i]==0) for i in np.unique(s[:,7])]))
