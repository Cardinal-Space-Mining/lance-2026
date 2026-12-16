"""Shared ray geometry and sensor responses. Optical coordinates right, down, forward."""
import os
import cuda_backend
from pathlib import Path
import numpy as np
from scipy.ndimage import map_coordinates
from scipy.spatial.transform import Rotation
from arena import LIB,I,D,P,CELL,rotation,box,Geometry

LIB.trace.argtypes=[I,I,I,D,D,P,P,P,I,P,P,P,P,P,I,P,P,P,P,P]
LIB.trace.restype=None
LIDAR=np.array([.5156,0,.5691])
CAM=np.array([.575,0,.69])
LR=rotation(0,np.deg2rad(20),np.pi)
CR=rotation(0,np.deg2rad(20))@np.array([[0,0,1],[-1,0,0],[0,-1,0]])
THREADS=min(8,os.cpu_count() or 1)


def transform(R,t):
    T=np.eye(4)
    T[:3,:3],T[:3,3]=R,t
    return T


def rays136():
    angles=[-22.2,-17.2,-12.3,-7.3,-2.5,0,2.2,7,12.9,17.2,21.8,26.6,31.5,34.2,36.7,42.2]
    starts=[0,10.75,13.625,344.625,13.25,347.125,10,359.125,
            180,190.625,193.5,164.625,193.25,167.125,190,179.125]
    rows=[]
    for i,(a,e) in enumerate(zip(starts,angles)):
        fast=i%8==5
        k=np.arange(2880 if fast else 360)
        tick=k if fast else k*8+i%8
        az=np.deg2rad(a-k*(.125 if fast else 1))
        el=np.deg2rad(e)
        rows.append(np.c_[tick,k*0+i,np.cos(az)*np.cos(el),np.sin(az)*np.cos(el),k*0+np.sin(el)])
    beam=np.vstack(rows)
    return beam[np.argsort(beam[:,0],kind='stable')]


def measured():
    with np.load(Path(__file__).with_name("ksc136.npz")) as data:
        az,el=data["angles"].T
        b=np.c_[data["time"]*20,data["layer"],np.cos(az)*np.cos(el),
                np.sin(az)*np.cos(el),np.sin(el)]
        drop=data["dropout"][np.unique(data["layer"],return_inverse=True)[1]]
        return b,data["housing"],drop


KSC,HOUSING,DROP=measured()
NOMINAL=rays136()
NOMINAL[:,0]/=2880


class Scene:
    def __init__(self,a,robot=True):
        self.a=a
        self.cad=None
        self.height=np.ascontiguousarray(a.z,np.float32)
        self.labels=a.labels()
        g=Geometry()
        g.solids=a.geom.solids.copy()
        g.planes=a.geom.planes.copy()
        if robot:
            for pos,size in [((-.15,0,.25),(.95,.5,.38)),((.48,0,.12),(.35,.29,.24)),
                             ((0,.316,.095),(.88,.096,.19)),((0,-.316,.095),(.88,.096,.19)),
                             ((.4,0,.47),(.22,.12,.07))]:
                g.add(box(pos,size)@a.R.T+a.base,8)
        self.objects=np.array(g.solids,float)
        self.planes=np.array(g.planes,float)

    def trace(self,origin,d,lights=None):
        d=np.ascontiguousarray(d,float)
        if d.ndim!=2 or d.shape[1]!=3 or not np.isfinite(d).all():
            raise ValueError("expected an N by 3 array of finite directions")
        if lights is not None and np.shape(lights)!=(3,3):
            raise ValueError("expected three light positions")
        o=np.ascontiguousarray(np.broadcast_to(origin,d.shape),float)
        if not np.isfinite(o).all():
            raise ValueError("expected finite ray origins")
        n=len(d)
        out=np.empty((n,5))
        shade=np.zeros(n)
        h,w=self.height.shape
        if lights is not None: lights=np.ascontiguousarray(lights,float)
        if cuda_backend.current():
            cuda_backend.current().trace(self,o,d,out,lights,shade)
        else:
            LIB.trace(w,h,len(self.objects),CELL,float(self.height.max())+.001,
                      self.height.ctypes.data,self.objects.ctypes.data,self.planes.ctypes.data,
                      n,o.ctypes.data,d.ctypes.data,out.ctypes.data,
                      lights.ctypes.data if lights is not None else None,shade.ctypes.data,THREADS,
                      self.a.nodes.ctypes.data if len(self.a.tris) else None,self.a.tris.ctypes.data,
                      *([x.ctypes.data for x in self.cad] if self.cad else [None]*3))
        r=out[:,0]
        xyz=o+d*r[:,None]
        ix=np.clip(np.rint(xyz[:,0]/CELL).astype(int),0,w-1)
        iy=np.clip(np.rint(xyz[:,1]/CELL).astype(int),0,h-1)
        ids=out[:,4].astype(np.uint16)
        cls=np.where(ids>=100,2,ids).astype(np.uint8)
        self.materials=ids
        cls[(ids>=8)&(ids<100)]=8
        ground=ids==1
        cls[ground]=self.labels[iy[ground],ix[ground]]
        return r,xyz,out[:,1:4],cls,np.where(ids>=100,ids-99,0),shade,(iy,ix)


def scan(scene,previous,rng,clean=False,nominal=False):
    a=scene.a
    # Pose interpolated across the 50 ms sweep, ending at camera exposure.
    R0,t0=previous
    beams=NOMINAL if nominal else KSC
    f=beams[:,0]
    rv=Rotation.from_matrix(a.R@R0.T).as_rotvec()
    R=Rotation.from_rotvec(f[:,None]*rv).as_matrix()@R0
    o=t0+f[:,None]*(a.base-t0)+R@LIDAR
    d=np.einsum('nij,nj->ni',R,beams[:,2:]@LR.T)
    r,xyz,n,c,inst,_,_=scene.trace(o,d)
    incidence=np.clip(-np.sum(n*d,axis=1),0,1)
    if not nominal:
        own=(HOUSING>0)&(HOUSING<r)
        r[own]=HOUSING[own]
        c[own],inst[own],incidence[own]=8,0,.9
        xyz[own]=o[own]+d[own]*r[own,None]
    signal=np.sqrt(incidence)/ (1+.035*r*r)
    valid=(c!=0)&(r>=.05)
    measured=r.copy()
    if not clean:
        valid&=rng.random(len(r))<1-(.04 if nominal else DROP)*(.8+.6*(1-signal))
        measured+=rng.normal(0,.004+.009*(1-signal))
        signal+=rng.normal(0,.025,len(r))
    return dict(beam=np.flatnonzero(valid).astype(np.uint16),
                pts_mm=np.rint(beams[valid,2:]*measured[valid,None]*1000).astype(np.int32),
                intensity=signal[valid].clip(0,1).astype('f'),
                truth_xyz=xyz[valid].astype('f'),semantic=c[valid],instance=inst[valid])


def intrinsics(width,height,fov):
    f=width/(2*np.tan(np.deg2rad(fov)/2))
    return np.array([[f,0,(width-1)/2],[0,f,(height-1)/2],[0,0,1]])


def camera(scene,K,width,height,rng,clean=False,view=None):
    a=scene.a
    R,o=(a.R@CR,a.base+a.R@CAM) if view is None else view
    light_rng=np.random.default_rng([a.seed,21])
    lights=np.array([[1.3,4.,2.58],[5.,1.,2.58],[5.6,4.,2.58]])
    lights[:,:2]+=light_rng.uniform(-.55,.55,(3,2))
    if cuda_backend.current():
        data=cuda_backend.current().render(scene,K,width,height,R,o,lights,light_rng,rng,clean)
        return dict(**data,T_world_camera=transform(R,o),K=K)
    v,u=np.indices((height,width))
    d=np.c_[u.ravel(),v.ravel(),np.ones(u.size)]@np.linalg.inv(K).T
    norm=np.linalg.norm(d,axis=1)
    rays=d/norm[:,None]@R.T
    r,p,n,c,inst,e,ij=scene.trace(o,rays,lights)
    # Spatially anchored pigment and fine grain. Never paint class masks into soil.
    x,y,z=p.T
    # Hash world-space grains so texture is stable across camera poses.
    key=np.floor(x*840)+np.floor(y*840)*7123+np.floor(z*840)*41921
    grain=(np.sin(key*12.9898)*43758.5453)%1-.5
    albedo=map_coordinates(a.color,[y/CELL,x/CELL],order=1,mode='nearest')*(1+.23*grain)
    rgb=albedo[:,None]*[.270,.272,.245]
    rock=c==2
    pigments=light_rng.uniform(.13,.39,(len(a.rocks)+1,1))*light_rng.uniform(.86,1.1,(len(a.rocks)+1,3))
    # Object-space mineral bands, mottling and fine flecks.
    q=p[rock]
    bands=np.sin(q@[93.,-71.,173.]+1.7*np.sin(q@[42.,23.,-28.]))
    flecks=.08*np.sin(q@[172.,214.,49.])*np.cos(q@[267.,-110.,90.])
    mineral=1+.27*grain[rock]+flecks+.085*bands+.14*np.maximum(bands,0)**12
    rgb[rock]=pigments[inst[rock]]*mineral[:,None]
    wall=c==7
    ribs=(np.cos(43*(x+y))*.034+.32)*(1+.025*grain)
    rgb[wall]=ribs[wall,None]*[.82,.9,1]
    rgb[wall&(z<.28)]=[.085,.09,.083]
    rgb[wall&(z>2.65)]=[.62,.64,.62]
    materials=np.array([[.042,.05,.06],[.55,.60,.64],[.9,.265,.026],
                        [.85,.023,.01],[.065,.18,.25],[.14,.16,.18],[.248,.226,.19]])
    if scene.cad:
        materials=np.vstack([materials,np.zeros(3),scene.cad[2][9:]])
    body=c==8
    rgb[body]=materials[scene.materials[body]-8]
    # Broad contact shading from the terrain horizon on two spatial scales.
    soil=(c==1)|((c>=3)&(c<=6))
    from scipy.ndimage import gaussian_filter
    cavity=sum(np.maximum(0,gaussian_filter(a.z,r)-a.z)/(.01*r) for r in (3,13))
    e[soil]*=np.exp(-.86*cavity[ij][soil])
    linear=rgb*e[:,None]*light_rng.uniform(.86,1.14)
    if not clean:
        linear+=rng.normal(size=linear.shape)*(.003+.012*np.sqrt(linear))
    image=np.rint(255*np.clip(linear,0,1)**(1/2.2)).astype('uint8')
    return dict(rgb=image.reshape(height,width,3),depth=np.where(c,r/norm,0).astype('f').reshape(height,width),
                semantic=c.reshape(height,width),instance=inst.reshape(height,width),
                T_world_camera=transform(R,o),K=K)
