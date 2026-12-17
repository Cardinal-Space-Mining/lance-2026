"""KSC soil columns, rigid obstacles and tracked vehicle."""
import ctypes as ct
import cuda_backend
from chassis import AXLES, Chassis, underside
from geology import weather, tree
from pathlib import Path
import numpy as np
from scipy.ndimage import zoom, map_coordinates, gaussian_filter
from scipy.spatial import ConvexHull
from scipy.spatial.distance import pdist
from scipy.spatial.transform import Rotation

LIB = ct.CDLL(str(Path(__file__).with_name("trace.so")))
I,D,P = ct.c_int,ct.c_double,ct.c_void_p
LIB.slump.argtypes = [I,I,D,P,P,P,I,D]
LIB.slump.restype = None
CELL = .01
W,H = 6.88,5.
RATIO = 1450/1800
AREA = CELL**2
FLOOR = -.45
CLASSES = ['miss','soil','rock','crater','trench','pile','track','structure','robot']
Y,X = np.mgrid[:501,:689]*CELL


def field(rng, scale):
    a = rng.normal(size=(round(H/scale)+1,round(W/scale)+1))
    return zoom(a, np.divide(X.shape,a.shape), order=3)


def rotation(yaw, pitch=0, roll=0):
    return Rotation.from_euler('ZYX',[yaw,pitch,roll]).as_matrix()


def box(center,size):
    return np.indices((2,2,2)).reshape(3,-1).T*size + np.array(center)-np.array(size)/2


class Geometry:
    def __init__(self):
        self.solids, self.planes = [], []

    def add(self,v,ident):
        hull=ConvexHull(v)
        planes=np.unique(hull.equations,axis=0)
        k=len(self.planes)
        self.planes.extend(planes)
        self.solids.append([*v.min(0),*v.max(0),k,k+len(planes),ident])
        return hull


class Arena:
    track_mobility = .85  # Fraction of the material entrained by a loaded shoe.

    def __init__(self,seed=7,roughness=1,features=None):
        rng=np.random.default_rng(seed)
        self.seed=seed
        self.geom=Geometry()
        self.start=np.array([1.,3.65,0.])
        self.z=roughness*sum(field(rng,s)*a for s,a in
                             [(1.,.021),(.29,.009),(.072,.004),(.022,.0018),(.01,.0009)])
        self.loose=np.clip(.024+.021*field(rng,.45),.003,.095)
        self.loose+=.07*np.exp(-((X-1.85)**2+(Y-3.5)**2)/.17)
        self.color=np.clip(1+.045*field(rng,.065)+.04*field(rng,.35)+.06*field(rng,.01),.72,1.3)
        self.craters=np.zeros_like(X,bool)
        self.trenches=np.zeros_like(X,bool)
        self.tracks=np.zeros_like(X,bool)
        self.fixed=np.zeros_like(X,bool)
        self.rocks=[]
        self.pits=[]
        self.outlines=[]
        self.barriers=[]
        for center,size in [((-.05,2.5,1.2),(.1,H,3)),((W+.05,2.5,1.2),(.1,H,3)),
                            ((W/2,-.05,1.2),(W,.1,3)),((W/2,H+.05,1.2),(W,.1,3)),
                            ((3.42,2.48,1.25),(.36,.36,3)),((3.44,1.15,.13),(.52,2.3,.42)),
                            ((3.44,2.5,2.72),(7,5.2,.04))]:
            self.geom.add(box(center,size),7)
        self.fixed[(X>=3.18)&(X<=3.70)&(Y<=2.66)]=True
        # Remnant ridges from earlier passes and raking.
        for _ in range(7):
            x,y,a=rng.uniform([0,0,0],[W,H,np.pi])
            u,v=local(X-x,Y-y,a)
            r=np.abs(np.abs(v)-.316)
            self.z+=roughness*np.exp(-(u/1.1)**4)*(
                .004*np.exp(-((r-.065)/.022)**2)-
                (.005+.003*np.cos(105*u))*np.exp(-(r/.05)**4))
        if features is None:
            features=[]
            for kind in ['rock','pit','rock','pit','rock','pit','rock','rock']:
                for _ in range(500):
                    x,y=rng.uniform([2.92,.5],[6.38,4.5])
                    if x<4.12 and y<3.14 or x>4 and y<1.9: continue
                    if any(np.hypot(x-f[1],y-f[2])<.86 for f in features): continue
                    features.append([kind,x,y])
                    break
                else: raise RuntimeError("layout placement failed")
        for f in features:
            kind,x,y,*args=f
            if kind=='pit':
                radius,depth=args or [rng.uniform(.23,.39),rng.uniform(.08,.19)]
                u,v=local(X-x,Y-y,rng.uniform(0,6.28))
                a=np.arctan2(v,u)
                edge=radius*(1+.08*np.sin(3*a)+.05*np.cos(5*a))
                aspect=rng.uniform(.74,1.08)
                r=np.hypot(u,v/aspect)/edge
                self.z-=depth*np.maximum(0,1-r**2)**1.45*(1+.35*u/radius)
                self.craters|=r<1
                self.pits.append(dict(x=x,y=y,diameter=radius*2,depth=depth))
                ring=(r<1)&(r>.92)
                pts=np.c_[X[ring],Y[ring]]
                self.outlines.append(dict(x=x,y=y,vertices=pts[ConvexHull(pts).vertices].tolist()))
            elif kind=='trench':
                # Center, length along axis, lip-to-lip width, depth and yaw.
                length,width,depth,yaw=args
                if min(length,width,depth)<=0 or depth>.35:
                    raise ValueError('invalid trench dimensions')
                u,v=local(X-x,Y-y,yaw)
                margin=np.minimum(length/2-abs(u),width/2-abs(v))
                bank=min(1.15*depth,.45*min(width,length))
                self.z-=depth*np.clip(margin/bank,0.,1.)
                self.trenches|=margin>0
            elif kind=='rock':
                self.rock(rng,x,y,*args)
            else: raise ValueError(kind)
        # Break up the grid with clods, partly embedded gravel and worn boot marks.
        detail=np.random.default_rng([seed,402])
        for _ in range(1250):
            j,i=detail.integers([6,6],[495,683])
            patch=np.s_[j-5:j+6,i-5:i+6]
            r=detail.uniform(.009,.034)
            d2=((X[patch]-i*CELL)**2+1.4*(Y[patch]-j*CELL)**2)/r**2
            self.z[patch]+=roughness*detail.uniform(.003,.016)*np.maximum(0,1-d2)**.65
        for _ in range(24):
            i,j=detail.integers([20,20],[669,481])
            patch=np.s_[j-19:j+20,i-19:i+20]
            u,v=local(X[patch]-i*CELL,Y[patch]-j*CELL,detail.uniform(0,6.28))
            t=(u/.14)**4+(v/.052)**4
            self.z[patch]+=roughness*(.002*np.exp(-((t-1)/.5)**2)-
                .008*(t<1)*(.65+.35*np.cos(208*u+105*abs(v))))
        self.nodes,self.tris=tree(self.rocks)
        self.initial=self.z.copy()
        self.hopper=0. # kg
        self.pose=self.start.copy()
        self.travel=np.zeros(2)
        self.attitude()
        self.original_mass=self.mass()
        # Maximum loading experienced by each patch since its last disturbance.
        self.peak=np.zeros_like(self.z)

    def rock(self,rng,x,y,length=None,width=None,height=None,style=None):
        style=style or rng.choice(['slab','block','split','rounded'])
        automatic = length is None and width is None and height is None
        length=length or rng.uniform(.29,.435)
        width=width or length*rng.uniform(.57,1.)
        height=height or length*rng.uniform(*((.22,.42) if style=='slab' else (.46,.78)))
        yaw=rng.uniform(-np.pi,np.pi)
        z=self.z[round(y/CELL),round(x/CELL)]-height*rng.uniform(.06,.32)
        parts=[]
        for side in ([-1,1] if style=='split' else [0]):
            n={'rounded':52,'split':14,'block':17,'slab':22}[style]
            p=rng.normal(size=(n,3))
            p/=np.linalg.norm(p,ord=2 if style=='rounded' else 5,axis=1)[:,None]
            p*=rng.uniform(.79,1.12,(n,1))
            p=(p-p.min(0))/np.ptp(p,axis=0)
            p[:,:2]-=.5
            if side:
                p[:,0]=.61*p[:,0]+side*.20
                p[:,1]+=side*.09
                p[:,2]*=rng.uniform(.7,1.1)
            p[:,2]+=.22*p[:,0]-.12*p[:,1]
            detail_rng=np.random.default_rng([self.seed,len(self.rocks),side+1,392])
            p,faces=weather(p,detail_rng,style)
            v=p*[length,width,height]@rotation(yaw).T+[x,y,z]
            parts.append((v,faces))
        # A tilted or split stone can extend past its nominal dimensions.
        # Bound the complete mesh before building collision and sensor data.
        if automatic:
            vertices = np.vstack([v for v,_ in parts])
            footprint = vertices[ConvexHull(vertices[:,:2]).vertices,:2]
            span = pdist(footprint).max()
            floor = self.z[round(y/CELL),round(x/CELL)]
            exposed = vertices[:,2].max()-floor
            plan_scale = min(1.,.445/span)
            vertical_scale = min(1.,.225/max(.001,exposed))
            for v,_ in parts:
                v[:,:2] = [x,y]+(v[:,:2]-[x,y])*plan_scale
                v[:,2] = floor+(v[:,2]-floor)*vertical_scale
        for v,_ in parts:
            poly=v[ConvexHull(v[:,:2]).vertices,:2]
            self.barriers.append(poly)
            x0,y0=np.floor(poly.min(0)/CELL).astype(int).clip(0)
            x1,y1=np.ceil(poly.max(0)/CELL).astype(int)
            patch=np.s_[y0:y1+1,x0:x1+1]
            self.fixed[patch]|=inside(poly,X[patch],Y[patch])
        self.rocks.append((style,parts))

    def mass(self):
        return ((self.z-FLOOR)-(1-RATIO)*self.loose).sum()*1800*AREA+self.hopper

    def labels(self):
        a=np.ones_like(self.z,np.uint8)
        a[self.craters]=3
        a[self.trenches]=4
        a[self.tracks]=6
        a[self.z-self.initial<-.03]=4
        a[self.z-self.initial>.03]=5
        return a

    def attitude(self,dt=None):
        # Explicit calls reset the suspension after a teleport or scene edit.
        if dt is None:
            self.cut_depth=0.
            self.chassis=Chassis(self)
        else:
            self.chassis.advance(self,dt)
        dx,dy=self.grade
        self.R=rotation(self.pose[2],-np.arctan(dx),np.arctan(dy/np.hypot(1,dx)))

    def collision(self,pose):
        """Three plan-view sections from the LANCE CAD, with a small clearance."""
        x,y,a=pose
        # Narrower rear overhang and cutter leave room to turn around rock edges.
        sections=((-0.65,-.50,.31),(-.50,.47,.365),(.47,.60,.235))
        corners=np.array([(u,v) for lo,hi,b in sections for u in (lo,hi) for v in (-b,b)])
        corners=corners@rotation(a)[:2,:2].T+[x,y]
        if np.any(corners<.01) or np.any(corners>[W-.01,H-.01]): return 'wall'
        j,i=np.round(corners[:,::-1]/CELL).astype(int).T
        s=np.s_[j.min():j.max()+1,i.min():i.max()+1]
        mask=self.fixed[s]
        if not mask.any(): return ''
        xx,yy=X[s][mask],Y[s][mask]
        u,v=local(xx-x,yy-y,a)
        for lo,hi,b in sections:
            inside=(u>=lo)&(u<=hi)&(abs(v)<=b)
            if inside.any():
                divider=(xx>=3.18)&(xx<=3.70)&(yy<=2.66)
                return 'divider' if (inside&divider).any() else 'rock'
        return ''

    def blocked(self,pose):
        return bool(self.collision(pose))

    @staticmethod
    def belts(u,v):
        return (abs(abs(v)-.316)<.060)&(u>-.448)&(u<.465)

    def slump_mask(self,patch,cut):
        # Keep avalanching soil out of occupied space. Only seal columns
        # near the surface, so a hanging track can still bridge a flowing bank.
        if abs(self.chassis.speed)+abs(self.chassis.turn)>.001:
            return None
        x,y,yaw=self.pose
        u,v=local(X[patch]-x,Y[patch]-y,yaw)
        close=self.base[2]+self.grade[0]*u+self.grade[1]*v-self.z[patch]<.035
        occupied=self.belts(u,v)
        if not cut:
            occupied|=(abs(u-.515)<.075)&(abs(v)<.15)
        return self.fixed[patch]|(close&occupied)

    def clear_soil(self,cut):
        """Resolve residual overlap after the last slump, including rigid belt ends."""
        x,y,yaw=self.pose
        i,j=round(x/CELL),round(y/CELL)
        patch=np.s_[max(0,j-84):j+85,max(0,i-84):i+85]
        u,v=local(X[patch]-x,Y[patch]-y,yaw)
        z,L,peak=self.z[patch],self.loose[patch],self.peak[patch]
        fixed=self.fixed[patch]
        plane=self.base[2]+self.grade[0]*u+self.grade[1]*v
        # The joint cannot jump to commanded depth through uncut soil. Let
        # the rate-limited cutter open space before lowering the assembly.
        if cut:
            teeth=(abs(u-.515)<.105)&(abs(v)<.15)&~fixed
            available=plane[teeth]+4.6*(u[teeth]-.515)**2-z[teeth]
            self.cut_depth=float(np.clip(available.min(initial=cut),0,cut))
        limit=underside(u,v,self.cut_depth)
        if self.cut_depth:
            teeth=(abs(u-.515)<.105)&(abs(v)<.15)
            limit[teeth]=np.minimum(limit[teeth],4.6*(u[teeth]-.515)**2-self.cut_depth)
        # Include the curved return ends beyond the pressure footprints. Keep
        # a small compliance allowance at the shoes to avoid shaving a new
        # layer off on every static suspension update.
        belt=self.belts(u,v)
        end=np.maximum(0,abs(u[belt])-.165)
        limit[belt]=np.minimum(limit[belt],.002+.038*end)
        overlap=np.where(fixed,0.,z-plane-limit)
        # Deep banks lift the chassis before shallow intrusions yield.
        lift=max(0.,(overlap-np.minimum(L,.04)).max()-.028)
        if lift:
            self.chassis.q[0]+=lift
            self.base[2]+=lift
            self.chassis.rate[0]=max(0.,self.chassis.rate[0])
        depth=np.clip(overlap-lift,0.,np.maximum(0.,z-FLOOR))
        if not depth.any(): return
        # Spread displaced soil into nearby open columns. A normalized filter
        # conserves mass even when the receiving band meets a rock or wall.
        loose=np.minimum(depth,L)
        fill=loose+(depth-loose)/RATIO
        open_soil=(~fixed)&~belt&(overlap-lift<-.035)
        if not open_soil.any(): return
        heap=gaussian_filter(fill,6,mode='constant')*open_soil
        if not heap.any():
            heap=open_soil.astype(float)
        heap*=fill.sum()/heap.sum()
        # An adjacent plate may have limited headroom. Send any excess
        # beyond the footprint instead of reintroducing an intersection.
        excess=np.maximum(0.,heap+overlap-lift)
        excess[~open_soil]=0.
        if excess.any():
            outside=(~fixed)&np.isinf(limit)
            if outside.any():
                spread=gaussian_filter(excess,10,mode='constant')*outside
                if not spread.any(): spread=outside.astype(float)
                heap+=spread*(excess.sum()/spread.sum())-excess
        z+=heap-depth
        L+=heap-loose
        peak[(depth>.001)|(heap>.0005)]=0

    def step(self,left,right,cut=0,dump=False,dt=.05):
        # Belt speeds m/s. Midpoint integration, empirical KSC straight/turn efficiency.
        x,y,a=self.pose
        self.cut_depth=min(cut,self.cut_depth+.01)
        v,omega=self.chassis.drive(self,left,right,dt)
        new=self.pose+dt*np.array([v*np.cos(a+omega*dt/2),v*np.sin(a+omega*dt/2),omega])
        self.contact=self.collision(new)
        blocked=bool(self.contact)
        if blocked:
            # A corner catching during a combined turn must not freeze a safe
            # pivot or a safe retreat. Never accept an overlapping pose.
            pivot=self.pose+np.array([0.,0.,omega*dt])
            straight=self.pose+np.array([v*dt*np.cos(a),v*dt*np.sin(a),0.])
            if omega and not self.blocked(pivot):
                self.pose=pivot
                self.chassis.accel-=v/dt
                self.chassis.speed=v=0.
            elif v and not self.blocked(straight):
                self.pose=straight
                self.chassis.turn=omega=0.
            else:
                self.chassis.accel-=v/dt
                self.chassis.speed=self.chassis.turn=v=omega=0.
        else:
            self.pose=new
        self.attitude(dt)
        x,y,a=self.pose
        i,j=round(x/CELL),round(y/CELL)
        s=np.s_[max(0,j-108):j+109,max(0,i-108):i+109]
        if cuda_backend.current():
            cuda_backend.current().soil(self,s,left,right,v,omega,cut,dump,dt)
            self.clear_soil(cut)
            return bool(blocked)
        settled=self.slump_mask(s,cut)
        u,w=local(X[s]-x,Y[s]-y,a)
        z,L,lock=self.z[s],self.loose[s],self.fixed[s]
        dx,dy=self.grade
        plane=self.base[2]+dx*u+dy*w
        def remove(mask,amount):
            d=np.clip(amount,0,z[mask]-FLOOR)
            l=np.minimum(L[mask],d)
            z[mask]-=d
            L[mask]-=l
            self.peak[s][mask]=np.where(d>.001,0,self.peak[s][mask])
            return (d-(1-RATIO)*l)*1800*AREA

        def deposit(weight,kg):
            weight=weight*(~lock)
            if weight.sum()==0: raise ValueError('deposit outside free soil')
            dh=weight*(kg/(1450*AREA*weight.sum()))
            self.peak[s][dh>.0005]=0
            z[:]+=dh
            L[:]+=dh

        for k,(side,belt) in enumerate(((1,left),(-1,right))):
            self.travel[k]+=belt*dt
            offset=w-side*.316
            m=(abs(u)<.35)&(abs(offset)<.048)&~lock
            if not m.any(): continue
            # Track shoes: periodic raised cleats moving with the belt.
            cleat=((u[m]+self.travel[k])%.061<.016)
            relief=z[m]-plane[m]-np.interp(u[m],AXLES,self.chassis.offset[k])+.006*cleat
            # Integrate nonlinear pressure over contacting shoes to support half the weight.
            ksoil=5200/(.003+.020*np.minimum(L[m]/.11,1))**1.15
            load=self.chassis.forces[k].sum()
            if load<1: continue
            lo,hi=-relief.max(),.08-relief.min()
            for _ in range(15):
                mid=(lo+hi)/2
                pressure=ksoil*np.maximum(0,mid+relief)**1.15
                if pressure.sum()*AREA>load: hi=mid
                else: lo=mid
            contact=pressure>50
            shear=abs(omega*u[m])
            slip=belt-(v-omega*side*.316)
            # Pore volume closes under load. Compact thickness is implicit.
            old=self.peak[s][m]
            self.peak[s][m]=np.maximum(old,pressure)
            fresh=np.maximum(pressure-old,0)/np.maximum(pressure,1)
            compact=np.minimum(L[m],np.maximum(0,mid+relief)*fresh*2.4)
            L[m]-=compact
            z[m]-=compact*(1-RATIO)
            self.tracks[s][m]|=contact
            # A sliding grouser can break compact soil too. Scale by sliding
            # distance and local load so unsupported belt spans cannot excavate.
            shove=np.minimum(L[m],np.maximum(0,mid+relief)*fresh*dt*5)
            slide=.36*shear+.14*abs(slip)+.035*abs(belt)*fresh
            bite=np.minimum(1.6,pressure/5200)*(.8+.4*cleat)
            scour=contact*np.minimum(slide*dt*bite,.006)
            kg=remove(m,self.track_mobility*(shove+scour))
            # Scatter locally toward shoe edges, biased by transverse skid.
            for sign in [-1,1]:
                share=.5+sign*.46*np.tanh(omega*u[m]*14)
                dest=(np.c_[u[m]-slip*dt,side*.316+sign*(.064+abs(offset[m])*.90)]
                      @rotation(a)[:2,:2].T+[x,y])
                yy,xx=np.round(dest[:,::-1]/CELL).astype(int).T
                ok=~self.fixed[yy,xx]
                src=np.nonzero(m)
                yy[~ok]=src[0][~ok]+s[0].start
                xx[~ok]=src[1][~ok]+s[1].start
                dh=kg*share/(1450*AREA)
                self.peak[yy[dh>.0005],xx[dh>.0005]]=0
                np.add.at(self.z,(yy,xx),dh)
                np.add.at(self.loose,(yy,xx),dh)
        if cut>0:
            # Seeded world-space clods survive repeated passes and camera changes.
            phase=self.seed%997
            ripple=np.sin(71*X[s]+47*Y[s]+phase)*np.cos(39*X[s]-83*Y[s])
            m=(abs(u-.55)<.13)&(abs(w)<.13+.009*ripple)&~lock
            tool=plane[m]-cut+.13-np.sqrt(np.maximum(0,.13**2-(u[m]-.55)**2))
            tooth=np.sin(189*w[m]+37*X[s][m]+phase)
            depth=np.maximum(0,z[m]-tool+.009*ripple[m]+.004*tooth)
            depth*=.80+.20*ripple[m]
            depth*=min(1,.004*dt/(depth.sum()*AREA+1e-15))
            kg=remove(m,depth).sum()
            caught=min(kg*.90,max(0,1450*.026-self.hopper))
            self.hopper+=caught
            overflow=max(0.,.90*kg-caught)
            if overflow:
                # Eject beyond the digging envelope. Truncate and renormalize
                # near an obstacle or the arena wall.
                fan=np.exp(-((u-.785)/.058)**2-(w/.145)**4)*(u>.685)
                if not (fan*(~lock)).any():
                    fan=np.exp(-((u-.55)/.09)**2-((abs(w)-.19)/.05)**2)
                deposit(fan,overflow)
            if kg>0:
                spill=np.exp(-((u-.45)/.045)**2)*(
                    .7*np.exp(-(w/.095)**2)+.5*np.exp(-((abs(w)-.154)/.026)**2))
                deposit(spill,.10*kg)
        if dump and self.hopper:
            kg=min(self.hopper,7*dt)
            deposit(np.exp(-((u+.61)/.066)**2-(w/.19)**6),kg)
            self.hopper-=kg
        relax(z,L,lock if settled is None else settled,6)
        self.clear_soil(cut)
        return bool(blocked)


def relax(z,L,lock,passes):
    a,b,c=map(np.ascontiguousarray,(z,L,lock))
    LIB.slump(a.shape[1],len(a),CELL,a.ctypes.data,b.ctypes.data,c.ctypes.data,passes,FLOOR)
    z[:],L[:]=a,b


def local(x,y,a):
    return np.cos(a)*x+np.sin(a)*y,-np.sin(a)*x+np.cos(a)*y


def inside(poly,x,y):
    mask=np.ones_like(x,bool)
    for p,q in zip(poly,np.roll(poly,-1,axis=0)):
        mask&=(q[0]-p[0])*(y-p[1])>=(q[1]-p[1])*(x-p[0])
    return mask
