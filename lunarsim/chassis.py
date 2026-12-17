"""Compliant tracked chassis. All units SI, positive grades raise the nose/left."""
import numpy as np
from scipy.ndimage import map_coordinates

# Seven effective belt support stations per side, not a count of physical axles.
AXLES = np.linspace(-.30, .30, 7)
SIDES = np.array([.316, -.316])
U, V = np.meshgrid(AXLES, SIDES)
ARMS = np.stack([np.ones(U.size), U.ravel(), V.ravel()])
RADIUS = .0699
OFFSET = np.linspace(-.068, .068, 13)
ARC = RADIUS - np.sqrt(RADIUS**2 - OFFSET**2)
TRAVEL = .021
G = 9.81


def support(a):
    """Roll a circular contact profile over three strips across each belt."""
    x, y, yaw = a.pose
    c, s = np.cos(yaw), np.sin(yaw)
    u = U[..., None, None]+OFFSET
    v = V[..., None, None]+np.array([-.032, 0, .032])[:, None]
    coords = [(y+s*u+c*v)*100, (x+c*u-s*v)*100]
    height = map_coordinates(a.z, coords, order=1, mode='nearest')
    # A high edge carries some of the shoe even when the other edge is free.
    strips = (height-ARC).max(axis=-1)
    z = .65*strips.mean(axis=-1)+.35*strips.max(axis=-1)
    loose = map_coordinates(a.loose, [(y+s*U+c*V)*100, (x+c*U-s*V)*100],
                            order=1, mode='nearest')
    return z, np.clip(loose/.15, 0, 1)


def underside(u,v,cut):
    """Lower envelope in metres, approximated from LANCE link clearances."""
    side = np.abs(v)
    h = np.full_like(u,np.inf)
    def plate(lo,hi,inner,outer,height):
        mask = (u>=lo)&(u<=hi)&(side>=inner)&(side<=outer)
        np.minimum(h,height,out=h,where=mask)

    plate(-.645,-.48,.245,.30,.314)  # rear brackets
    plate(-.515,-.465,0,.15,.124)
    plate(-.48,.29,0,.245,.098)      # belly pan
    plate(-.49,.42,.218,.268,.096)   # frame rails
    for axle in (-.25,.10):
        plate(axle-.045,axle+.045,.15,.25,.056)
    angle = .175 + (np.clip((cut+.0154)/.94,0.,.175) if cut else 0.)
    plate(-.505,.35,0,.239,.319-(u+.4572)*np.tan(angle))
    plate(.31,.48,.13,.18,.19-.48*(u-.31)-cut)
    # The active center strip is handled by the rate-limited excavation solve.
    plate(.355,.584,.13 if cut else 0.,.15,
          .0154+4.6*(u-.515)**2-(cut+.0154 if cut else 0.))
    return h


def body_contacts(a,q):
    """Candidate columns under the rotated assembly, including off-axis ridges."""
    x,y,yaw=a.pose
    c,s=np.cos(yaw),np.sin(yaw)
    i,j=round(100*x),round(100*y)
    rows=slice(max(0,j-73),j+74)
    cols=slice(max(0,i-73),i+74)
    z=a.z[rows,cols]
    dy,dx=np.ogrid[:z.shape[0],:z.shape[1]]
    dx=(dx+cols.start)*.01-x
    dy=(dy+rows.start)*.01-y
    u,v=c*dx+s*dy,c*dy-s*dx
    floor=z-underside(u,v,a.cut_depth)
    r,k=np.nonzero((floor>q[0]+q[1]*u+q[2]*v-.025)&~a.fixed[rows,cols])
    cells=(r+rows.start,k+cols.start)
    arms=np.array([np.ones(len(r)),u[r,k],v[r,k]])
    return cells,arms,floor[r,k]


def displace(a,cells,arms,depth,speed,turn,dt):
    """Compress pore space and push a wedge along each contact's sliding velocity."""
    active=depth>0
    if not active.any():
        return
    j,i=(index[active] for index in cells)
    depth=depth[active]
    u,v=arms[1:,active]
    loose=a.loose[j,i]
    # Irreversible compression only on new loading, including a stationary landing.
    pressure=depth*5e5
    fresh=np.maximum(0.,pressure-a.peak[j,i])/5e5
    a.peak[j,i]=np.maximum(pressure,a.peak[j,i])
    compact=np.minimum(loose,.85*fresh)
    a.z[j,i]-=compact*(1-1450/1800)
    a.loose[j,i]-=compact
    forward,lateral=speed-turn*v,turn*u
    slip=np.hypot(forward,lateral)
    if not slip.any():
        return
    c,s=np.cos(a.pose[2]),np.sin(a.pose[2])
    scale=(.025+np.minimum(.045,depth))/np.maximum(slip,1e-9)
    xx=i+np.rint(100*scale*(c*forward-s*lateral)).astype(int)
    yy=j+np.rint(100*scale*(s*forward+c*lateral)).astype(int)
    ok=(xx>=0)&(xx<a.z.shape[1])&(yy>=0)&(yy<a.z.shape[0])
    ok[ok]&=~a.fixed[yy[ok],xx[ok]]
    # Leave material in place if it cannot escape against a rigid obstacle.
    loose=a.loose[j,i]
    travel=slip*dt
    swept=np.minimum(depth,travel*(.35+.65*np.minimum(1,loose/.025)))
    swept=np.minimum(swept,np.maximum(0,a.z[j,i]+.45))*ok
    top=np.minimum(swept,loose)
    a.z[j,i]-=swept
    a.loose[j,i]-=top
    a.peak[j[swept>.001],i[swept>.001]]=0
    dest=yy[ok],xx[ok]
    fill=(top+(swept-top)*(1800/1450))[ok]
    np.add.at(a.z,dest,fill)
    np.add.at(a.loose,dest,fill)
    a.peak[yy[ok][fill>.0005],xx[ok][fill>.0005]]=0


class Chassis:
    def __init__(self, a):
        self.speed = self.turn = self.accel = self.vertical_accel = 0.
        self.ground, self.loose = support(a)
        self.q = np.linalg.lstsq(ARMS.T, self.ground.ravel(), rcond=None)[0]
        self.rate = np.zeros(3)
        self.body_load = self.contact_u = 0.
        self.forces = np.zeros_like(U)
        self.advance(a, .4, settle=True)
        self.rate[:] = 0
        self.vertical_accel = 0.

    def drive(self, a, left, right, dt):
        """Reduce progress when climbing a bank or when a belt loses support."""
        command = (left+right)*.5
        direction = 1 if command >= 0 else -1
        leading = self.ground[:, ::direction]
        # Detect a bank while only the leading portion of the belt is climbing.
        rise = np.maximum(0., (leading[:, -1]-leading[:, -3])/.2)
        grade = max(0., direction*self.q[1])
        contact = (self.forces > 3).mean(axis=1)
        traction = 1/(1+1.45*rise+1.1*grade+.8*(1-contact))
        progress = command*(.987-.05*a.soft)*traction
        desired = progress.mean()
        yaw = (right-left)/.632*(.72-.62*a.soft)
        yaw += (progress[1]-progress[0])*.4/.632
        # Weight carried by the hull unloads the driven belts. Retreat has
        # less resistance than pushing the leading lip farther into a bank.
        fraction = np.clip(self.body_load/((61+a.hopper)*G),0.,1.)
        desired *= 1-fraction*(.52 if direction*self.contact_u>=0 else .27)
        yaw *= 1-.65*fraction
        # Limit changes of belt speed and brake faster when the command stops.
        old = self.speed
        limit = 1.65 if abs(desired)<abs(old) or desired*old<0 else 1.05
        self.speed += np.clip(desired-old, -limit*dt, limit*dt)
        self.turn += np.clip(yaw-self.turn, -3.8*dt, 3.8*dt)
        self.accel = (self.speed-old)/dt
        return self.speed, self.turn

    def advance(self, a, dt, settle=False):
        """Integrate heave, pitch and roll with unilateral, damped ground reactions."""
        ground, loose = support(a)
        mass = 61+a.hopper
        # Effective vertical stiffness includes the compliance of the soil.
        stiffness = (2450*(1-.32*loose)).ravel()
        damping = 1.22*np.sqrt(stiffness*mass/U.size)
        inertia = mass*np.array([1., .32**2, .29**2])
        n = max(1, int(np.ceil(dt/.005)))
        step = dt/n
        start = self.ground.ravel()
        delta = ground.ravel()-start
        # A short longitudinal lever for the hopper and load transfer from acceleration.
        external = np.array([-mass*G, .10*a.hopper*G-.22*mass*self.accel,
                             .22*mass*self.speed*self.turn])
        # Balance the static payload and its rearward moment. Otherwise the
        # same suspension deflection is plowed away again on every idle tick.
        preload=mass*G/U.size-.10*a.hopper*G*ARMS[1]/np.sum(U**2)
        previous_rate = self.rate[0]
        loads = np.zeros(U.size)
        cells,arms,floor=body_contacts(a,self.q)
        # Column stiffness in N/m per square centimetre. Loose fill yields first.
        spring=65.-42.*np.clip(a.loose[cells]/.06,0.,1.)
        reaction=np.zeros(3)
        for j in range(n):
            gap = start+delta*((j+1)/n) - self.q@ARMS
            compression = preload/stiffness+gap
            normal = stiffness*compression+damping*(delta/dt-self.rate@ARMS)
            # Progressive bump stops, with no tensile reaction across an open gap.
            normal += 14000*np.maximum(0., gap-.014)
            normal = np.where((gap > -TRAVEL) & (compression>0), np.maximum(normal,0.), 0.)
            body=np.zeros(3)
            if floor.size:
                penetration=floor-self.q@arms
                force=spring*(penetration-.032*(self.rate@arms))
                force=np.where(penetration>0,np.clip(force,0.,5.),0.)
                body=arms@force
                body*=min(1.,1.8*mass*G/max(body[0],1.))
                reaction+=body
            self.rate += (ARMS@normal+body+external)*(step/inertia)
            self.q += self.rate*step
            loads += normal
        self.body_load=reaction[0]/n
        self.contact_u=reaction[1]/max(reaction[0],1e-9)
        if not settle and floor.size:
            displace(a,cells,arms,floor-self.q@arms,self.speed,self.turn,dt)
        self.ground, self.loose = ground, loose
        self.forces = loads.reshape(U.shape)/n
        self.vertical_accel = (self.rate[0]-previous_rate)/dt
        self.offset = np.clip(ground-(self.q@ARMS).reshape(U.shape),-TRAVEL,.025)
        a.soft = float(np.average(loose,weights=self.forces+1e-6))
        a.grade = tuple(self.q[1:])
        a.base = np.array([*a.pose[:2], self.q[0]])
