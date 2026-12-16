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


class Chassis:
    def __init__(self, a):
        self.speed = self.turn = self.accel = self.vertical_accel = 0.
        self.ground, self.loose = support(a)
        self.q = np.linalg.lstsq(ARMS.T, self.ground.ravel(), rcond=None)[0]
        self.rate = np.zeros(3)
        self.forces = np.zeros_like(U)
        self.advance(a, .4)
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
        # Limit changes of belt speed and brake faster when the command stops.
        old = self.speed
        limit = 1.65 if abs(desired)<abs(old) or desired*old<0 else 1.05
        self.speed += np.clip(desired-old, -limit*dt, limit*dt)
        self.turn += np.clip(yaw-self.turn, -3.8*dt, 3.8*dt)
        self.accel = (self.speed-old)/dt
        return self.speed, self.turn

    def advance(self, a, dt):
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
        previous_rate = self.rate[0]
        loads = np.zeros(U.size)
        for j in range(n):
            gap = start+delta*((j+1)/n) - self.q@ARMS
            compression = 61*G/(U.size*stiffness)+gap
            normal = stiffness*compression+damping*(delta/dt-self.rate@ARMS)
            # Progressive bump stops, with no tensile reaction across an open gap.
            normal += 14000*np.maximum(0., gap-.014)
            normal = np.where((gap > -TRAVEL) & (compression>0), np.maximum(normal,0.), 0.)
            self.rate += (ARMS@normal+external)*(step/inertia)
            self.q += self.rate*step
            loads += normal
        self.ground, self.loose = ground, loose
        self.forces = loads.reshape(U.shape)/n
        self.vertical_accel = (self.rate[0]-previous_rate)/dt
        self.offset = np.clip(ground-(self.q@ARMS).reshape(U.shape),-TRAVEL,.025)
        a.soft = float(np.average(loose,weights=self.forces+1e-6))
        a.grade = tuple(self.q[1:])
        a.base = np.array([*a.pose[:2], self.q[0]])
