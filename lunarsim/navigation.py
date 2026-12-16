"""The interactive inspection camera is independent of the robot sensors."""
import numpy as np


def pick(frame, x, y, width, height):
    """Unproject a canvas coordinate using the depth and pose of the displayed frame."""
    depth = frame['depth']
    u = int(np.clip((x+.5)*depth.shape[1]/width, 0, depth.shape[1]-1))
    v = int(np.clip((y+.5)*depth.shape[0]/height, 0, depth.shape[0]-1))
    if not depth[v,u]:
        return None
    local = np.linalg.solve(frame['K'], [u,v,1])*depth[v,u]
    pose = frame['T_world_camera']
    return pose[:3,:3]@local + pose[:3,3]


class Orbit:
    def __init__(self):
        self.target = np.zeros(3)
        self.offset = np.array([0.,0.,.22])
        self.following = True
        self.yaw = 0.
        self.elevation = np.pi/2
        self.distance = 2.2
        self.fov = 68.
        self.heading_lock = False
        self.zoom_goal = None

    def center(self, a):
        if self.following:
            return a.base+self.offset
        return self.target.copy()

    def basis(self,a):
        yaw = self.yaw + (a.pose[2] if self.heading_lock else 0.)
        c,s = np.cos(yaw),np.sin(yaw)
        right = np.array([c,s,0.])
        forward = np.array([-s*np.cos(self.elevation),c*np.cos(self.elevation),
                            -np.sin(self.elevation)])
        return np.column_stack([right,np.cross(forward,right),forward])

    def view(self,a):
        R = self.basis(a)
        eye = self.center(a)-R[:,2]*self.distance
        # Stop at the local surface. Keep the pivot in the center when the eye rises.
        i,j = np.clip(np.rint(eye[:2]*100).astype(int),[0,0],[688,500])
        minimum = a.z[j,i]+.055
        if eye[2]<minimum:
            eye[2] = minimum
            d = self.center(a)-eye
            R[:,2] = d/max(1e-8,np.linalg.norm(d))
            R[:,1] = np.cross(R[:,2],R[:,0])
        return R,eye,self.fov

    def adopt(self,a,view,heading_lock=False):
        """Start a drag at the exact preset pose, without a jump in magnification."""
        R,eye,self.fov = view
        self.heading_lock = heading_lock
        self.zoom_goal = None
        self.offset = np.array([0.,0.,.22])
        self.yaw = np.arctan2(R[1,0],R[0,0]) - (a.pose[2] if heading_lock else 0.)
        self.elevation = np.arcsin(np.clip(-R[2,2],-1,1))
        self.following = True
        self.distance = float(np.linalg.norm(self.center(a)-eye))
        self.offset = eye+R[:,2]*self.distance-a.base

    def arena(self,width,height):
        self.heading_lock = False
        self.zoom_goal = None
        self.following = False
        self.target = np.array([3.44,2.5,0.])
        self.yaw,self.elevation,self.fov = 0.,np.pi/2,65.
        self.distance = .55*max(6.88,5*width/height)/np.tan(np.radians(self.fov/2))

    def focus(self,a,point):
        if self.heading_lock:
            self.yaw += a.pose[2]
            self.heading_lock = False
        self.zoom_goal = None
        self.target = np.array(point,float)
        self.following = False

    def rotate(self,a,dx,dy,look=False):
        if look:
            eye = self.view(a)[1]
        self.yaw -= dx*.007
        self.elevation = np.clip(self.elevation+(dy if look else -dy)*.007,
                                 -1.40 if look else .035, np.pi/2)
        if look:
            self.focus(a,eye+self.basis(a)[:,2]*self.distance)

    def pan(self,a,dx,dy,width):
        R = self.basis(a)
        scale = 2*self.distance*np.tan(np.radians(self.fov/2))/width
        # Translate parallel to the arena floor even at shallow viewing angles.
        right = R[:,0]
        ahead = np.array([-right[1],right[0],0.])
        self.focus(a,self.center(a)+scale*(dy*ahead-dx*right))
        self.target[:2] = np.clip(self.target[:2],[0,0],[6.88,5.])

    def move(self,a,keys,dt):
        speed = (3. if 'shift_l' in keys or 'shift_r' in keys else 1.)*dt
        right = self.basis(a)[:,0]
        ahead = np.array([-right[1],right[0],0.])
        direction = (('l' in keys)-('j' in keys))*right+(('i' in keys)-('k' in keys))*ahead
        direction[2] = ('u' in keys)-('o' in keys)
        self.focus(a,self.center(a)+direction*speed)
        self.target = np.clip(self.target,[0.,0.,-.35],[6.88,5.,2.5])

    def zoom(self,a,factor,anchor=None):
        old = self.distance
        self.distance = float(np.clip(old*factor,1.03 if self.following else .12,12.))
        if anchor is not None and not self.following:
            # Scale both the target offset and the eye offset about the picked point.
            self.target = anchor+(self.target-anchor)*(self.distance/old)

    def request_zoom(self,factor,anchor=None):
        start = self.distance if self.zoom_goal is None else self.zoom_goal
        self.zoom_goal = np.clip(start*factor,1.03 if self.following else .12,12.)
        self.anchor = anchor

    def advance_zoom(self,a,dt):
        if self.zoom_goal is None:
            return False
        remaining = np.log(self.zoom_goal/self.distance)
        if abs(remaining)<.002:
            self.zoom(a,self.zoom_goal/self.distance,self.anchor)
            self.zoom_goal = None
        else:
            self.zoom(a,np.exp(remaining*(1-np.exp(-18*dt))),self.anchor)
        return True
