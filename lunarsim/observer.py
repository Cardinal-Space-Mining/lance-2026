"""External observer cameras and a procedural articulated LANCE display model."""
import numpy as np
from arena import rotation
import robot_cad
from chassis import AXLES, SIDES
from sensors import Scene, camera, intrinsics

# Each box is described by six half spaces. All poses use the physical chassis.
BASIS = np.vstack([np.eye(3), -np.eye(3)])


def vehicle(scene):
    a = scene.a
    objects, planes = [], []
    first = len(scene.planes)

    def add(center, size, material, pitch=0, wheel=False):
        nonlocal first
        r = a.R if not pitch else a.R @ rotation(0, pitch)
        origin = a.base + a.R @ center
        half = np.asarray(size)*.5
        extent = abs(r) @ half
        if wheel:
            t = np.arange(12)*np.pi/6
            normals = np.vstack((np.column_stack([np.cos(t),np.zeros(12),np.sin(t)]),
                                 BASIS[[1,4]])) @ r.T
            support = np.r_[np.full(12,half[0]*.966),half[1],half[1]]
        else:
            normals = BASIS @ r.T
            support = np.tile(half,2)
        objects.append([*(origin-extent), *(origin+extent), first, first+len(normals), material])
        planes.append(np.column_stack([normals,-support-normals@origin]))
        first += len(normals)

    # Dark running gear, alloy rails, orange guards, red rear markers.
    add((-.05,0,.164),(.87,.53,.096),8)
    add((.175,0,.25),(.27,.45,.115),12)
    for k,y in enumerate(SIDES):
        add((0,y,.132),(.72,.092,.075),8)
        add((0,y,.174),(.69,.102,.016),13)
        # Cleats on the return run move forward as the lower run moves back.
        for x in np.arange(12)*.061:
            u = (x+a.travel[k])%.732-.366
            add((u,y,.191),(.021,.103,.02),8)
        for u,offset in zip(AXLES,a.chassis.offset[k]):
            add((u,y,.065+offset),(.126,.097,.126),8,wheel=True)
            add((u,y,.065+offset),(.068,.103,.068),9,wheel=True)
            add((u,y,.011+offset),(.106,.098,.022),8)
        side = np.sign(y)
        add((-.084,side*.245,.263),(.965,.034,.077),9)
        add((-.245,side*.218,.387),(.62,.025,.215),10)
        add((-.245,side*.218,.50),(.65,.039,.018),9)
        add((-.57,side*.205,.35),(.022,.055,.051),11)
        add((.405,side*.179,.214-a.cut_depth*.45),(.38,.047,.056),10,pitch=.47+a.cut_depth)
    # Open hopper with visible payload, sensor mast and cutter.
    add((-.245,0,.286),(.61,.41,.02),8)
    for x in [-.547,.055]:
        add((x,0,.389),(.023,.436,.19),9)
    if a.hopper>0:
        add((-.245,0,.297+.084*a.hopper/37.7),(.575,.40,.168*a.hopper/37.7),14)
    add((.23,0,.326),(.219,.32,.044),9)
    add((.31,0,.431),(.05,.061,.2),9)
    add((.404,0,.515),(.244,.058,.04),9)
    add((.516,0,.565),(.114,.132,.093),8)
    add((.516,0,.619),(.12,.135,.017),10)
    add((.55,0,.673),(.068,.141,.068),12)
    add((.585,0,.676),(.013,.066,.04),8)
    add((.55,0,.138-a.cut_depth),(.26,.262,.26),13,wheel=True)
    add((.55,0,.138-a.cut_depth),(.149,.29,.149),10,wheel=True)
    add((.55,0,.28-a.cut_depth),(.19,.31,.025),10)
    scene.objects = np.vstack([scene.objects,objects])
    scene.planes = np.vstack([scene.planes,*planes])


def preset(a, follow=False, span=3., nose_up=False):
    """North-up or nose-up perspective or a stabilized rear three-quarter chase camera."""
    x,y,yaw = a.pose
    if follow:
        target = np.array([x+.16*np.cos(yaw),y+.16*np.sin(yaw),a.base[2]+.17])
        eye = a.base + rotation(yaw) @ [-1.38,-.97,1.05]
        eye[:2] = np.clip(eye[:2], [.08,.08], [6.80,4.92])
        # Keep the chase camera on the same side of the central divider.
        if min(eye[1],y)<2.8:
            if x<3.18: eye[0] = min(eye[0],3.10)
            if x>3.70: eye[0] = max(eye[0],3.78)
        eye[2] += max(0,1.7-np.linalg.norm(eye[:2]-target[:2]))
        forward = target-eye
        forward /= np.linalg.norm(forward)
        right = np.cross(forward,[0,0,1])
        right /= np.linalg.norm(right)
        R = np.column_stack([right,np.cross(forward,right),forward])
        fov = np.degrees(2*np.arctan(span/4.13))
    else:
        eye = np.array([x,y,2.42])
        R = np.diag([1.,-1.,-1.])
        if nose_up:
            R = rotation(yaw-np.pi/2) @ R
        fov = np.degrees(2*np.arctan(span/(2*eye[2])))
    return R,eye,fov


def observe(a, width, height, follow=False, span=3., preview=False, view=None):
    R,eye,fov = preset(a,follow,span) if view is None else view
    scene = Scene(a,robot=False)
    if view is not None:
        # Cut away the ceiling and the perimeter panels between the observer
        # and the arena. Sensor cameras always retain the enclosed scene.
        keep = np.ones(len(scene.objects),bool)
        keep[:4] = [eye[0]>0,eye[0]<6.88,eye[1]>0,eye[1]<5]
        keep[6] = False
        scene.objects = scene.objects[keep]
    scene.preview=preview
    if not robot_cad.attach(scene):
        vehicle(scene)
    frame = camera(scene,intrinsics(width,height,fov),width,height,None,clean=True,view=(R,eye))
    if view is not None:
        frame['rgb'][frame['depth']==0] = [20,30,41]
    return frame
