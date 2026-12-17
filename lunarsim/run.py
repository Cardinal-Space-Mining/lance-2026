"""Run a belt command sequence and save synchronized training data."""
import argparse
import cuda_backend
import json
from pathlib import Path
import time

import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation

from observer import observe
from arena import Arena, CELL, CLASSES, W,H
from sensors import Scene, camera, scan, intrinsics, KSC,NOMINAL,LR,CR,LIDAR,CAM,transform


def write(path,data):
    path.write_text(json.dumps(data,indent=2))


def environment(a,out):
    env=out/'env'
    env.mkdir()
    (out/'dump').mkdir()
    (out/'frames').mkdir()
    a.initial.astype('<f4').tofile(env/'heightfield.f32')
    rocks=[]
    for i,(style,parts) in enumerate(a.rocks):
        name=f'rock_{i+1}.obj'
        with (env/name).open('w') as f:
            start=1
            for points,faces in parts:
                np.savetxt(f,points,fmt='v %.8f %.8f %.8f')
                np.savetxt(f,faces+start,fmt='f %d %d %d')
                start+=len(points)
        rocks.append(dict(mesh=name,x=0,y=0,z=0,yaw=0,style=str(style)))
    ny,nx=a.z.shape
    write(env/'terrain.json',dict(rocks=rocks,craters=a.pits,bounds=[0,0,W,H],
          heightfield=dict(x0=0,y0=0,nx=nx,ny=ny,resolution=CELL,file='heightfield.f32')))
    write(env/'crater_outlines.json',a.outlines)


def simulate(args):
    plan=json.loads(args.plan.read_text())
    a=Arena(args.seed,plan.get('roughness',1),plan.get('features'))
    a.pose=np.array(plan['start'],float)
    if a.blocked(a.pose): raise ValueError("start overlaps wall or rock")
    a.attitude()
    commands=[]
    for duration,left,right,cut,dump in plan['commands']:
        if not (0<duration and max(abs(left),abs(right))<=.6 and 0<=cut<=.25):
            raise ValueError("check duration, belt speeds and cutter depth")
        commands.extend([(left,right,cut,dump)]*round(duration*20))
    if args.seconds: commands=commands[:round(args.seconds*20)]
    if not commands: raise ValueError("empty command list")
    out=args.out.resolve()
    out.mkdir(parents=True)
    environment(a,out)
    K=intrinsics(args.width,args.height,args.fov)
    lidar_rng,cam_rng=[np.random.default_rng([args.seed,i]) for i in (1,2)]
    scans,poses,frames,metrics=[],[],[],[]
    start=time.monotonic()
    for i in range(len(commands)+1):
        prev=a.R,a.base
        blocked=a.step(*commands[i-1]) if i else False
        scene=Scene(a)
        scans.append(scan(scene,prev,lidar_rng,args.clean,args.nominal))
        poses.append(np.r_[a.base,Rotation.from_matrix(a.R).as_quat()])
        t=i/20
        metrics.append([t,*a.pose,a.hopper,float(blocked),a.soft,a.mass()-a.original_mass,
                        a.base[2],*np.arctan(a.grade),a.chassis.speed,a.chassis.vertical_accel,
                        *a.chassis.forces.sum(axis=1),a.chassis.body_load])
        if i%args.camera_stride==0 or i==len(commands):
            data=camera(scene,K,args.width,args.height,cam_rng,args.clean)
            name=f'{i:06d}'
            image=Image.fromarray(data.pop('rgb'))
            image.save(out/'frames'/f'{name}.png',compress_level=2)
            np.savez_compressed(out/'frames'/f'{name}.npz',**data,scan_index=i,time=t)
            if args.observers and (i%10==0 or i==len(commands)):
                for follow,angle in [(False,'overhead'),(True,'chase')]:
                    view=observe(a,480,300,follow)
                    Image.fromarray(view['rgb']).save(out/'frames'/f'{name}_{angle}.jpg',quality=91)
            frames.append(i)
        if i%10==0 or i==len(commands):
            a.z.astype('<f4').tofile(out/'dump'/f'z_{i*50}.f32')
        if i%40==0:
            print(f'{t:.2f} s   hopper {a.hopper:.2f} kg   elapsed {time.monotonic()-start:.1f} s',flush=True)
    times=np.arange(len(scans))/20
    arrays={k:np.concatenate([s[k] for s in scans]) for k in scans[0]}
    np.savez(out/'raw.npz',**arrays,pose=poses,pose_t=times,scan_t=times,
             scan_ptr=np.cumsum([0]+[len(s['beam']) for s in scans]),
             beams=NOMINAL if args.nominal else KSC,T_base_lidar=transform(LR,LIDAR),
             T_base_camera=transform(CR,CAM))
    np.savez_compressed(out/'soil.npz',z=a.z,loose=a.loose,semantic=a.labels(),fixed=a.fixed)
    np.savetxt(out/'physics.csv',metrics,delimiter=',',header='time,x,y,yaw,hopper_kg,blocked,soft,mass_error_kg,z,nose_rad,roll_rad,speed_mps,vertical_mps2,left_N,right_N,hull_N')
    write(out/'run.json',dict(seed=args.seed,env=str(out/'env'),duration=times[-1],plan=plan,
            device=cuda_backend.current().name if cuda_backend.current() else "CPU",
            frames=frames,classes=CLASSES,clean=args.clean,nominal=args.nominal,
            width=args.width,height=args.height,hfov=args.fov))
    print(out,'max mass error kg',np.max(np.abs(np.array(metrics)[:,7])))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('out',type=Path)
    p.add_argument('--seed',type=int,default=7)
    p.add_argument('--plan',type=Path,default=Path(__file__).with_name('cycle.json'))
    p.add_argument('--seconds',type=float)
    p.add_argument('--width',type=int,default=640)
    p.add_argument('--height',type=int,default=360)
    p.add_argument('--fov',type=float,default=90)
    p.add_argument('--camera-stride',type=int,default=4)
    p.add_argument('--clean',action='store_true')
    p.add_argument('--nominal',action='store_true')
    p.add_argument('--observers', action='store_true', help='Include external views in replay')
    p.add_argument('--cpu',action='store_true')
    args=p.parse_args()
    if min(args.width,args.height,args.camera_stride)<1 or not 0<args.fov<180:
        p.error('invalid camera parameters')
    if args.seconds is not None and args.seconds<.05:
        p.error('minimum duration is .05 seconds')
    if args.out.exists():
        p.error('choose a fresh output directory')
    cuda_backend.configure(args.cpu)
    simulate(args)
