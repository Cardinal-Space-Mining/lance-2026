"""Interactive local simulator. All controls affect the same Arena used by run.py."""
import argparse
import cuda_backend
import json
from pathlib import Path
import tkinter as tk
import time

import numpy as np
from PIL import Image, ImageDraw, ImageTk
from scipy.ndimage import gaussian_filter, map_coordinates

from arena import Arena, CELL
from sensors import Scene, camera, intrinsics, scan
from replay import PALETTE
from observer import observe, preset
from navigation import Orbit, pick
from controls import ManualInput, DRIVE_KEYS, MOTION_KEYS
import robot_cad
from chassis import AXLES, SIDES

PRESETS = ("Overhead","Nose up","Chase")
EXTERNAL = PRESETS + ("Orbit",)
ROOT = Path(__file__).parent
BG, PANEL, INK, MUTED = '#0b1119', '#162330', '#f2f6fa', '#afc0d1'
TEAL, GOLD = '#58e0cf', '#ffb96e'
PLANS = {'Cross': ('crossing.json', 11), 'Dig': ('cycle.json', 7), 'Dump': ('return.json', 19), 'Rocks': ('survey.json', 34)}


def load_scene(name, seed=None):
    path, default = PLANS[name]
    plan = json.loads((ROOT / path).read_text())
    arena = Arena(default if seed is None else seed, plan.get('roughness', 1), plan.get('features'))
    arena.pose = np.array(plan['start'], float)
    arena.attitude()
    commands = [step for seconds,*step in plan['commands'] for _ in range(round(seconds * 20))]
    return arena, commands


def inspect_rock(a, index, angle, width, height):
    _, parts = a.rocks[index % len(a.rocks)]
    v = np.vstack([p for p,_ in parts])
    target = (v.max(0)+v.min(0))/2
    target[2] = max(target[2], .06)
    radius = max(.74, np.ptp(v,axis=0).max() * 1.55)
    offset = np.array([np.cos(angle),np.sin(angle),.65]) * radius
    eye = target+offset
    forward = -offset/np.linalg.norm(offset)
    right = np.cross(forward,[0,0,1])
    right /= np.linalg.norm(right)
    view = np.column_stack([right, np.cross(forward,right), forward]), eye
    return camera(Scene(a,robot=False),intrinsics(width,height,46),width,height,
                  None,clean=True,view=view)['rgb']


def ground(a, mode, center, span, row, outline, width, height):
    # Square pixels, world up = +y. Draw a wire outline so soil under the
    # vehicle remains visible. Color mapping is independent of the sensor.
    x,y,heading = a.pose
    cx,cy = center
    scale = width / span
    if cuda_backend.current():
        rgb,before,z,delta = cuda_backend.current().ground(a,mode,center,scale,row,width,height)
        im = Image.fromarray(rgb)
    else:
        px = np.clip(cx+(np.arange(width)-width/2)/scale,0,6.88)
        py = np.clip(cy-(np.arange(height)-height/2)/scale,0,5.)
        ix,iy = np.meshgrid(px/CELL,py/CELL)
        coords = [iy,ix]
        z = map_coordinates(a.z,coords,order=1,mode='nearest')
        before = map_coordinates(a.initial,coords,order=1,mode='nearest')
        delta = z-before
        visible = before if mode=='Before' else z
        sy,sx = np.gradient(gaussian_filter(visible,1.15))
        gain = 2.1*scale
        shade = np.clip((.81+.6*sy*gain+.74*sx*gain) /
                        np.sqrt(1+(sx*gain)**2+(sy*gain)**2),.15,1.3)
        if mode=='Change':
            v = np.clip(np.arcsinh(100*delta)/2.5,-1,1)[:,:,None]
            rgb = [32,46,59]+np.maximum(v,0)*[222,139,50]+np.minimum(v,0)*[13,-183,-144]
            rgb *= (.76+.30*shade[:,:,None])
        else:
            albedo = map_coordinates(a.color,coords,order=1)
            rgb = (shade*albedo)[:,:,None]*[182,181,164]
        im = Image.fromarray(rgb.clip(0,255).astype('uint8'))
        before,z = before[row],z[row]
    draw = ImageDraw.Draw(im)

    def project(p,q):
        return (width/2+(p-cx)*scale,height/2-(q-cy)*scale)

    for p in a.barriers:
        draw.polygon([project(*q) for q in p],fill='#766754',outline=GOLD)
    draw.rectangle([project(3.18,2.66),project(3.70,0)],fill='#415162')
    if outline:
        def chassis(start,end,left,right,color):
            path = [project(x+u*np.cos(heading)-v*np.sin(heading),
                            y+u*np.sin(heading)+v*np.cos(heading))
                    for u,v in [(start,left),(end,left),(end,right),(start,right),(start,left)]]
            draw.line(path,fill=color,width=2)
        for side in [-1,1]:
            chassis(-.35,.35,side*.316-.048,side*.316+.048,'#dfeaf5')
        chassis(.42,.68,-.13,.13,GOLD)
        chassis(-.27,.29,-.19,.19,'#8499ac')
        draw.line([project(x,y),project(x+.3*np.cos(heading),y+.3*np.sin(heading))],fill=GOLD,width=3)
    draw.line((0,row,width,row),fill='#e3f7ff')
    draw.line((14,height-18,14+scale*.25,height-18),fill='white',width=3)
    draw.text((14,height-38),'25 cm',fill='white')
    return im, before, z, delta


def section(before, after):
    width = len(after)
    image = Image.new('RGB',(width,120),BG)
    draw = ImageDraw.Draw(image)
    for h in [-.1,0,.1,.2]:
        y = 76-320*h
        draw.line((0,y,width,y),fill='#304354')
    for z,c in [(before,'#9caebe'),(after,TEAL)]:
        draw.line([(i,76-320*float(v)) for i,v in enumerate(z)],width=2,fill=c)
    return image


def track_profile(a, width):
    """Side-on section through both belts, with a shared absolute height scale."""
    image = Image.new('RGB',(width,120),BG)
    draw = ImageDraw.Draw(image)
    x,y,yaw = a.pose
    u = np.linspace(-.85,.85,width)
    for k,side in enumerate(SIDES):
        col = TEAL if k==0 else GOLD
        px = x+u*np.cos(yaw)-side*np.sin(yaw)
        py = y+u*np.sin(yaw)+side*np.cos(yaw)
        h = map_coordinates(a.z,[py/CELL,px/CELL],order=1,mode='nearest')
        base = 35+60*k
        draw.line((0,base,width,base),fill='#2a4054')
        line = np.clip(base-146*h,60*k+3,60*k+57)
        draw.line(list(zip(range(width),line.tolist())),fill=col,width=2)
        pts = []
        for j,q in enumerate(AXLES):
            body = a.base[2]+a.grade[0]*q+a.grade[1]*side
            xx = int(width*(q/1.7+.5))
            yy = int(base-146*(body+a.chassis.offset[k,j]))
            color = 'white' if a.chassis.forces[k,j]>3 else '#738294'
            draw.ellipse((xx-4,yy-8,xx+4,yy),fill=color)
            pts.append((xx,yy-5))
        draw.line(pts,fill='#98a8bc')
        draw.text((6,60*k+3),['LEFT','RIGHT'][k],fill=col)
    return image


class Simulator:
    def __init__(self, window, start):
        self.win = window
        window.title('LunarSim  /  LANCE')
        window.configure(bg=BG)
        self.controls = ManualInput()
        self.keys = self.controls.held
        self.releases = {}
        self.expanded = False
        self.camera_time = time.monotonic()
        self.refine = 0.
        self.manual = False
        self.mode, self.view = 'Overhead','Camera'
        self.outline, self.span = True, 3.0
        sw,sh=window.winfo_screenwidth(),window.winfo_screenheight()
        window.geometry(f'{int(sw*.94)}x{max(550,sh-120)}')
        window.minsize(min(1050,sw),min(580,sh))
        self.sidebar=min(380,max(320,sw//5))
        self.row=.5
        self.last_preset='Overhead'
        self.name = start
        self.cad_name = 'LANCE CAD' if robot_cad.model() is not None else 'Proxy'
        self.load(start)
        bar = self.panel(window)
        self.label(bar,'LUNARSIM   /   '+('CUDA' if cuda_backend.current() else 'CPU'),GOLD,14)
        for name in PLANS:
            self.button(bar,name,lambda n=name:self.load(n))
        self.button(bar,'New seed',lambda:self.load(self.name,self.a.seed+1))
        self.button(bar,'Reset',lambda:self.load(self.name,self.a.seed))
        self.pause_btn = self.button(bar,'Pause',self.pause)
        self.button(bar,'Manual',self.drive)
        self.button(bar,'Run plan',lambda:self.load(self.name,self.a.seed))

        self.info = self.label(window,'',INK,11,'top')
        self.info.pack_configure(side='bottom')
        columns = self.panel(window)
        columns.pack_configure(fill='both',expand=True)
        right = self.panel(columns,'right')
        right.configure(width=self.sidebar+8)
        right.pack_configure(fill='y')
        right.pack_propagate(False)
        left = self.panel(columns,'left')
        left.pack_configure(fill='both',expand=True)
        toolbar = self.panel(left)
        for mode in ['Overhead','Nose up','Chase','Change','Soil','Before']:
            self.button(toolbar,mode,lambda m=mode:self.terrain(m))
        self.button(toolbar,'Zoom +',lambda:self.zoom(.65))
        self.button(toolbar,'−',lambda:self.zoom(1.5))
        self.button(toolbar,'Outline',self.toggle)
        self.soil = self.picture(left,1)
        self.soil.pack_configure(fill='both',expand=True)
        self.soil.bind('<Configure>',lambda e:self.changed_camera())
        self.full=tk.Canvas(window,bg=BG,highlightthickness=0)
        self.full.item=self.full.create_image(0,0,anchor='nw')
        self.full.bind('<Configure>',lambda e:self.changed_camera())
        self.bind_view(self.soil)
        self.bind_view(self.full)
        nav=self.panel(left)
        self.button(nav,'Arena  4',self.arena_view)
        self.button(nav,'Follow  G',self.follow_robot)
        self.button(nav,'Expand  Tab',self.expand)
        self.label(nav,'Double-click to focus',MUTED,9)
        self.readout = self.label(left,'',TEAL,11,'top')
        toolbar = self.panel(right)
        for view in ['Camera','LiDAR','Rock detail']:
            self.button(toolbar,view,lambda v=view:self.set_view(v))
        self.sensor = self.picture(right,round(self.sidebar*.55))
        self.status = self.label(right,'',GOLD,9,'top')
        toolbar = self.panel(right)
        self.button(toolbar,'Next rock',self.next_rock)
        self.button(toolbar,'Rotate rock',self.orbit)
        self.section = self.picture(right,120)
        self.hint = self.label(right,'',MUTED,9,'top')
        self.motion = self.label(right,'',TEAL,9,'top')
        self.label(right,'WASD drive   ·   E dig   ·   Q dump   ·   Space pause',INK,9,'top')
        self.label(right,'Right drag orbit   ·   Middle pan   ·   Wheel zoom',MUTED,9,'top')
        self.label(right,'V cycle camera   ·   IJKL move   ·   U/O rise/drop',MUTED,9,'top')
        window.bind('<KeyPress>',self.keydown)
        window.bind('<KeyRelease>',self.keyup)
        window.bind('<FocusOut>',lambda e:window.after_idle(self.focus_lost))
        window.after(100,window.focus_set)
        window.after(20,self.tick)

    def panel(self,parent,side='top'):
        frame = tk.Frame(parent,bg=BG)
        frame.pack(side=side,padx=4,pady=2)
        return frame

    def button(self,parent,title,fn):
        b = tk.Button(parent,text=title,command=fn,bg=PANEL,fg=INK,activebackground=GOLD,
                      activeforeground=BG,relief='flat',font=('Sans',10),padx=7,pady=5,
                      highlightthickness=0,takefocus=False)
        b.pack(side='left',padx=2)
        return b

    def label(self,parent,text,color,size,side='left'):
        label = tk.Label(parent,text=text,bg=BG,fg=color,font=('Sans',size))
        label.pack(side=side,padx=4,pady=3)
        return label

    def picture(self,parent,height):
        canvas = tk.Canvas(parent,width=self.sidebar,height=height,bg=PANEL,highlightthickness=0)
        canvas.pack(pady=2)
        canvas.item = canvas.create_image(0,0,anchor='nw')
        return canvas

    def put(self,canvas,im):
        canvas.photo = ImageTk.PhotoImage(im)
        canvas.itemconfig(canvas.item,image=canvas.photo)

    def load(self,name,seed=None):
        self.a,self.commands = load_scene(name,seed)
        self.name = name
        self.frame = self.index = 0
        self.angle = np.pi
        self.span = 3.0
        self.manual = self.paused = self.blocked = False
        self.controls.clear()
        self.nav=Orbit()
        self.drag=self.shown=None
        if self.mode=='Orbit': self.mode=self.last_preset
        self.view = 'Rock detail' if name=='Rocks' else 'Camera'
        self.dirty = True
        self.last = self.last_render = time.monotonic()
        self.fps = 0

    def pause(self):
        if self.paused and not self.manual and self.frame >= len(self.commands):
            self.load(self.name,self.a.seed)
            return
        self.paused = not self.paused
        self.controls.pending.clear()
        self.dirty = True

    def drive(self):
        if not self.manual:
            self.a.chassis.speed=self.a.chassis.turn=0.
            self.last=time.monotonic()-.05
        self.manual = True
        self.paused = False
        self.dirty = True

    def bind_view(self,canvas):
        for button in (1,2,3):
            canvas.bind(f'<ButtonPress-{button}>',self.drag_start)
            canvas.bind(f'<B{button}-Motion>',self.drag_move)
            canvas.bind(f'<ButtonRelease-{button}>',self.drag_end)
        canvas.bind('<Double-Button-1>',self.pick_focus)
        canvas.bind('<Double-Button-2>',lambda e:self.follow_robot() if self.mode in EXTERNAL else None)
        canvas.bind('<MouseWheel>',self.wheel)
        canvas.bind('<Button-4>',self.wheel)
        canvas.bind('<Button-5>',self.wheel)

    def expand(self):
        if self.expanded:
            self.expanded=False
            self.full.place_forget()
            self.full.configure(cursor="")
            self.win.attributes('-fullscreen',False)
        else:
            if self.mode not in EXTERNAL: self.terrain('Overhead')
            self.expanded=True
            self.win.attributes('-fullscreen',True)
            self.full.place(x=0,y=0,relwidth=1,relheight=1)
            self.full.tk.call('raise', self.full._w)
        self.win.update_idletasks()
        self.drag=None
        self.win.focus_set()
        self.dirty=True
        return 'break'

    def take_camera(self):
        if self.mode!='Orbit':
            nose=self.mode=='Nose up'
            self.nav.adopt(self.a,preset(self.a,self.mode=='Chase',self.span,nose),nose)
            self.mode='Orbit'

    def changed_camera(self):
        self.refine=time.monotonic()+.22
        self.dirty=True

    def arena_view(self):
        canvas=self.full if self.expanded else self.soil
        self.nav.arena(canvas.winfo_width(),canvas.winfo_height())
        self.mode='Orbit'
        self.changed_camera()

    def follow_robot(self):
        self.take_camera()
        self.nav.following=True
        self.nav.offset=np.array([0.,0.,.22])
        self.nav.distance=np.clip(self.nav.distance,1.25,4.)
        self.nav.elevation=max(.15,self.nav.elevation)
        self.changed_camera()

    def drag_start(self,event):
        self.win.focus_set()
        if self.mode not in EXTERNAL:
            self.select_row(event)
            return
        action = 'pan' if event.num==2 or event.state&1 else 'look' if event.state&4 else 'orbit'
        self.drag=(event.x,event.y,action)
        event.widget.configure(cursor='fleur' if action=='pan' else 'exchange')

    def drag_move(self,event):
        if self.mode not in EXTERNAL:
            self.select_row(event)
            return
        if self.drag is None: return
        x,y,action=self.drag
        dx,dy=event.x-x,event.y-y
        self.drag=(event.x,event.y,action)
        self.take_camera()
        if action=='pan':
            self.nav.pan(self.a,dx,dy,event.widget.winfo_width())
        else:
            self.nav.rotate(self.a,dx,dy,look=action=='look')
        self.changed_camera()

    def drag_end(self,event):
        self.drag=None
        event.widget.configure(cursor='')
        self.changed_camera()

    def point(self,event):
        if self.shown is None: return None
        return pick(self.shown,event.x,event.y,event.widget.winfo_width(),event.widget.winfo_height())

    def pick_focus(self,event):
        if self.mode not in EXTERNAL:
            self.select_row(event)
            return
        point=self.point(event)
        if point is None: return
        self.take_camera()
        self.nav.focus(self.a,point)
        self.nav.distance=min(self.nav.distance,2.2)
        self.changed_camera()

    def wheel(self,event):
        steps=1 if event.num==4 else -1 if event.num==5 else np.clip(event.delta/120,-4,4)
        self.zoom(.84**steps,self.point(event) if self.mode in EXTERNAL else None)
        return 'break'

    def focus_lost(self):
        if self.win.focus_get() is not None: return
        self.controls.clear()
        self.drag=None
        for canvas in (self.soil,self.full):
            canvas.configure(cursor='')
        if self.manual:
            self.a.chassis.speed=self.a.chassis.turn=0.
            self.paused=True
            self.dirty=True

    def keyup(self,event):
        # X11 auto-repeat emits a release/press pair in a single event batch.
        k=event.keysym.lower()
        if k not in self.releases:
            self.releases[k]=self.win.after(1,self.finish_release,k)

    def finish_release(self,k):
        self.releases.pop(k,None)
        self.controls.release(k)

    def keydown(self,event):
        k=event.keysym.lower()
        if k in self.releases:
            self.win.after_cancel(self.releases.pop(k))
        if k in self.keys: return 'break'
        self.controls.press(k)
        if k=='space': self.pause()
        elif k in ('tab','f11') or (k=='escape' and self.expanded): return self.expand()
        elif k in ('1','2','3'):
            if self.expanded and k=='3': self.expand()
            self.terrain({'1':'Overhead','2':'Chase','3':'Change'}[k])
        elif k in ('home','4'): self.arena_view()
        elif k=='v': self.terrain(PRESETS[(PRESETS.index(self.last_preset)+1)%len(PRESETS)])
        elif k in ('equal','plus','kp_add'): self.zoom(.84)
        elif k in ('minus','kp_subtract'): self.zoom(1/.84)
        elif k=='g': self.follow_robot()
        elif k=='f': self.set_view('Camera')
        elif k=='r': self.load(self.name,self.a.seed)
        elif k in DRIVE_KEYS: self.drive()
        return 'break'

    def terrain(self,m):
        self.mode,self.dirty = m,True
        self.drag=None
        self.nav.zoom_goal=None
        if m in PRESETS:
            self.last_preset=m
            self.span=3.

    def zoom(self,f,anchor=None):
        if self.mode in EXTERNAL:
            self.take_camera()
            self.nav.request_zoom(f,anchor)
        else:
            self.span=np.clip(self.span*f,.65,6.88)
        self.changed_camera()

    def toggle(self):
        self.outline = not self.outline
        self.dirty = True

    def select_row(self,event):
        self.row = np.clip(event.y/max(1,event.widget.winfo_height()),0,1)
        self.dirty = True

    def set_view(self,v):
        self.view,self.dirty = v,True

    def next_rock(self):
        self.index = (self.index+1)%len(self.a.rocks)
        self.set_view('Rock detail')

    def orbit(self):
        self.angle += np.pi/4
        self.set_view('Rock detail')

    def command(self):
        if not self.manual: return self.commands[self.frame]
        return self.controls.sample(self.a.chassis)

    def render(self,previous):
        a = self.a
        canvas=self.full if self.expanded else self.soil
        w,h=max(2,canvas.winfo_width()),max(2,canvas.winfo_height())
        if self.mode in EXTERNAL:
            moving=not self.paused or self.drag is not None or bool(self.refine)
            gpu=cuda_backend.current()
            fast=gpu and self.cad_name=='LANCE CAD'
            cap=(1280 if fast else 640 if gpu else 320) if moving else (1920 if fast else 960)
            width=min(w,cap,round(cap*1.78*w/h))
            height=max(1,round(width*h/w))
            preview=bool(fast or moving)
            view=self.nav.view(a) if self.mode=='Orbit' else None
            if self.mode=='Nose up': view=preset(a,nose_up=True)
            frame = observe(a,width,height,self.mode=='Chase',self.span,preview=preview,view=view)
            self.shown=frame
            mode=self.mode
            if mode=='Orbit':
                mode='Orbit · follow' if self.nav.following else 'Orbit · free'
            im = Image.fromarray(frame['rgb']).resize((w,h),Image.Resampling.BILINEAR)
            if self.expanded:
                draw=ImageDraw.Draw(im)
                state='Paused' if self.paused else ('Manual' if self.manual else self.name)
                draw.rectangle((10,10,520,37),fill=BG)
                draw.text((20,16),f'{state}   {a.chassis.speed:+.2f} m/s   Hull {a.chassis.body_load:.0f} N   {mode}   G follow   Esc exit',fill=TEAL)
                self.put(self.full,im)
                return
            self.put(self.soil,im)
            self.put(self.section,track_profile(a,self.sidebar))
            self.readout.config(text=f'{mode}  ·  {width}×{height}  ·  {self.cad_name}  ·  {a.chassis.speed:+.2f} m/s  ·  Height {a.base[2]*100:+.1f} cm')
            self.hint.config(text='Rear to front   ·   White = loaded     Gray = unloaded')
        else:
            half = np.array([1,h/w])*self.span/2
            center = np.clip(a.pose[:2],half,[6.88,5]-half)
            im,initial,z,delta = ground(a,self.mode,center,self.span,min(h-1,int(self.row*h)),self.outline,w,h)
            self.put(self.soil,im)
            self.put(self.section,section(initial,z).resize((self.sidebar,120)))
            self.readout.config(text=f'{self.mode}  ·  {self.span:.2f} m across     Low {delta.min()*1000:.0f} mm     High {delta.max()*1000:+.0f} mm')
            self.hint.config(text='Drag the section line   ·   Gray = initial     Teal = current')
        pitch,roll = np.degrees(np.arctan(a.grade))
        self.motion.config(text=f'Hull {a.chassis.body_load:.0f} N   ·   Nose {pitch:+.1f}°     Roll {roll:+.1f}°   Z {a.chassis.vertical_accel:+.1f} m/s²')
        if self.paused and self.refine: return
        w,h=self.sidebar,round(self.sidebar*.55)
        if self.view=='Rock detail':
            img = Image.fromarray(inspect_rock(a,self.index,self.angle,w,h))
            style,parts = a.rocks[self.index]
            text = f'Rock {self.index+1}   /   {style}   ·   {sum(len(f) for _,f in parts):,} triangles'
        elif self.view=='LiDAR':
            s = scan(Scene(a),previous,np.random.default_rng(self.frame))
            img = Image.new('RGB',(w,h),PANEL)
            draw = ImageDraw.Draw(img)
            scale = min(w/6.88,h/5)
            for (x,y,t),c in zip(s['truth_xyz'],s['semantic']):
                if c==8 or t>1.5: continue
                i,j = w/2+(x-3.44)*scale,h/2+(2.5-y)*scale
                draw.rectangle((i,j,i+1,j+1),fill=tuple(PALETTE[c]))
            text = f"LiDAR  ·  {len(s['beam'])} returns   /   Top view, self hits hidden"
        else:
            width = w
            height = round(width*h/w)
            rgb = camera(Scene(a),intrinsics(width,height,90),width,height,
                         np.random.default_rng(self.frame))['rgb']
            img = Image.fromarray(rgb).resize((w,h),Image.Resampling.BILINEAR)
            text = 'Front camera   /   90° horizontal field of view'
        self.put(self.sensor,img)
        self.status.config(text=text)
        done = not self.manual and self.frame >= len(self.commands)
        self.pause_btn.config(text='Restart' if done else 'Resume' if self.paused else 'Pause')
        mode = 'Manual' if self.manual else self.name
        state = 'Running'
        if self.manual:
            state = ' + '.join(sorted(self.keys & DRIVE_KEYS)).upper() or 'Brake'
        if self.blocked: state = 'Contact with '+a.contact
        if self.paused: state = 'Paused'
        now = time.monotonic()
        interval = now-self.last_render
        self.last_render = now
        if 0<interval<.5:
            self.fps = .8*self.fps+.2/interval if self.fps else 1/interval
        self.info.config(text=f'{self.fps:.1f} FPS   ·   {mode}   ·   {state}   ·   Seed {a.seed}   ·   {self.frame/20:.2f} s   ·   Hopper {a.hopper:.2f} kg   ·   Heading {np.degrees(a.pose[2])%360:.0f}°')

    def tick(self):
        now = time.monotonic()
        delta=min(.1,now-self.camera_time)
        self.camera_time=now
        if self.mode=='Orbit' and self.nav.advance_zoom(self.a,delta):
            self.changed_camera()
        if self.keys & MOTION_KEYS:
            self.take_camera()
            self.nav.move(self.a,self.keys,delta)
            self.changed_camera()
        if self.refine and now>=self.refine and self.drag is None:
            self.refine=0.
            self.dirty=True
        previous = self.a.R,self.a.base
        steps = min(2 if self.manual else 5,int((now-self.last)*20))
        if self.paused: self.last = now
        elif steps:
            self.last = max(self.last+steps/20,now-.05)
            for _ in range(steps):
                if not self.manual and self.frame>=len(self.commands):
                    self.paused = True
                    break
                previous = self.a.R,self.a.base
                self.blocked = self.a.step(*self.command())
                self.frame += 1
            if not self.manual and self.frame>=len(self.commands):
                self.paused = True
            self.dirty = True
        if self.dirty:
            self.render(previous)
            self.dirty = False
        self.win.after(5 if not self.paused or self.refine else 20,self.tick)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene',choices=PLANS,default='Cross')
    parser.add_argument('--cpu',action='store_true')
    args = parser.parse_args()
    cuda_backend.configure(args.cpu)
    try:
        window = tk.Tk()
    except tk.TclError as exc:
        raise SystemExit(f'Open a terminal on the graphical desktop to run LunarSim. {exc}')
    window.title('LunarSim')
    window.configure(bg=BG)
    loading=tk.Label(window,text="Preparing the arena and LANCE model…",font=('Sans',14),
                     bg=BG,fg=TEAL,padx=42,pady=36)
    loading.pack()
    window.update()
    Simulator(window,args.scene)
    loading.destroy()
    window.mainloop()
