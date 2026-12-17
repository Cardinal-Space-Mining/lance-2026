"""Thin CUDA driver/NVRTC bindings. No engine or external Python GPU runtime."""
import ctypes as ct
import os
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
P, I, D = ct.c_void_p, ct.c_int, ct.c_double
_active = None


def enable():
    global _active
    if _active is None:
        _active = CUDA()
    return _active


def current():
    return _active


def checked(status, what):
    if status:
        raise RuntimeError(f'{what} failed (code {status})')


def compiler():
    import sys
    paths = [os.environ.get('LUNARSIM_NVRTC'), 'libnvrtc.so.13', 'libnvrtc.so.12']
    for root in (Path(sys.prefix), HERE.parents[1]/'.venv-rocks'):
        paths.extend(root.glob('lib/python*/site-packages/nvidia/*/lib/libnvrtc.so.*'))
    for path in paths:
        if not path: continue
        try:
            return ct.CDLL(str(path))
        except OSError:
            pass
    raise RuntimeError('Set LUNARSIM_NVRTC to libnvrtc.so or install nvidia-cuda-nvrtc')


def compile_ptx(arch):
    rtc = compiler()
    program = P()
    source = (HERE/'geometry.h').read_text() + '\n' + (HERE/'kernels.cu').read_text()
    source += '\n' + (HERE/'soil.cu').read_text()
    checked(rtc.nvrtcCreateProgram(ct.byref(program),source.encode(),b'lunarsim.cu',0,None,None),'NVRTC')
    options = (ct.c_char_p*2)(b'--std=c++17', f'--gpu-architecture=compute_{arch}'.encode())
    result = rtc.nvrtcCompileProgram(program, len(options),options)
    size = ct.c_size_t()
    if result:
        rtc.nvrtcGetProgramLogSize(program,ct.byref(size))
        log = ct.create_string_buffer(size.value)
        rtc.nvrtcGetProgramLog(program,log)
        raise RuntimeError(log.value.decode())
    checked(rtc.nvrtcGetPTXSize(program,ct.byref(size)), 'PTX size')
    data = ct.create_string_buffer(size.value)
    checked(rtc.nvrtcGetPTX(program,data), 'PTX')
    rtc.nvrtcDestroyProgram(ct.byref(program))
    return data


class CUDA:
    def __init__(self):
        self.driver = ct.CDLL('libcuda.so.1')
        self.call('cuInit',0)
        self.context = P()
        self.call('cuDevicePrimaryCtxRetain',ct.byref(self.context),0)
        self.call('cuCtxSetCurrent',self.context)
        name = ct.create_string_buffer(128)
        self.call('cuDeviceGetName',name,128,0)
        self.name = name.value.decode()
        self.module = P()
        self.call('cuModuleLoadData',ct.byref(self.module),compile_ptx(self.compute_capability()))
        self.functions = {}
        self.buffers = {}
        self.static = {}
        print('CUDA active on',self.name,flush=True)

    def call(self,name,*args):
        checked(getattr(self.driver,name)(*args),name)

    def compute_capability(self):
        # CU_DEVICE_ATTRIBUTE_COMPUTE_CAPABILITY_MAJOR / _MINOR
        major, minor = I(), I()
        self.call('cuDeviceGetAttribute',ct.byref(major),75,0)
        self.call('cuDeviceGetAttribute',ct.byref(minor),76,0)
        return major.value*10 + minor.value

    def buffer(self,key,n):
        ptr,capacity = self.buffers.get(key,(P(),0))
        if n>capacity:
            if capacity:
                self.call('cuMemFree_v2',ptr)
            self.call('cuMemAlloc_v2',ct.byref(ptr),ct.c_size_t(n))
            self.buffers[key] = ptr,n
        return ptr

    def upload(self,key,array,constant=False):
        assert array.flags.c_contiguous
        ptr = self.buffer(key,array.nbytes)
        if constant and self.static.get(key) is array:
            return ptr
        self.call('cuMemcpyHtoD_v2',ptr,P(array.ctypes.data),ct.c_size_t(array.nbytes))
        if constant:
            self.static[key] = array
        return ptr

    def read(self,key,out):
        ptr,size = self.buffers[key]
        assert out.nbytes<=size and out.flags.c_contiguous
        self.call('cuMemcpyDtoH_v2',P(out.ctypes.data),ptr,ct.c_size_t(out.nbytes))
        return out

    def launch(self,name,blocks,*args,threads=128):
        if name not in self.functions:
            fn = P()
            self.call('cuModuleGetFunction',ct.byref(fn),self.module,name.encode())
            self.functions[name] = fn
        params = (P*len(args))(*(ct.addressof(v) for v in args))
        self.call('cuLaunchKernel',self.functions[name],blocks,1,1,threads,1,1,0,None,params,None)

    def geometry(self,s):
        a = s.a
        h,w = s.height.shape
        cad = [self.upload('cad'+str(i),buf,i<2) for i,buf in enumerate(s.cad)] if s.cad else [P()]*3
        return (I(w), I(h), I(len(s.objects)), D(s.height.max()+.001),
                self.upload('surface',s.height),self.upload('objects',s.objects),
                self.upload('planes',s.planes),self.upload('nodes',a.nodes,True) if a.tris.size else P(),
                self.upload('tris',a.tris,True) if a.tris.size else P(),*cad)

    def trace(self,s,o,d,out,lights,shade):
        if not len(d): return
        self.launch('cast_rays',(len(d)+127)//128,*self.geometry(s),I(len(d)),
                    self.upload('origin',o),self.upload('rays',d),self.buffer('hits',out.nbytes),
                    self.upload('lamps',lights) if lights is not None else P(),
                    self.buffer('shade',shade.nbytes))
        self.read('hits',out)
        if lights is not None:
            self.read('shade',shade)

    def raster(self,s,geometry,key,eye,projection,w,h):
        matrix=self.upload(key+'matrix',np.ascontiguousarray(np.vstack([eye,projection]),float))
        pixels=self.buffer(key,w*h*8)
        self.call('cuMemsetD8_v2',pixels,255,ct.c_size_t(w*h*8))
        cad=len(s.cad[1])
        rocks=len(s.a.tris)
        rows,cols=s.height.shape
        n=cad+rocks+2*(rows-1)*(cols-1)
        self.launch('raster',(n+127)//128,I(n),I(cad),I(rocks),geometry[-2],geometry[-1],geometry[8],geometry[0],geometry[4],matrix,I(w),I(h),pixels)
        return pixels,matrix

    def render(self,s,K,w,h,R,o,lights,light_rng,rng,clean):
        view = np.ascontiguousarray(np.vstack([o,(R@np.linalg.inv(K)).T]),float)
        n = len(s.a.rocks)+1
        pigments = light_rng.uniform(.13,.39,(n,1))*light_rng.uniform(.86,1.1,(n,3))
        outputs = dict(rgb=np.empty((h,w,3),'u1'),depth=np.empty((h,w),'f'),
                       semantic=np.empty((h,w),'u1'),instance=np.empty((h,w),'u2'))
        geom=self.geometry(s)
        visible=shadow=projection=P()
        if s.cad and getattr(s,'preview',False):
            visible,_=self.raster(s,geom,'visible',o,K@R.T,w,h)
            forward=s.a.base+[0.,0.,.26]-lights[0]
            forward/=np.linalg.norm(forward)
            right=np.cross(forward,[0.,1.,0.])
            right/=np.linalg.norm(right)
            lamp=np.stack([right,np.cross(forward,right),forward])
            f=185*np.linalg.norm(lights[0]-s.a.base)
            proj=np.array([[f,0,256],[0,f,256],[0,0,1]])@lamp
            shadow,projection=self.raster(s,geom,'shadow',lights[0],proj,512,512)
        self.launch('render',(w*h+127)//128,*geom,I(w),I(h),
                    self.upload('view',view),self.upload('lamps',lights),
                    self.upload('pigments',pigments),self.upload('color',s.a.color,True),
                    self.upload('labels',s.labels),D(light_rng.uniform(.86,1.14)),
                    I(0 if clean else int(rng.integers(2**31))),I(clean),
                    *(self.buffer(k,v.nbytes) for k,v in outputs.items()),visible,shadow,projection,
                    I(len(s.cad[1]) if s.cad else 0),I(len(s.a.tris)))
        for k,v in outputs.items():
            self.read(k,v)
        return outputs

    def soil(self,a,s,left,right,v,omega,cut,dump,dt):
        x,y,yaw = a.pose
        a.travel += np.array([left,right])*dt
        params = np.array([x-s[1].start*.01,y-s[0].start*.01,np.cos(yaw),np.sin(yaw),
                           a.base[2],*a.grade,v,omega,left,right,*a.travel,dt,cut,dump,
                           *a.chassis.forces.sum(axis=1),*a.chassis.offset.ravel(),
                           s[1].start*.01,s[0].start*.01,a.seed%997,a.track_mobility],float)
        fields = (a.z,a.loose,a.peak,a.tracks)
        state = np.stack([field[s] for field in fields],axis=-1)
        h,w = state.shape[:2]
        mass = np.array([a.hopper],float)
        base = (self.upload('state',state),self.upload('fixed',np.ascontiguousarray(a.fixed[s])),
                I(w),I(h))
        heaps = self.buffer('heaps',w*h*8)
        self.call('cuMemsetD8_v2',heaps,0,ct.c_size_t(w*h*8))
        args = (*base,self.upload('step',params),self.upload('mass',mass),heaps)
        self.launch('press',2,*args,threads=256)
        blocks = (w*h+127)//128
        self.launch('scatter_soil',blocks,*args)
        if cut or dump:
            self.launch('excavate',1,*args,threads=256)
        mask=a.slump_mask(s,cut)
        if mask is not None:
            self.upload('fixed',mask)
        for sweep in range(6):
            for phase in range(8):
                self.launch('avalanche',blocks,*base,I(7-phase if sweep%2 else phase))
        self.read('state',state)
        a.hopper = float(self.read('mass',mass)[0])
        for i,field in enumerate(fields):
            field[s] = state[:,:,i]


    def ground(self,a,mode,center,scale,row,w,h):
        rgb = np.empty((h,w,3),'u1')
        section = np.empty((2,w),'f')
        delta = np.empty((h,w),'f')
        self.launch('relief',(w*h+127)//128,self.upload('initial',a.initial,True),
                    self.upload('terrain',a.z),self.upload('color',a.color,True),
                    I(w),I(h),D(center[0]),D(center[1]),D(scale),
                    I(['Change','Soil','Before'].index(mode)),I(row),
                    self.buffer('plot',rgb.nbytes),self.buffer('section',section.nbytes),
                    self.buffer('delta',delta.nbytes))
        self.read('plot',rgb)
        self.read('section',section)
        self.read('delta',delta)
        return rgb,section[0],section[1],delta


def configure(cpu):
    if cpu:
        print("CPU mode selected")
        return
    try:
        enable()
    except (RuntimeError,OSError) as exc:
        raise SystemExit(f"CUDA initialization failed. {exc}\nUse --cpu to explicitly request the CPU backend.")
