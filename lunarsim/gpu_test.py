"""Check the actual CUDA kernels and benchmark one full LANCE cycle."""
import time
import unittest
import numpy as np
from live import load_scene
from sensors import Scene, camera, scan, intrinsics
from cuda_backend import enable
import test_sim
import test_navigation


def exposure(a):
    return camera(Scene(a),intrinsics(640,360,90),640,360,None,True)


if __name__=='__main__':
    a,commands=load_scene('Dig')
    ref=exposure(a)
    gpu=enable()
    im=exposure(a)
    mask=im['semantic']==ref['semantic']
    print('CPU/GPU class agreement',mask.mean(),'depth MAE',np.abs(im['depth']-ref['depth'])[mask].mean())
    assert mask.mean()>.999
    assert np.abs(im['depth']-ref['depth'])[mask].mean()<.0001
    rng=np.random.default_rng(0)
    times=[]
    errors=[]
    held=[]
    for i,command in enumerate(commands):
        previous=a.R,a.base
        start=time.perf_counter()
        a.step(*command)
        soil=time.perf_counter()
        scan(Scene(a),previous,rng)
        lidar=time.perf_counter()
        if i%5==0:
            exposure(a)
            times.append([soil-start,lidar-soil,time.perf_counter()-lidar])
        errors.append(abs(a.mass()-a.original_mass))
        held.append(a.hopper)
    print('Median milliseconds for soil, lidar and camera',np.median(times,axis=0)*1000)
    print('Max mass error kg',max(errors),'peak hopper kg',max(held),'final hopper kg',a.hopper)
    assert max(errors)<1e-7 and 20<max(held)<38 and a.hopper==0
    tests=unittest.TestSuite(unittest.defaultTestLoader.loadTestsFromModule(m)
                             for m in (test_sim,test_navigation))
    results=unittest.TextTestRunner(verbosity=2).run(tests)
    raise SystemExit(not results.wasSuccessful())
