"""Headless regression tests for manual controls and orbit views."""
import unittest

import numpy as np

from arena import Arena
from controls import ManualInput
from navigation import Orbit, pick
from observer import observe, preset
from sensors import Scene


class DrivingTests(unittest.TestCase):
    def setUp(self):
        self.a = Arena(4,0,[])
        self.pad = ManualInput()

    def tick(self):
        return self.a.step(*self.pad.sample(self.a.chassis))

    def test_tap_hold_and_brake(self):
        self.pad.press('w')
        self.pad.release('w')
        self.tick()
        first = self.a.pose.copy()
        self.assertGreater(first[0],1.)
        self.tick()
        np.testing.assert_array_equal(self.a.pose,first)
        for _ in range(9):
            self.pad.press('w')
            self.tick()
        self.pad.release('w')
        stop = self.a.pose.copy()
        self.tick()
        np.testing.assert_array_equal(stop,self.a.pose)
        self.pad.press('a')
        self.tick()
        self.assertGreater(self.a.pose[2],stop[2])
        self.pad.clear()
        stop = self.a.pose.copy()
        self.tick()
        np.testing.assert_array_equal(stop,self.a.pose)

    def test_block_and_retreat(self):
        a = self.a
        a.pose[:] = [6.265,3.4,0]
        a.attitude()
        self.assertFalse(a.blocked(a.pose))
        self.pad.press('w')
        self.tick()
        self.assertTrue(self.tick())
        self.assertEqual(a.contact,'wall')
        x = a.pose[0]
        self.pad.release('w')
        self.pad.press('s')
        self.assertFalse(self.tick())
        self.assertLess(a.pose[0],x)
        self.assertFalse(a.blocked(a.pose))

    def test_corner_allows_retreat_when_turn_is_blocked(self):
        a = self.a
        a.pose[:] = [.6601,3.1,0]
        a.attitude()
        self.pad.press('a')
        self.pad.press('w')
        before = a.pose.copy()
        self.assertTrue(self.tick())
        self.assertGreater(a.pose[0],before[0])
        self.assertFalse(a.blocked(a.pose))


class CameraTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.a = Arena(1,0,[])

    def test_adopt_and_rotate(self):
        cam = Orbit()
        for chase in (False,True):
            view = preset(self.a,chase)
            cam.adopt(self.a,view)
            for x,y in zip(cam.view(self.a),view):
                np.testing.assert_allclose(x,y,atol=1e-9)
            cam.rotate(self.a,125,53)
            R,eye,_ = cam.view(self.a)
            np.testing.assert_allclose(R.T@R,np.eye(3),atol=1e-9)
            np.testing.assert_allclose(eye+cam.distance*R[:,2],cam.center(self.a))
            cam.rotate(self.a,20,12,True)
            np.testing.assert_allclose(cam.view(self.a)[1],eye,atol=1e-9)

    def test_pick_and_zoom(self):
        cam = Orbit()
        cam.arena(321,201)
        frame = observe(self.a,321,201,view=cam.view(self.a),preview=True)
        point = pick(frame,80,100,321,201)
        self.assertAlmostEqual(point[2],0,places=5)
        before = point-cam.view(self.a)[1]
        cam.zoom(self.a,.7,point)
        np.testing.assert_allclose(point-cam.view(self.a)[1],.7*before,atol=1e-10)
        cam.pan(self.a,55,10,321)
        self.assertFalse(cam.following)
        old = cam.target.copy()
        cam.move(self.a,{'i','l','u'},.05)
        self.assertTrue((cam.target>old).all())
        cam.zoom(self.a,1e-6)
        self.assertGreater(cam.distance,0.)

    def test_ray_enters_arena_at_low_angle(self):
        scene = Scene(self.a,False)
        scene.objects = scene.objects[1:].copy()
        # At z=0.001 the ray is still outside the grid, then enters at x=0.
        d = np.array([[1.,0.,-.01]])
        d /= np.linalg.norm(d)
        hit = scene.trace([-.5,3.1,.0055],d)
        self.assertEqual(hit[3][0],1)
        np.testing.assert_allclose(hit[1][0],[.05,3.1,0],atol=1e-7)


if __name__=='__main__':
    unittest.main()
