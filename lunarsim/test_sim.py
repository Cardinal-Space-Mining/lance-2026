import unittest
import numpy as np

from arena import Arena, CELL, RATIO, box, relax
from sensors import KSC, LR, LIDAR, Scene, camera, intrinsics, scan


class SurfaceTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.a=Arena(7,0,[])

    def test_exact_plane_and_nearest_solid(self):
        a=Arena(3,0,[])
        a.geom.add(box([2,2,.2],[.2,.2,.4]),100)
        s=Scene(a,robot=False)
        r,xyz,n,c,inst,*_=s.trace([1,2,.3],np.array([[1,0,0],[0,0,-1],[0,.6,-.8]]))
        np.testing.assert_allclose(r,[.9,.3,.375])
        np.testing.assert_allclose(n,[[-1,0,0],[0,0,1],[0,0,1]])
        np.testing.assert_array_equal(c,[2,1,1])
        np.testing.assert_array_equal(inst,[1,0,0])

    def test_cross_sensor_plane(self):
        s=Scene(self.a)
        rng=np.random.default_rng(70)
        f=camera(s,intrinsics(81,51,90),81,51,rng,True)
        self.assertAlmostEqual(f['depth'][25,40],.69/np.sin(np.deg2rad(20)),places=5)
        l=scan(s,(self.a.R,self.a.base),rng,True)
        soil=l['semantic']==1
        self.assertGreater(soil.sum(),100)
        pts=l['pts_mm'][soil]/1000@LR.T+LIDAR+self.a.base
        np.testing.assert_allclose(pts,l['truth_xyz'][soil],atol=.0009)
        np.testing.assert_allclose(pts[:,2],0,atol=.0009)
        self.assertEqual(len(KSC),5040)
        self.assertEqual(len(set(KSC[:,1])),14)

    def test_detailed_mesh(self):
        a=Arena(13,0,[['rock',2,2,.45,.34,.27,'block']])
        v,f=a.rocks[0][1][0]
        self.assertEqual(len(f),20480)
        edges=np.sort(np.stack([f,np.roll(f,1,axis=1)],axis=-1).reshape(-1,2),axis=1)
        self.assertTrue(np.all(np.unique(edges,axis=0,return_counts=True)[1]==2))
        # Brute-force intersections along the vertical line through the rock.
        tri=v[f]
        m=(tri[:,1:,:2]-tri[:,:1,:2]).transpose(0,2,1)
        uv=np.linalg.solve(m,(2-tri[:,0,:2])[:,:,None])[:,:,0]
        z=tri[:,0,2]+np.sum(uv*(tri[:,1:,2]-tri[:,:1,2]),axis=1)
        expected=z[(uv>=0).all(1)&(uv.sum(1)<=1)].max()
        r,xyz,n,c,inst,*_=Scene(a,False).trace([2,2,1],np.array([[0,0,-1]]))
        self.assertEqual((c[0],inst[0]),(2,1))
        self.assertAlmostEqual(xyz[0,2],expected,places=8)
        self.assertGreater(n[0,2],0)

    def test_default_rock_scale(self):
        from scipy.spatial import ConvexHull
        from scipy.spatial.distance import pdist
        a=Arena(7,0)
        for _,parts in a.rocks:
            v=np.vstack([p for p,_ in parts])
            footprint=v[ConvexHull(v[:,:2]).vertices,:2]
            self.assertLessEqual(pdist(footprint).max(),.445001)
            self.assertLessEqual(v[:,2].max(),.225001)
        custom=Arena(7,0,[['rock',2,2,.7,.6,.48,'block']])
        self.assertGreater(custom.rocks[0][1][0][0][:,2].max(),.225)

    def test_repeatability(self):
        a,b=Arena(21),Arena(21)
        np.testing.assert_array_equal(a.z,b.z)
        np.testing.assert_array_equal(a.geom.planes,b.geom.planes)
        self.assertGreater(np.std(a.z),.01)
        self.assertGreater(len(set(s for s,_ in a.rocks)),1)

    def test_track_settles_and_responds_to_soil(self):
        a=Arena(4,0,[])
        a.loose.fill(.12)
        for _ in range(10): a.step(0,0)
        prior=a.z.copy()
        for _ in range(20): a.step(0,0)
        self.assertLess(np.abs(a.z-prior).max(),.0005)
        b=Arena(4,0,[])
        b.loose.fill(.004)
        b.step(0,0)
        self.assertLess(a.z.min(),b.z.min())
        self.assertGreater(a.z.max(),.002)

    def test_high_center_and_scrape(self):
        a=Arena(4,0,[])
        a.loose.fill(.01)
        # A narrow ridge fits entirely between the belts.
        a.z[357:374,84:117]=.135
        initial=a.mass()
        a.attitude()
        self.assertGreater(a.chassis.body_load,300)
        self.assertLess(a.chassis.forces.sum(),300)
        self.assertGreater(a.base[2],.015)
        for _ in range(8): a.step(.25,.25)
        self.assertLess(a.z[365,90],.135)
        self.assertGreater(a.pose[0],1.)
        self.assertAlmostEqual(a.mass(),initial,places=7)

    def test_raised_cutter_contacts_without_collecting(self):
        a=Arena(4,0,[])
        a.z[355:376,149:157]=.055
        initial=a.mass()
        a.step(.2,.2)
        self.assertGreater(a.chassis.body_load,10)
        self.assertGreater(a.grade[0],0)
        self.assertLess(a.z[365,150],.055)
        self.assertEqual(a.hopper,0.)
        self.assertAlmostEqual(a.mass(),initial,places=7)

    def test_loose_surface_slips_on_stable_bank(self):
        for layer in (0.,.001,.05):
            z=np.array([[.012,0.,0.]],float)
            loose=np.full_like(z,layer)
            relax(z,loose,np.array([[False,False,True]]),6)
            self.assertAlmostEqual(z[0,0],.012-min(layer,.0028),delta=.00015)

    def test_pivot_sinks_and_builds_ridges(self):
        from arena import local,X,Y
        a=Arena(11,0,[])
        for _ in range(100): a.step(-.22,.22)
        self.assertLess(a.base[2],-.015)
        self.assertGreater(a.z.max(),.025)
        self.assertGreater(a.z.clip(0).sum()*CELL**2,.004)
        x,y,yaw=a.pose
        u,v=local(X-x,Y-y,yaw)
        gap=a.z-a.base[2]-a.grade[0]*u-a.grade[1]*v
        belt=a.belts(u,v)
        self.assertLessEqual(np.max(gap[belt]-.038*np.maximum(0,abs(u[belt])-.165)),.002001)
        self.assertAlmostEqual(a.mass(),a.original_mass,places=7)

    def test_full_hopper_builds_forward_berm(self):
        a=Arena(11,0,[])
        a.hopper=37.65
        initial=a.mass()
        for _ in range(60): a.step(0,0,.09)
        self.assertAlmostEqual(a.hopper,37.7)
        self.assertGreater(a.z[340:390,170:200].max(),.05)
        self.assertGreater(np.std(a.z[356:375,155]),.001)
        self.assertAlmostEqual(a.mass(),initial,places=7)

    def test_loaded_idle_settles(self):
        a=Arena(4,0,[])
        a.hopper=37.7
        for _ in range(30): a.step(0,0)
        prior=a.base[2]
        for _ in range(20): a.step(0,0)
        self.assertGreater(a.base[2],-.025)
        self.assertAlmostEqual(a.base[2],prior,delta=.001)

    def test_trench_crossing(self):
        # Median band is wide enough to support both belts on the bottom.
        a=Arena(11,0,[['trench',2.35,3.65,1.9,1.1,.12,np.pi/2]])
        motion=[]
        for _ in range(230):
            a.step(.32,.32)
            motion.append([a.pose[0],a.base[2],a.grade[0],a.chassis.speed,a.chassis.vertical_accel])
        x,z,pitch,speed,accel=np.array(motion).T
        self.assertLess(z.min(),-.105)
        self.assertLess(pitch.min(),-.12)
        self.assertGreater(pitch.max(),.12)
        self.assertGreater(abs(accel).max(),.2)
        self.assertLess(speed[(x>2.5)&(x<3)].min(),.20)
        self.assertGreater(x[-1],3.35)
        self.assertGreater((a.z-a.initial).clip(0).sum()*CELL**2,.010)
        self.assertLess(abs(z[-1]),.025)
        self.assertGreater(speed[-1],.25)
        self.assertAlmostEqual(a.mass(),a.original_mass,places=7)

    def test_bridge_and_one_sided_contact(self):
        a=Arena(8,0,[['trench',1.,3.65,1.7,.26,.10,np.pi/2]])
        self.assertLess(abs(a.base[2]),.025)
        self.assertTrue((a.chassis.forces[:,3]==0).all())
        b=Arena(8,0,[['trench',1.,3.966,1.3,.36,.09,0]])
        self.assertLess(b.grade[1],-.10)
        self.assertLess(b.base[2],-.03)
        self.assertGreater(b.base[2],-.07)

    def test_observers_and_sensor_pose(self):
        from observer import observe
        a=Arena(5,0,[['trench',1.,3.966,1.3,.36,.09,0]])
        for follow in [False,True]:
            view=observe(a,160,100,follow)
            self.assertGreater((view['semantic']==8).sum(),150)
            self.assertLessEqual(view['semantic'].max(),8)
            preview=observe(a,160,100,follow,preview=True)
            self.assertGreater(np.mean(view['semantic']==preview['semantic']),.995)
        front=camera(Scene(a),intrinsics(81,51,90),81,51,None,True)
        self.assertAlmostEqual(front['T_world_camera'][2,3],(a.base+a.R@[.575,0,.69])[2])
        self.assertGreater(abs(front['T_world_camera'][2,0]),.08)

    def test_relaxation(self):
        z=np.zeros((51,51))
        z[21:30,21:30]=.15
        L=z.copy()
        initial=(z-(1-RATIO)*L).sum()
        relax(z,L,np.zeros_like(z,bool),120)
        self.assertAlmostEqual((z-(1-RATIO)*L).sum(),initial)
        self.assertLess(np.max(abs(np.diff(z,axis=0)))/CELL,.81)

    def test_drive_dig_dump(self):
        a=Arena(12)
        before=a.z.copy()
        for _ in range(45): a.step(.08,.08,.09)
        self.assertGreater(a.hopper,5)
        self.assertLess((a.z-before).min(),-.05)
        for _ in range(15): a.step(-.2,.2)
        for _ in range(70): a.step(0,0,0,True)
        self.assertEqual(a.hopper,0)
        self.assertGreater((a.z-before).max(),.06)
        self.assertGreaterEqual(a.loose.min(),0)
        self.assertAlmostEqual(a.mass(),a.original_mass,places=7)
        self.assertTrue(a.blocked([3.4,2.4,0]))
        self.assertTrue(a.blocked([.1,1,0]))


if __name__=='__main__':
    unittest.main()
