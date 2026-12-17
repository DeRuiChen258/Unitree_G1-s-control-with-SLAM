"""Actual depth-ray geometry only; never interpret missing ground as free."""
import unittest
import numpy as np
from scipy.spatial.transform import Rotation
import visual_navigation as n


class DepthFreeSpaceTests(unittest.TestCase):
    K=np.array([[100.,0,50.],[0,100.,40.],[0,0,1.]])
    lo=np.array([-.2,-.2,1.]);hi=np.array([.2,.2,2.])

    def test_observed_volume_free_surface_occupied_and_occluder_unknown(self):
        for z,free,occupied in [(3.,True,False),(1.5,False,True),(.5,False,False),(float('nan'),False,False),(0.,False,False)]:
            m=n.DepthFreeSpace();depth=np.full((80,100),z,np.float32);m.observe(0,depth,self.K,np.eye(4),0.,1)
            r=m.box(self.lo,self.hi,.1);self.assertEqual(r.free,free);self.assertEqual(r.occupied,occupied);self.assertGreater(r.rays,0)
        m=n.DepthFreeSpace();self.assertFalse(m.box(self.lo,self.hi,0.).free)

    def test_explicit_zero_miss_contract_uses_radial_range_and_keeps_invalid_unknown(self):
        for sentinel,expected in [(0.,True),(float('nan'),False),(-1.,False),(float('inf'),False)]:
            m=n.DepthFreeSpace();d=np.full((80,100),sentinel,np.float32)
            m.observe(0,d,self.K,np.eye(4),0.,1,15.,3.)
            r=m.box(self.lo,self.hi,.1);self.assertEqual(r.free,expected);self.assertFalse(r.occupied)
        # The box is within a 3m optical-z far plane but its oblique rays
        # extend beyond the actual 3m RADIAL far range and remain unknown.
        m=n.DepthFreeSpace();d=np.zeros((80,100),np.float32)
        m.observe(0,d,self.K,np.eye(4),0.,1,15.,3.)
        self.assertFalse(m.box(np.array([.9,-.1,2.8]),np.array([1.,.1,2.9]),.1).free)
        self.assertFalse(m.box(np.array([-.1,-.1,3.]),np.array([.1,.1,3.1]),.1).free)
        # A real hit still wins, and an explicitly invalid pixel blocks a miss view.
        d[40,50]=1.5;m=n.DepthFreeSpace();m.observe(0,d,self.K,np.eye(4),0.,1,15.,3.)
        self.assertTrue(m.box(self.lo,self.hi,.1).occupied)
        d[40,50]=np.nan;m=n.DepthFreeSpace();m.observe(0,d,self.K,np.eye(4),0.,1,15.,3.)
        self.assertFalse(m.box(self.lo,self.hi,.1).free)
        for bad in [-1.,.05,float('nan'),51.]:
            with self.assertRaises(ValueError):m.observe(1,d,self.K,np.eye(4),0.,1,15.,bad)

    def test_pose_and_owned_snapshot_and_camera_conflict(self):
        m=n.DepthFreeSpace();T=np.eye(4);T[:3,:3]=Rotation.from_euler('y',np.pi/2).as_matrix();T[:3,3]=[.4,-.2,.5]
        # Camera z becomes world x; this is the same rectangular volume.
        lo=np.array([1.4,-.4,.3]);hi=np.array([2.4,0.,.7]);depth=np.ones((80,100),np.float32)*3.
        m.observe(0,depth,self.K,T,0.,1);depth[:]=0.
        self.assertTrue(m.box(lo,hi,.1).free)
        m.observe(1,np.ones((80,100),np.float32)*1.5,self.K,T,.1,1)
        r=m.box(lo,hi,.1);self.assertFalse(r.free);self.assertTrue(r.occupied)
        m.observe(1,np.ones((80,100),np.float32)*3.,self.K,T,.2,2)
        self.assertTrue(m.box(lo,hi,.2).free)
        self.assertFalse(m.box(lo,hi,.8).free)
        self.assertFalse(m.box(lo,hi,.19).free and m.box(lo,hi,.19).camera_id==1)

    def test_time_intrinsic_rigid_pose_dimensions_and_strides(self):
        m=n.DepthFreeSpace();d=np.ones((80,100),np.float32)*3.
        m.observe(0,d,self.K,np.eye(4),0.,1)
        with self.assertRaises(ValueError):m.observe(0,d,self.K,np.eye(4),0.,2)
        with self.assertRaises(ValueError):m.observe(0,d,self.K,np.eye(4),.1,1)
        for invalid in [d.astype(float),d[::-1],d[:,::-1]]:
            with self.assertRaises(ValueError):m.observe(1,invalid,self.K,np.eye(4),0.,1)
        bad=np.eye(4);bad[0,0]=2.
        with self.assertRaises(ValueError):m.observe(1,d,self.K,bad,0.,1)
        bad_k=np.array([[1.,1.,0.],[1.,1.,0.],[0.,0.,1.]])
        with self.assertRaises(ValueError):m.observe(1,d,bad_k,np.eye(4),0.,1)
        with self.assertRaises(ValueError):m.box(self.lo,self.lo,0.)
        self.assertFalse(m.box(np.array([10.,0.,1.]),np.array([11.,.1,2.]),.1).free)

    def test_bounded_observation_memory_does_not_override_newer_surfaces(self):
        m=n.DepthFreeSpace();far=np.full((80,100),3.,np.float32);surface=np.full((80,100),1.5,np.float32)
        m.observe(0,far,self.K,np.eye(4),0.,1)
        away=np.eye(4);away[:3,:3]=Rotation.from_euler('y',np.pi).as_matrix()
        m.observe(0,far,self.K,away,.1,2)
        self.assertTrue(m.box(self.lo,self.hi,.6,maximum_age=2.).free)
        self.assertFalse(m.box(self.lo,self.hi,.6,maximum_age=.5).free)
        m.observe(1,surface,self.K,np.eye(4),.6,1)
        self.assertTrue(m.box(self.lo,self.hi,.6,maximum_age=2.).occupied)
        m.observe(0,far,self.K,np.eye(4),.7,3)
        self.assertTrue(m.box(self.lo,self.hi,.7,maximum_age=2.).free)
        for i in range(40):m.observe(0,far,self.K,away,.8+i*.01,i+4)
        self.assertFalse(m.box(self.lo,self.hi,1.2,maximum_age=2.).free)


if __name__=='__main__':unittest.main()
