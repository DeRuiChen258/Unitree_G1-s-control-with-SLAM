"""Measured support plus native raw-ray tests for the guarded edge case."""
import unittest
import numpy as np
import visual_navigation as nav
from visual_runtime.edge_clearance import observed_edge_clearance
from test_navigation import plane


class ObservedEdgeTests(unittest.TestCase):
    def terrain(self,jump=-.15,missing=.06,width=.8):
        m=nav.NavigationMap(-2.,-2.,.04,125,125)
        points=np.vstack([plane(-1.,.3-missing/2,-width,width,.15,spacing=.008),
                          plane(.3+missing/2,1.,-width,width,.15+jump,spacing=.008)])
        m.update(np.ascontiguousarray(points),0.)
        return m

    def space(self,value=0.,contract=True):
        m=nav.DepthFreeSpace();K=np.array([[100.,0,159.5],[0,100.,119.5],[0,0,1.]])
        T=np.eye(4);T[:3,:3]=np.array([[0,0,1],[-1,0,0],[0,-1,0.]])
        T[:3,3]=[-.5,0.,.8]
        m.observe(0,np.full((240,320),value,np.float32),K,T,0.,1,4.,4. if contract else 0.)
        return m

    def check(self,terrain=None,space=None,now=.1):
        return observed_edge_clearance(terrain or self.terrain(),space or self.space(),np.array([.3,0.]),np.array([1.,0.]),1.4,now)

    def test_measured_step_borders_and_full_column_required(self):
        self.assertTrue(self.check()['pass'])
        self.assertTrue(self.check(self.terrain(jump=.15))['pass'])
        for value in [float('nan'),.8,.4]:self.assertFalse(self.check(space=self.space(value))['pass'])
        self.assertFalse(self.check(space=self.space(contract=False))['pass'])
        self.assertFalse(self.check(now=.6)['pass'])

    def test_large_hole_large_step_flat_missing_patch_and_unseen_soles_rejected(self):
        for terrain in [self.terrain(missing=.4),self.terrain(jump=-.3),self.terrain(jump=0.),self.terrain(width=.02)]:
            self.assertFalse(self.check(terrain)['pass'])
        self.assertFalse(observed_edge_clearance(self.terrain(),None,np.array([.3,0.]),np.array([1.,0.]),1.4,.1)['pass'])


if __name__=='__main__':unittest.main()
