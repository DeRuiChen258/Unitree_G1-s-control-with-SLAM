import unittest
import numpy as np
import visual_navigation as nav
from visual_runtime.capture_reference import CaptureStepReference
import test_terrain_reference as terrain_tests
from test_navigation import plane


class CaptureReferenceTests(unittest.TestCase):
    def test_unknown_support_never_creates_a_future_capture_patch(self):
        m,q=terrain_tests.TerrainReferenceTests().scene();s=m.state();p=CaptureStepReference(.005)
        unknown=nav.NavigationMap(-2,-2,.04,150,100)
        result,info=p.update(q,m,s,np.array([0,1]),np.array([0,s.mass*9.81]),unknown,0.,True)
        self.assertTrue(any(x['kind']=='UNKNOWN_CAPTURE_PATCH' for x in info))
        np.testing.assert_allclose(result,q,atol=1e-12)

    def test_stance_anchor_and_observed_swing_leave_live_model_unchanged(self):
        m,q=terrain_tests.TerrainReferenceTests().scene();s=m.state();p=CaptureStepReference(.005)
        terrain=nav.NavigationMap(-2,-2,.04,150,100);terrain.update(plane(z=float(s.feet[:,2].min())),0.)
        original=m.joint_positions().copy();v=np.array([.3,0.,0.])
        m.update(m.body_position(m.body_id('pelvis')),np.array([1.,0,0,0]),v,np.zeros(3),q,np.zeros(29));s=m.state()
        result,info=p.update(q,m,s,np.array([0,1]),np.array([0,s.mass*9.81]),terrain,0.,True)
        self.assertTrue(any(x['kind']=='MEASURED_SUPPORT' and not x['applied_joint_residual'] for x in info))
        swing=next(x for x in info if x['kind']=='OBSERVED_CAPTURE_SWING')
        self.assertGreater(swing['requested_foot_position'][0],s.feet[0,0])
        self.assertTrue(np.all(abs(result-q)<=6*.005+1e-12));np.testing.assert_array_equal(m.joint_positions(),original)
        prior=p.anchors[1].copy();p.shift_odom(np.eye(3),np.array([.1,-.2,.01]))
        np.testing.assert_allclose(p.anchors[1],prior+[.1,-.2,.01])
        for i in range(100):result,info=p.update(q,m,s,np.ones(2,np.int32),np.ones(2)*160.,terrain,.005*(i+1),False)
        np.testing.assert_array_equal(result,q);self.assertEqual(info,[])


if __name__=='__main__':unittest.main()
