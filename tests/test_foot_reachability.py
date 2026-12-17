"""Owned CAD nonlinear leg reachability; not physical mission acceptance."""
from pathlib import Path
import json,unittest
import numpy as np
from scipy.spatial.transform import Rotation
import visual_control as n
from test_control import MODEL

class FootReachabilityTests(unittest.TestCase):
    def test_bent_knee_solution_recovers_reachable_encoder_failure_pose(self):
        d=json.loads((Path(__file__).parent/'fixtures/lift_encoder_pose_v84.json').read_text())
        m=n.RigidModel(str(MODEL));zero=np.zeros(3);q=np.array(d['joint_position'])
        m.update(np.array(d['position']),np.array(d['quaternion_wxyz']),zero,zero,q,np.zeros(29));before=m.state()
        target=np.array(d['target']);orientation=np.array(d['planned_rotation'])@Rotation.from_euler('y',.2).as_matrix()
        out=m.foot_ik(1,target,orientation)
        self.assertTrue(out.valid,(out.position_error,out.rotation_error,out.minimum_margin))
        self.assertGreater(out.minimum_margin,.04)
        np.testing.assert_array_equal(m.joint_positions(),q);np.testing.assert_array_equal(m.state().feet,before.feet)
        witness=n.RigidModel(str(MODEL));witness.update(np.array(d['position']),np.array(d['quaternion_wxyz']),zero,zero,out.joints,np.zeros(29))
        np.testing.assert_allclose(witness.state().feet[1],target,atol=.004)
        self.assertLess(Rotation.from_matrix(orientation@witness.state().foot_rotation[1].T).magnitude(),.035)

    def test_failed_ik_keeps_best_pose_instead_of_diverging(self):
        d=json.loads((Path(__file__).parent/'fixtures/lift_encoder_pose_v84.json').read_text())
        m=n.RigidModel(str(MODEL));zero=np.zeros(3)
        m.update(np.array(d['position']),np.array(d['quaternion_wxyz']),zero,zero,np.array(d['joint_position']),np.zeros(29));s=m.state()
        target=np.array(d['target']);orientation=np.array(d['planned_rotation'])
        initial=np.linalg.norm(s.feet[1]-target)**2+.04*Rotation.from_matrix(orientation@s.foot_rotation[1].T).magnitude()**2
        out=m.foot_ik(1,target,orientation)
        self.assertLessEqual(out.position_error**2+.04*out.rotation_error**2,initial+1e-10)

if __name__=='__main__':unittest.main()
