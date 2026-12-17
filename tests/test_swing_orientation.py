"""Shared own-CAD flight references, no force/contact inference or actuation."""
import json,unittest
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from scipy.spatial.transform import Rotation
import visual_control as n
from visual_runtime.swing_orientation import SwingOrientationReference
from test_control import MODEL


class SwingOrientationTests(unittest.TestCase):
    def test_reachable_flight_is_rate_limited_and_returns_to_planned_landing(self):
        d=json.loads((Path(__file__).parent/'fixtures/lift_encoder_pose_v84.json').read_text())
        m=n.RigidModel(str(MODEL));zero=np.zeros(3)
        m.update(np.array(d['position']),np.array(d['quaternion_wxyz']),zero,zero,np.array(d['joint_position']),np.zeros(29));state=m.state()
        reference=SimpleNamespace(phase='LIFT',swing_side=1,swing_peak=np.array(d['target']),feet=state.feet.copy())
        rotations=[state.foot_rotation[0].copy(),np.array(d['planned_rotation'])]
        helper=SwingOrientationReference(.005,.04,.25);previous=state.foot_rotation[1];trace=[]
        for k in range(120):
            out=helper.update(m,state,reference,rotations,k*.005,trace)
            self.assertLessEqual(Rotation.from_matrix(previous.T@out[1]).magnitude(),1.2*.005+1e-12)
            np.testing.assert_array_equal(out[0],rotations[0]);previous=out[1]
        self.assertTrue(trace[0]['reachable_attitude']);self.assertGreater(trace[0]['minimum_joint_margin_rad'],.04)
        self.assertGreaterEqual(trace[0]['candidate_knee_angle_rad'],trace[0]['minimum_knee_angle_rad'])
        witness=m.foot_ik(1,reference.swing_peak,out[1]);self.assertTrue(witness.valid);self.assertGreater(witness.minimum_margin,.04)
        reference.phase='LAND'
        for k in range(120,240):out=helper.update(m,state,reference,rotations,k*.005)
        np.testing.assert_allclose(out[1],rotations[1],atol=1e-12)
        reference.phase='READY'
        self.assertIs(helper.update(m,state,reference,rotations,1.2),rotations);self.assertIsNone(helper.orientation)

    def test_cached_orientation_follows_only_gravity_preserving_odom_rotation(self):
        helper=SwingOrientationReference(.005,.04);helper.orientation=np.eye(3);helper.target=Rotation.from_euler('y',.2).as_matrix()
        old=helper.target.copy();R=Rotation.from_euler('z',.3).as_matrix();helper.shift_odom(R)
        np.testing.assert_allclose(helper.orientation,R);np.testing.assert_allclose(helper.target,R@old)
        with self.assertRaises(ValueError):helper.shift_odom(Rotation.from_euler('x',.1).as_matrix())


if __name__=='__main__':unittest.main()
