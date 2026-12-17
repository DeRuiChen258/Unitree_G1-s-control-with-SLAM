import unittest
import numpy as np
from visual_runtime.observation_pose import ObservationPose,missing_support_requires_observation,observation_pitch_offset


class ObservationPoseTests(unittest.TestCase):

    def test_each_scan_records_its_exact_target_without_resetting_attempt_group(self):
        pose=ObservationPose();origin=np.array([0.,0.])
        pose.update(0.,True,True,True,True,origin)
        pose.update(2.4,False,True,True,True,origin)
        target=np.array([.1,0.]);pose.update(3.5,True,True,True,True,target)
        self.assertEqual(pose.attempts,2)
        np.testing.assert_array_equal(pose.region,origin)
        np.testing.assert_array_equal(pose.scan_region,target)
        target[0]=9.
        pose.update(3.6,True,True,True,True,np.array([.15,0.]))
        np.testing.assert_array_equal(pose.scan_region,[.1,0.])

    def test_gaze_distinguishes_missing_ground_from_upper_body_space(self):
        self.assertEqual(observation_pitch_offset({'reason':'unknown_or_rough_support','valid':False},.6),.25)
        self.assertEqual(observation_pitch_offset({'observed_edge_check':{'reason':'body_column_unobserved','blocked_lower':[1.,0.,1.1]}},.6),-.35)
        self.assertEqual(observation_pitch_offset({'observed_edge_check':{'reason':'body_column_unobserved','blocked_lower':[1.,0.,.1]}},.6),.25)

    def test_downward_scan_is_bounded_and_target_cannot_jump_during_motion(self):
        p=ObservationPose();p.set_target(.25);p.update(0.,True,True,True,True,np.zeros(2))
        self.assertEqual(p.state,'LOOK_DOWN');prior=p.pitch
        for i in range(1,482):
            p.update(i*.005,True,True,True,True,np.zeros(2))
            self.assertLessEqual(abs(p.pitch-prior),.005+1e-10);self.assertGreaterEqual(p.pitch,0.);self.assertLessEqual(p.pitch,.25);prior=p.pitch
            if p.active:
                with self.assertRaises(RuntimeError):p.set_target(-.35)
        self.assertTrue(p.completed_successfully);self.assertEqual(p.pitch,0.)
        for bad in [.401,float('nan')]:
            with self.assertRaises(ValueError):p.set_target(bad)

    def test_missing_support_triggers_scan_but_known_rough_obstacle_does_not(self):
        self.assertTrue(missing_support_requires_observation({'reason':'unknown_or_rough_support','valid':False}))
        self.assertFalse(missing_support_requires_observation({'reason':'unknown_or_rough_support','valid':True,'roughness':.4}))
        self.assertTrue(missing_support_requires_observation({'reason':'unknown_or_obstructed_full_body_terrain','valid':True,'age_s':.6}))
        self.assertFalse(missing_support_requires_observation({'reason':'support_step_outside_envelope','valid':True}))

    def test_stationary_eligible_only_continuous_bounded_pose(self):
        p=ObservationPose();region=np.array([1.,0.])
        p.update(0.,True,False,True,True,region);self.assertFalse(p.active)
        p.update(.01,True,True,True,True,region);self.assertTrue(p.active)
        prior=p.pitch
        for i in range(1,482):
            pitch=p.update(.01+i*.005,True,True,True,True,region)
            self.assertLessEqual(abs(pitch-prior),.005*1.+1e-10);self.assertGreaterEqual(pitch,-.35);self.assertLessEqual(pitch,0.);prior=pitch
        self.assertFalse(p.active);self.assertAlmostEqual(p.pitch,0.)
        self.assertTrue(p.completed_successfully)

    def test_tracking_loss_returns_without_reference_jump(self):
        p=ObservationPose();r=np.zeros(2);p.update(0.,True,True,True,True,r)
        p.update(.6,True,True,True,True,r);pitch=p.pitch
        p.update(.61,True,True,False,True,r);self.assertAlmostEqual(p.pitch,pitch)
        self.assertEqual(p.state,'RETURN_NEUTRAL')
        p.update(1.5,True,True,False,True,r);self.assertFalse(p.active);self.assertEqual(p.pitch,0.)
        self.assertFalse(p.completed_successfully)
        with self.assertRaises(ValueError):p.update(1.4,True,True,True,True,r)

    def test_attempts_bounded_per_observed_region(self):
        p=ObservationPose();r=np.zeros(2)
        for start in [0.,4.]:
            p.update(start,True,True,True,True,r);self.assertTrue(p.active)
            p.update(start+2.5,True,True,True,True,r);self.assertFalse(p.active)
        p.update(8.,True,True,True,True,r);self.assertFalse(p.active)
        p.update(8.1,True,True,True,True,np.array([.3,0.]));self.assertTrue(p.active)


if __name__=='__main__':unittest.main()
