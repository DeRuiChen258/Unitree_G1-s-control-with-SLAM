"""Initial camera coordinates must equal the first real proprioceptive tick."""
import unittest
import numpy as np
import visual_control as native
from visual_runtime.camera_initialization import initial_camera_geometry
from visual_runtime.original_case_controller import OriginalCaseVisionController
from visual_runtime.wbc_source_reference import ROOT,source_posture


class InitialCameraTests(unittest.TestCase):
    def test_prior_matches_first_encoder_gauge_without_consuming_control_tick(self):
        from visual_runtime.project_paths import original_robot_model
        source=original_robot_model().resolve()
        model=native.RigidModel(str(source));q=source_posture(model.names)
        c=OriginalCaseVisionController(model.names,np.max(abs(model.motor_limits()),axis=1),.005,source)
        cameras=[{'body':'torso_link','offset':[.12,0.,.3],'pitch':p} for p in [.35,1.0]]
        before=c.estimator.state().position.copy();base,views,boxes=initial_camera_geometry(c.model,q,np.zeros(29),cameras)
        self.assertFalse(c.initialized);self.assertEqual(c.last_observation_timestamp,-1.)
        np.testing.assert_array_equal(c.estimator.state().position,before)
        c.update({'timestamp':0.,'joint_pos':q,'joint_vel':np.zeros(29),'imu_acc':np.array([0.,0.,9.81]),
            'imu_gyro':np.zeros(3),'foot_contact':np.ones(2,np.int32),'foot_load':np.ones(2)*175.})
        for camera,expected in zip(cameras,views):
            actual_base,_,actual=c.camera_transform(camera['body'],np.array(camera['offset']),camera['pitch'])
            np.testing.assert_allclose(actual_base,base,atol=1e-12)
            np.testing.assert_allclose(actual,expected,atol=1e-12)
        np.testing.assert_allclose(c.model.self_geometry_boxes(),boxes,atol=1e-12)
        self.assertEqual(c.command_count,1)


if __name__=='__main__':unittest.main()
