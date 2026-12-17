import tempfile
import unittest
import numpy as np
import mujoco as mj
from pathlib import Path
from scripts.run_original_case_visual import make_world
from visual_runtime.original_case_controller import OriginalCaseVisionController


class OriginalCaseCameraTests(unittest.TestCase):
    def test_high_resolution_terrain_is_explicit_with_matching_optical_calibration(self):
        with tempfile.TemporaryDirectory() as directory:
            _,model,_,cameras,_=make_world(Path(directory),702,True,True)
            self.assertEqual((cameras[0]['height'],cameras[0]['width']),(240,320))
            camera=cameras[1];self.assertEqual((camera['height'],camera['width']),(480,640))
            cid=model.camera(camera['name']).id
            self.assertAlmostEqual(camera['K'][1,1],240/np.tan(np.radians(model.cam_fovy[cid])/2),places=6)
            self.assertEqual(camera['K'][0,2],319.5);self.assertEqual(camera['K'][1,2],239.5)

    def test_actual_source_camera_extrinsics_match_encoder_based_camera_frames(self):
        with tempfile.TemporaryDirectory() as directory:
            original,model,data,cameras,_=make_world(Path(directory),702)
            mj.mj_forward(model,data)
            joints=model.actuator_trnid[:,0];qi=model.jnt_qposadr[joints];vi=model.jnt_dofadr[joints]
            names=[model.joint(int(j)).name for j in joints]
            controller=OriginalCaseVisionController(names,np.max(abs(model.actuator_ctrlrange),axis=1),.005,original)
            controller.update({'timestamp':0.,'joint_pos':data.qpos[qi].copy(),'joint_vel':data.qvel[vi].copy(),
                'imu_acc':np.array([0.,0.,9.81]),'imu_gyro':np.zeros(3),
                'foot_contact':np.ones(2,np.int32),'foot_load':np.ones(2)*175.})
            root=model.body('pelvis').id;R=data.xmat[root].reshape(3,3);p=data.xpos[root]
            for camera in cameras:
                cid=model.camera(camera['name']).id
                actual=np.eye(4);actual[:3,:3]=R.T@data.cam_xmat[cid].reshape(3,3)@np.diag([1.,-1.,-1.])
                actual[:3,3]=R.T@(data.cam_xpos[cid]-p)
                _,estimated,_=controller.camera_transform(camera['body'],np.array(camera['offset']),camera['pitch'])
                np.testing.assert_allclose(estimated,actual,atol=1e-6)
                self.assertAlmostEqual(camera['K'][1,1],camera['height']/2/np.tan(np.radians(model.cam_fovy[cid])/2),places=6)
                self.assertAlmostEqual(camera['K'][0,2],(camera['width']-1)/2)
                self.assertAlmostEqual(camera['K'][1,2],(camera['height']-1)/2)
