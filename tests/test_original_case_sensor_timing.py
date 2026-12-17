import tempfile
import unittest
from pathlib import Path

import mujoco as mj
import numpy as np

from scripts.run_original_case_visual import make_world,refresh_sample_state
from visual_runtime.wbc_source_reference import source_posture


class OriginalCaseSensorTimingTests(unittest.TestCase):
    def test_dynamic_sample_refresh_aligns_gyro_and_camera_without_changing_integration_state(self):
        with tempfile.TemporaryDirectory() as directory:
            _,model,data,cameras,_=make_world(Path(directory),702,True)
            joints=model.actuator_trnid[:,0];qi=model.jnt_qposadr[joints]
            data.qpos[qi]=source_posture([model.joint(int(j)).name for j in joints])
            data.qpos[2]=.77;mj.mj_forward(model,data)
            signature=mj.mjtState.mjSTATE_INTEGRATION
            stale=[]
            for step in range(12):
                data.ctrl[:]=8*np.sin(np.arange(model.nu)+.3*step)
                mj.mj_step(model,data)
                stale.append(float(np.max(abs(data.sensor('imu_gyro').data-data.qvel[3:6]))))
                before=np.empty(mj.mj_stateSize(model,signature));mj.mj_getState(model,data,before,signature)
                refresh_sample_state(model,data)
                after=np.empty_like(before);mj.mj_getState(model,data,after,signature)
                # Includes time, all physical state, warmstart, controls, applied
                # forces and integration-related user data, not only qpos/qvel.
                np.testing.assert_array_equal(after,before)
                self.assertAlmostEqual(data.time,(step+1)*model.opt.timestep)
                np.testing.assert_allclose(data.sensor('imu_gyro').data,data.qvel[3:6],atol=1e-11)
                reference=mj.MjData(model);mj.mj_setState(model,reference,before,signature);mj.mj_forward(model,reference)
                np.testing.assert_allclose(data.sensordata,reference.sensordata,atol=1e-11)
                for camera in cameras:
                    cid=model.camera(camera['name']).id
                    np.testing.assert_allclose(data.cam_xpos[cid],reference.cam_xpos[cid],atol=1e-12)
                    np.testing.assert_allclose(data.cam_xmat[cid],reference.cam_xmat[cid],atol=1e-12)
                self.assertEqual(data.ncon,reference.ncon)
                np.testing.assert_allclose(data.efc_force,reference.efc_force,atol=1e-10)
            self.assertGreater(max(stale),.01,'Fixture must expose actual stale sensors after integration')
