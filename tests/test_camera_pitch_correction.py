"""Injected calibration errors on analytic depth; no simulator-state inputs."""
import unittest
import numpy as np
from scipy.spatial.transform import Rotation
import visual_navigation as nav
from visual_runtime.terrain_geometry import correct_stair_camera,extract_depth_edges
from test_pixel_terrain_edges import ray_planes


class CameraPitchCorrectionTests(unittest.TestCase):
    def test_recovers_signed_pitch_error_without_moving_origin_or_control_frame(self):
        for yaw,translation in [(0.,None),(.43,[2.,-1.,.22])]:
            p,w,h,T,frame,origin=ray_planes(yaw,translation)
            for bias in [-.06,-.025,.03,.065]:
                axis=T[:3,0];axis[2]=0.;axis/=np.linalg.norm(axis)
                error=Rotation.from_rotvec(axis*bias).as_matrix()
                perturbed=np.ascontiguousarray((p-T[:3,3])@error.T+T[:3,3],np.float32)
                camera=T.copy();camera[:3,:3]=error@T[:3,:3]
                corrected,calibrated,record=correct_stair_camera(perturbed,w,h,camera,1.,1)
                self.assertTrue(record['applied'])
                self.assertAlmostEqual(record['pitch_correction_rad'],-bias,delta=2e-5)
                np.testing.assert_allclose(corrected,p,atol=5e-6)
                np.testing.assert_array_equal(calibrated[:3,3],T[:3,3])
                np.testing.assert_allclose(calibrated[:3,:3],T[:3,:3],atol=2e-5)
                self.assertFalse(record['control_pose_changed']);self.assertFalse(record['camera_origin_changed'])
                edge=min(extract_depth_edges(corrected,w,h,calibrated,1.,1),
                    key=lambda e:abs(e.endpoint_a_m[2]-origin[2]-.3))
                local=(np.asarray(edge.endpoint_a_m)-origin)@frame
                self.assertAlmostEqual(local[0],1.04,delta=.005)

    def test_insufficient_planes_and_large_residual_remain_uncorrected(self):
        p,w,h,T,_,_=ray_planes()
        empty=np.full_like(p,np.nan)
        result=nav.correct_stair_pitch(empty,w,h,T)
        self.assertFalse(result.valid);self.assertEqual(result.support_pixels,0)
        axis=T[:3,0];error=Rotation.from_rotvec(axis*.11).as_matrix()
        perturbed=np.ascontiguousarray((p-T[:3,3])@error.T+T[:3,3],np.float32)
        result=nav.correct_stair_pitch(perturbed,w,h,T)
        self.assertFalse(result.valid)
        np.testing.assert_array_equal(result.points,perturbed)
        bad=T.copy();bad[0,0]=9.
        with self.assertRaises(ValueError):nav.correct_stair_pitch(p,w,h,bad)


if __name__=='__main__':unittest.main()
