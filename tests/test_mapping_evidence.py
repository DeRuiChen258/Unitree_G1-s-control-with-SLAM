import sys
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from evaluate_mapping import base_metrics, loss_events, rigid_residual, optimized_export, read_trajectory
from evaluation.camera_fault import ColorInterruption


class MappingEvidenceTests(unittest.TestCase):
    def test_rigid_alignment_never_fits_scale_or_mirrors(self):
        x = np.array([[0.,0,0],[1,0,0],[0,2,0],[0,0,3]])
        y = Rotation.from_euler('z', .3).apply(x) + [2.,3.,4.]
        np.testing.assert_allclose(rigid_residual(x,y),0.,atol=1e-10)
        self.assertGreater(np.max(rigid_residual(x,2*y)), .1)
        self.assertGreater(np.max(rigid_residual(x,-y)), .1)
        self.assertIsNone(rigid_residual(x[:2], y[:2]))

    def test_invalid_measurements_never_become_ground_truth_pairs(self):
        trace, truth = [], {}
        for i in range(4):
            pose = np.eye(4)
            pose[0,3] = 10 if i==2 else i
            trace.append(dict(timestamp=i, valid=i!=2, T_odom_base_vision=pose))
            if i:
                truth[1000000*i] = dict(base_position=[i+2,0,0],base_quaternion_xyzw=[0,0,0,1])
        metrics, _ = base_metrics(trace,truth,True)
        self.assertEqual(metrics['translation_m']['count'],2)
        self.assertEqual(metrics['translation_m']['rmse'],0)
        self.assertEqual(loss_events(trace)[0]['next_valid_s'],3)
        self.assertIsNone(loss_events(trace[:-1])[0]['next_valid_s'])

    def test_repeated_export_is_flagged_and_excluded_from_online(self):
        with TemporaryDirectory() as tmp:
            file = Path(tmp)/'trajectory.txt'
            file.write_text('1 0 0 0 0 0 0 1\n'*2)
            self.assertEqual(optimized_export(file,{})['rows_without_valid_online_pose'],2)
            self.assertEqual(optimized_export(file,{})['status'],'ANOMALY')
            with self.assertRaises(ValueError):
                read_trajectory(file)

    def test_fault_is_half_open_and_leaves_source_untouched(self):
        with TemporaryDirectory() as tmp:
            fault = ColorInterruption(Path(tmp),start_s=1.,duration_s=.5)
            rgb = np.ones((2,3,3),np.uint8)
            for i, t in enumerate([.99,1.,1.49,1.5]):
                packet = dict(timestamp=t,sequence=i+1,rgb=rgb)
                fault.apply(packet)
                self.assertEqual(set(packet),{'timestamp','sequence','rgb'})
                self.assertEqual(bool(packet['rgb'].any()), i in (0,3))
            self.assertTrue(rgb.all())
            self.assertEqual(len(fault.path.read_text().splitlines()),2)

