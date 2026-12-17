import hashlib
import json
from pathlib import Path
import unittest
import numpy as np
from visual_runtime.references import FastReferenceEngine,HikingReferenceEngine

DATA=Path(__file__).resolve().parent/'data'


class ReferenceEngineTests(unittest.TestCase):
    def test_original_onnx_references_match_frozen_legacy_observations_and_joint_abi(self):
        metadata=json.loads((DATA/'reference_parity_v1.json').read_text());path=DATA/'reference_parity_v1.npz'
        self.assertEqual(hashlib.sha256(path.read_bytes()).hexdigest(),metadata['fixture_sha256'])
        fast=FastReferenceEngine(metadata['model_joint_names']);hike=HikingReferenceEngine(metadata['model_joint_names'])
        with np.load(path,allow_pickle=False) as d:
            for k,now in enumerate(d['time']):
                raw=d['depth'][k].copy();before=raw.tobytes();hike.consume_depth(raw,float(now),k+1);self.assertEqual(raw.tobytes(),before)
                f=fast.sample(now,d['q'][k],d['dq'][k],d['base_rotation'][k],d['root_gyro'][k],d['fast_command'][k])
                h=hike.sample(now,d['q'][k],d['dq'][k],d['torso_rotation'][k],d['torso_gyro'][k],d['hike_command'][k])
                for label,frame in [('fast',f),('hike',h)]:
                    np.testing.assert_allclose(frame.observation,d[label+'_observation'][k],atol=1e-6,rtol=1e-6)
                    np.testing.assert_allclose(frame.position,d[label+'_position'][k],atol=1e-5,rtol=1e-6)
                    np.testing.assert_array_equal(frame.kp,d[label+'_kp'][k]);np.testing.assert_array_equal(frame.kd,d[label+'_kd'][k])
                    self.assertFalse(frame.position.flags.writeable)
        for engine in [fast,hike]:
            for forbidden in ['model','estimator','gate','simulator','robot']:
                self.assertFalse(hasattr(engine,forbidden))

    def test_reference_inputs_reject_truth_keys_and_nonfinite_state(self):
        metadata=json.loads((DATA/'reference_parity_v1.json').read_text());e=FastReferenceEngine(metadata['model_joint_names'])
        q=np.zeros(29);R=np.eye(3);z=np.zeros(3)
        with self.assertRaises(TypeError):e.sample(0.,q,q,R,z,z,ground_truth_position=z)
        with self.assertRaises(ValueError):e.sample(0.,np.full(29,np.nan),q,R,z,z)
        with self.assertRaises(ValueError):e.sample(0.,q,q,np.diag([1.,1.,-1.]),z,z)
        frame=e.sample(0.,q,q,R,z,z)
        self.assertIs(e.sample(.001,q,q,R,z,z),frame)
        with self.assertRaises(ValueError):e.sample(0.,q,q,R,z,z)


if __name__=='__main__':unittest.main()
