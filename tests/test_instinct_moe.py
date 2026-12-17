"""Export parity oracle is the frozen original Torch/CUDA runtime, not this code."""
import hashlib
import json
from pathlib import Path
import unittest
import numpy as np
from visual_runtime.instinct_moe import OfficialMoeNetwork,OfficialMoePolicy


class OfficialMoeTests(unittest.TestCase):
    def test_all_40_original_runtime_frames_match_and_inputs_are_unchanged(self):
        path=Path(__file__).parent/'data/instinct_moe_policy_parity_v1.npz'
        meta=json.loads(path.with_suffix('.json').read_text())
        self.assertEqual(hashlib.sha256(path.read_bytes()).hexdigest(),meta['sha256'])
        network=OfficialMoeNetwork()
        with np.load(path,allow_pickle=False) as original:
            self.assertEqual(len(original['observations']),40)
            for observations,actions in zip(original['observations'],original['raw_actions']):
                before=observations.tobytes()
                np.testing.assert_allclose(network.infer(observations),actions,atol=3e-5,rtol=1e-5)
                self.assertEqual(observations.tobytes(),before)
        for forbidden in ['model','data','robot','scene','estimator','gate']:
            self.assertFalse(hasattr(network,forbidden))
        with self.assertRaises(ValueError):network.infer(np.zeros((1,896),np.float32))
        with self.assertRaises(ValueError):network.infer(np.full((1,5376),np.nan,np.float32))

    def test_camera_preprocessing_matches_original_torch_functions(self):
        path=Path(__file__).parent/'data/instinct_moe_depth_preprocessing_v1.npz'
        meta=json.loads(path.with_suffix('.json').read_text())
        self.assertEqual(hashlib.sha256(path.read_bytes()).hexdigest(),meta['sha256'])
        network=OfficialMoeNetwork();policy=OfficialMoePolicy(network.config['joint_names'],corruption=False)
        with np.load(path,allow_pickle=False) as fixture:
            for i,(raw,expected) in enumerate(zip(fixture['raw_depth'],fixture['original_processed'])):
                policy.consume_depth(raw,i*.02,i+1)
                np.testing.assert_allclose(policy.depth.array()[-1],expected,atol=3e-7,rtol=3e-7)

    def test_named_sensor_history_assembly_matches_40_original_runtime_frames(self):
        # Replay the original noisy measurements, without drawing new noise.
        # Camera preprocessing has its separate original-Torch oracle above.
        # Here the actual last processed image tests depth HISTORY independently.
        network=OfficialMoeNetwork()
        names=network.config['joint_names'][::-1]
        policy=OfficialMoePolicy(names,corruption=False)
        with np.load(Path(__file__).parent/'data/instinct_moe_policy_parity_v1.npz',allow_pickle=False) as original:
            for i,(observations,actions) in enumerate(zip(original['observations'],original['raw_actions'])):
                expected=observations[0]
                gyro=expected[:24].reshape(8,3)[-1]/np.float32(.25)
                gravity=expected[24:48].reshape(8,3)[-1]
                command=expected[48:72].reshape(8,3)[-1]
                q_actor=expected[72:304].reshape(8,29)[-1]+policy.nominal
                dq_actor=expected[304:536].reshape(8,29)[-1]/np.float32(.05)
                q=(q_actor*policy.signs)[policy.from_actor]
                dq=(dq_actor*policy.signs)[policy.from_actor]
                policy.depth.append(expected[768:].reshape(8,18,32)[-1])
                policy.last_depth_time=i*.02;policy.depth_sequence=i+1
                target,row=policy.infer(i*.02,q,dq,gyro,gravity,command)
                np.testing.assert_allclose(row['actor_input'],expected,atol=4e-6,rtol=2e-6)
                np.testing.assert_allclose(row['raw_action'],actions[0],atol=3e-5,rtol=1e-5)
                original_target=((policy.nominal+policy.scale*actions[0])*policy.signs)[policy.from_actor]
                np.testing.assert_allclose(target,original_target,atol=3e-5,rtol=1e-5)

    def test_all_three_waist_signs_match_independent_native_owned_robot_fk(self):
        import visual_control as native
        from visual_runtime.controller import MODEL
        path=Path(__file__).parent/'data/instinct_moe_physical_fk_v1.json';fixture=json.loads(path.read_text())
        model=native.RigidModel(str(MODEL));policy=OfficialMoePolicy(model.names,corruption=False)
        waist=[policy.names.index(n) for n in ['waist_pitch_joint','waist_roll_joint','waist_yaw_joint']]
        np.testing.assert_array_equal(policy.signs[waist],[-1.,-1.,-1.])
        order=[fixture['names'].index(n) for n in model.names]
        for frame in fixture['records']:
            q=np.array(frame['physical_joint_position'])[order]
            model.update(np.zeros(3),np.array([1.,0,0,0]),np.zeros(3),np.zeros(3),q,np.zeros(29))
            torso=model.body_id('torso_link');R=model.rotation(torso);p=model.body_position(torso)
            for name,expected in frame['bodies'].items():
                body=model.body_id(name)
                np.testing.assert_allclose(R.T@model.rotation(body),expected['rotation'],atol=2e-7,rtol=2e-7)
                self.assertLess(np.linalg.norm(R.T@(model.body_position(body)-p)-expected['position']),.002)


if __name__=='__main__':unittest.main()
