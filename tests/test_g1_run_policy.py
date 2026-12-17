"""Independent original G1_run runner is the oracle, including zero padding."""
from pathlib import Path
import importlib.util
import sys
import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from visual_runtime.g1_run_policy import G1RunReference
from visual_runtime.project_paths import action_root

ROOT=Path(__file__).resolve().parents[1]
SOURCE=action_root()/'G1_run'


class G1RunTests(unittest.TestCase):
    def test_40_frames_match_original_runner_history_inference_and_named_pd(self):
        self.compare_original(SOURCE,None,'g1_amp.yaml','g1_run.onnx')

    def test_turning_walk_matches_its_original_runner(self):
        self.compare_original(action_root()/'G1_Turning',ROOT/'configs/g1_turning_walk_source.json','g1_walk_amp.yaml','g1_walk.onnx')

    def compare_original(self,source,manifest,config_name,model_name):
        old=sys.dont_write_bytecode;sys.dont_write_bytecode=True
        previous_module=sys.modules.pop('sim2sim_walk',None)
        try:
            path=source/'scripts/g1_onnx_play.py'
            spec=importlib.util.spec_from_file_location('g1_run_oracle',path)
            original=importlib.util.module_from_spec(spec);sys.modules[spec.name]=original;spec.loader.exec_module(original)
            args=original.parse_args(['--deploy-dir',str(source/'deploy/g1_deploy'),'--config',config_name,'--model',model_name])
            module,c,_=original.build_controller(args,source/'deploy/g1_deploy')
            self.assertEqual(Path(module.__file__).resolve(),source/'deploy/g1_deploy/g1_python/sim2sim_walk.py')
        finally:
            sys.dont_write_bytecode=old
            sys.modules.pop('sim2sim_walk',None)
            if previous_module is not None:sys.modules['sim2sim_walk']=previous_module
        names=list(reversed(c.config.joint_names_mujoco))
        e=G1RunReference(names,manifest)
        to_source=np.array([c.config.joint_names_mujoco.index(n) for n in names])
        nominal=c.default_qpos_mj.copy()
        for k in range(40):
            t=k*.02
            q=nominal+.03*np.sin(np.arange(29)*.31+t*2)
            dq=.06*np.cos(np.arange(29)*.31+t*2)
            gyro=np.array([.03,-.02,.01])*np.cos(t)
            rotation=Rotation.from_euler('xyz',[.02*np.sin(t),.03*np.cos(t),.05*t])
            quat=rotation.as_quat();c.data.qpos[3:7]=quat[[3,0,1,2]]
            c.data.qpos[c.joint_qpos_addrs]=q;c.data.qvel[c.joint_qvel_addrs]=dq;c.data.qvel[3:6]=gyro
            command=np.array([min(1.2,t*2),.01*np.sin(t),.02*np.sin(t)],np.float32)
            obs=original.policy_observation(module,c,command)
            action=c.ort_session.run(c.ort_output_names,{c.ort_input_names[0]:obs})[0].flatten().astype(np.float32)
            c.last_action=action.copy()
            expected=(action*c.config.action_scale+c.config.default_joint_pos)[c.config.isaac_to_mujoco_map]
            result=e.sample(t,q[to_source],dq[to_source],rotation.as_matrix(),gyro,command)
            np.testing.assert_allclose(result.observation,obs[0],atol=2e-7,rtol=2e-7)
            np.testing.assert_allclose(result.position,expected[to_source],atol=2e-6,rtol=2e-6)
            np.testing.assert_array_equal(result.kp,c.kp[to_source]);np.testing.assert_array_equal(result.kd,c.kd[to_source])
            if k==0:
                # Oldest three frames in the gyro group really are zero.
                np.testing.assert_array_equal(result.observation[:9],np.zeros(9))
            prior=e.action.copy()
            self.assertIs(e.sample(t+.005,q[to_source],dq[to_source],rotation.as_matrix(),gyro,command),result)
            np.testing.assert_array_equal(e.action,prior)
        for forbidden in ['model','data','estimator','gate','robot','simulator']:
            self.assertFalse(hasattr(e,forbidden))
        # Also compare the bridge's first two PD ticks with the original
        # controller, so same-tick use of a new action cannot slip through.
        from visual_runtime.g1_run_controller import G1RunController
        caps=np.array([e.manifest['effort_limits_by_name'][n] for n in names])
        bridge=G1RunController(names,caps,.005,1.2)
        bridge.reference=G1RunReference(bridge.model.names,manifest)
        bridge.joint_target=bridge.reference.nominal_position_model.copy()
        bridge.walk_enabled=True;bridge.clear_corridor=lambda state,now:True
        packet={'timestamp':0.,'joint_pos':nominal[to_source].copy(),'joint_vel':np.zeros(29),
            'imu_acc':np.array([0.,0.,9.81]),'imu_gyro':np.zeros(3),
            'foot_contact':np.ones(2,bool),'foot_load':np.array([100.,100.])}
        first,_=bridge.update(packet)
        c.data.qpos[c.joint_qpos_addrs]=nominal;c.data.qvel[:]=0.;c.data.qpos[3:7]=[1.,0.,0.,0.]
        c.pd_controller(nominal,np.zeros(29))
        np.testing.assert_allclose(first,c.data.ctrl[c.actuator_ids][to_source],atol=1e-10)
        c.obs_history.clear()
        for _ in range(4):c.obs_history.append(np.zeros(96,np.float32))
        c.last_action=np.zeros(29,np.float32)
        obs=original.policy_observation(module,c,np.array([.04,0.,0.],np.float32))
        action=c.ort_session.run(c.ort_output_names,{c.ort_input_names[0]:obs})[0].flatten().astype(np.float32)
        target=(action*c.config.action_scale+c.config.default_joint_pos)[c.config.isaac_to_mujoco_map]
        c.pd_controller(target,np.zeros(29))
        packet['timestamp']=.005;second,_=bridge.update(packet)
        np.testing.assert_allclose(second,np.clip(c.data.ctrl[c.actuator_ids][to_source],-caps,caps),atol=2e-5,rtol=2e-6)


if __name__=='__main__':unittest.main()
