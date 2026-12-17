"""Compare the new adapter against actual upstream methods, not generated goldens."""
import ast
from pathlib import Path
import types
import unittest
import cv2
import numpy as np
from scipy.spatial.transform import Rotation
from visual_runtime.hiking_official import OfficialHikingPolicy, History, ROOT
from simulation.imu_attitude_adapter import ImuAttitudeAdapter


def upstream_method(relative, cls, method):
    path=ROOT/'.deps/instinct_onboard'/relative
    tree=ast.parse(path.read_text())
    node=next(n for c in tree.body if isinstance(c,ast.ClassDef) and c.name==cls
              for n in c.body if isinstance(n,ast.FunctionDef) and n.name==method)
    node.returns=None
    for arg in node.args.args:arg.annotation=None
    module=ast.Module(body=[node],type_ignores=[]);ast.fix_missing_locations(module)
    scope={'np':np};exec(compile(module,str(path),'exec'),scope)
    return scope[method]


class OfficialReleaseTests(unittest.TestCase):
    def test_actual_upstream_agent_step_matches_40_sensor_frames(self):
        import json
        cfg=json.loads((ROOT/'configs/hiking_official_release.json').read_text())
        # Deliberately use a different runtime order to verify named mapping/signs.
        names=list(reversed(cfg['sim_joint_names']))
        policy=OfficialHikingPolicy(names)
        step=upstream_method('instinct_onboard/agents/parkour_agent.py','ParkourAgent','step')
        get=upstream_method('instinct_onboard/agents/base.py','OnboardAgent','_get_single_obs_term')
        reference=types.SimpleNamespace(proprio_obs_names=cfg['proprio_terms'],depth_obs_names=['depth_image'],
            debug_depth_publisher=None,debug_pointcloud_publisher=None,depth_height=18,depth_width=32,
            obs_funcs={},obs_clip={},obs_scales=cfg['proprio_scales'],
            obs_history_buffers={n:types.SimpleNamespace(append=None) for n in []},
            ort_sessions={'actor':policy.actor,'depth_encoder':policy.encoder},
            pack_policy_action_to_target_joint_state=lambda action:action.copy())
        # Execute the upstream buffer class itself; ROS-related imports are not executed.
        tree=ast.parse((ROOT/'.deps/instinct_onboard/instinct_onboard/utils.py').read_text())
        cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='CircularBuffer')
        scope={'np':np};exec(compile(ast.Module(body=[cls],type_ignores=[]),'upstream-buffer','exec'),scope)
        reference.obs_history_buffers={n:scope['CircularBuffer'](8) for n in cfg['proprio_terms']}
        reference._get_single_obs_term=types.MethodType(get,reference)
        import enum
        step.__globals__['AgentStatus']=enum.Enum('AgentStatus','Working')
        target=(np.array(cfg['nominal_sim'])*cfg['sim_to_physical_signs'])[::-1].astype(np.float32)
        depth_history=History(37)
        generator=np.random.default_rng(901)
        for i in range(40):
            timestamp=i*.02
            raw=generator.uniform(.21,3.3,(36,64)).astype(np.float32)
            policy.consume_depth(raw,timestamp,i)
            # Independent released simulation preprocessing reference.
            kernel=cv2.getGaussianKernel(3,1.)
            reference_depth=cv2.sepFilter2D(raw[18:,16:48],-1,kernel,kernel,borderType=cv2.BORDER_REFLECT_101)
            depth_history.append(np.clip(reference_depth,0,2.5)/2.5)
            q=target+generator.normal(0,.002,29).astype(np.float32);dq=generator.normal(0,.04,29).astype(np.float32)
            gyro=generator.normal(0,.02,3).astype(np.float32);gravity=np.array([0,0,-1.],np.float32)
            command=np.array([1.1,0,.02],np.float32)
            raw_terms={'base_ang_vel':gyro,'projected_gravity':gravity,'velocity_commands':command,
                'joint_pos':q[policy.to_actor]*policy.signs-policy.nominal,
                'joint_vel':dq[policy.to_actor]*policy.signs,
                'actions':(target[policy.to_actor]*policy.signs-policy.nominal)/policy.scale}
            reference.obs_funcs={name:(lambda n=name:raw_terms[n].copy()) for name in cfg['proprio_terms']}
            reference.obs_funcs['depth_image']=lambda:depth_history.array()[[-36,-31,-26,-21,-16,-11,-6,-1]]
            expected,_=step(reference)
            target,row=policy.infer(timestamp,q,dq,gyro,gravity,command,target)
            np.testing.assert_allclose(row['raw_action'],expected,atol=2e-6,rtol=1e-6)
            affine=((policy.nominal+policy.scale*expected)*policy.signs)[policy.from_actor]
            np.testing.assert_allclose(target,affine,atol=1e-6,rtol=1e-6)

    def test_history_span_and_missing_depth_fail_closed(self):
        p=OfficialHikingPolicy(list(reversed(__import__('json').loads((ROOT/'configs/hiking_official_release.json').read_text())['sim_joint_names'])))
        for i in range(40):p.consume_depth(np.full((36,64),.25+.025*i,np.float32),i*.02,i)
        values=p.depth.array()[p.cfg['depth_history_indices'],0,0]
        np.testing.assert_allclose(values,(.25+.025*np.array([4,9,14,19,24,29,34,39]))/2.5,atol=1e-6)
        with self.assertRaises(ValueError):p.consume_depth(np.full((36,64),np.nan,np.float32),.8,40)
        with self.assertRaises(ValueError):p.consume_depth(np.ones((36,64),np.float32),.78,39)

    def test_sensor_only_attitude_matches_known_gyro_rotation(self):
        imu=ImuAttitudeAdapter();omega=np.array([.2,-.1,.3]);g=None
        for i in range(401):g=imu.update(i*.0025,omega,np.array([0.,0.,9.81]))
        np.testing.assert_allclose(g,Rotation.from_rotvec(omega).inv().apply([0.,0.,-1.]),atol=1e-7)
        with self.assertRaises(ValueError):imu.update(1.,omega,[0.,0.,9.81])

    def test_original_urdf_keeps_its_own_joint_coordinate_axes(self):
        import json
        names=json.loads((ROOT/'configs/hiking_official_release.json').read_text())['sim_joint_names']
        physical=OfficialHikingPolicy(names)
        original=OfficialHikingPolicy(names,joint_convention='official_sim')
        np.testing.assert_array_equal(original.signs,np.ones(29))
        self.assertEqual(sum(physical.signs<0),3)
        with self.assertRaises(ValueError):OfficialHikingPolicy(names,joint_convention='unknown')


if __name__=='__main__':unittest.main()
