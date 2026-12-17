"""Numerical and ownership checks, not physical task acceptance."""
import unittest
from unittest import mock
import numpy as np
import visual_control as n
import visual_navigation as nav
from visual_runtime.references import ReferenceFrame
from visual_runtime.fusion import VisualActionFusion,blend_references
from test_navigation import plane


class FusionTests(unittest.TestCase):
    def test_visual_frontier_cannot_rotate_original_case_frame(self):
        from scipy.spatial.transform import Rotation
        from visual_runtime.terrain_task import TerrainTaskReference
        from visual_runtime.wbc_source_reference import source_posture
        model=n.RigidModel('assets/generated/g1_cad_dynamics.xml')
        c=VisualActionFusion(list(model.names),np.max(abs(model.motor_limits()),axis=1),.005,cautious_terrain=True)
        c.terrain_task=TerrainTaskReference(.005,True,list(model.names));q=source_posture(model.names);zero=np.zeros(29)
        packet={'timestamp':0.,'joint_pos':q,'joint_vel':zero,'imu_acc':np.array([0.,0.,9.81]),'imu_gyro':np.zeros(3),
            'foot_contact':np.ones(2,np.int32),'foot_load':np.array([160.,160.])}
        *_,state=c._observe(packet);c.selection=type('Selection',(),{'state':'HIKING'})();c.navigation_direction=np.array([1.,0.])
        c.terrain_task_reference(q,q,zero,state,np.ones(2,np.int32),np.ones(2)*160.,0.)
        accepted=c.terrain_task.gait.frame.copy()
        self.assertTrue(c.terrain_task.gait.begin_step(0,state.feet[0]+[.3,0,.15],accepted,0.,state))
        for time,frontier_heading in [(.005,-1.2),(.01,1.2)]:
            c.navigation_direction=np.array([np.cos(frontier_heading),np.sin(frontier_heading)])
            _,row=c.terrain_task_reference(q,q,zero,state,np.ones(2,np.int32),np.ones(2)*160.,time)
            self.assertEqual(row['wbc_status'],'Successful return')
            self.assertLess(row['floating_dynamics_residual'],1e-5)
            np.testing.assert_allclose(row['torso_rotation_reference'],accepted@Rotation.from_euler('y',.2).as_matrix(),atol=1e-12)

    def test_gain_blend_preserves_convex_pd_torque(self):
        rng=np.random.default_rng(53);q=rng.normal(size=29);dq=rng.normal(size=29)
        def frame():return ReferenceFrame(0.,'offline',rng.normal(size=29),rng.uniform(1,200,29),rng.uniform(.1,10,29),np.zeros(3),None,True)
        f,h=frame(),frame()
        for a in np.linspace(0.,1.,21):
            p,kp,kd=blend_references(f,h,a,q)
            np.testing.assert_allclose(kp*(p-q)-kd*dq,a*(f.kp*(f.position-q)-f.kd*dq)+(1-a)*(h.kp*(h.position-q)-h.kd*dq),atol=1e-12)
        for a,target in [(0,h),(1,f)]:np.testing.assert_allclose(blend_references(f,h,a,q)[0],target.position,atol=1e-15)
        with self.assertRaises(ValueError):blend_references(f,h,np.nan,q)

    def test_cautious_handoff_mpc_uses_the_executing_reference_velocity(self):
        model=n.RigidModel('assets/generated/g1_cad_dynamics.xml')
        c=VisualActionFusion(list(model.names),np.max(abs(model.motor_limits()),axis=1),.005,cautious_terrain=True)
        q=c.fast_engine.nominal_position_model.copy()
        packet={'timestamp':0.,'joint_pos':q,'joint_vel':np.zeros(29),'imu_acc':np.array([0.,0.,9.81]),'imu_gyro':np.zeros(3),
            'foot_contact':np.ones(2,np.int32),'foot_load':np.array([160.,160.])}
        c.alpha=.5;c.hiking_command=.25;c.fast_command=0.;c.last_policy=0.
        c.selection=type('Selection',(),{'fast_weight':.5,'state':'BLEND_HIKING'})()
        _,row=c.update(packet)
        self.assertTrue(row['cautious_transfer_wait']);self.assertGreater(row['hiking_command_mps'],0.)
        self.assertEqual(row['velocity_command_mps'],0.);self.assertEqual(row['mpc_contact_model'],'fast')
        self.assertEqual(row['fast_weight'],0.);self.assertEqual(row['selected_reference'],'initial_measured_balance_tasks')

    def test_terrain_WBC_tracks_MPC_segment_instead_of_parallel_gait_PD(self):
        model=n.RigidModel('assets/generated/g1_cad_dynamics.xml')
        c=VisualActionFusion(list(model.names),np.max(abs(model.motor_limits()),axis=1),.005,cautious_terrain=True)
        q=c.fast_engine.nominal_position_model.copy();zero=np.zeros(29)
        packet={'timestamp':0.,'joint_pos':q,'joint_vel':zero,'imu_acc':np.array([0.,0.,9.81]),'imu_gyro':np.zeros(3),
            'foot_contact':np.ones(2,np.int32),'foot_load':np.array([160.,160.])}
        *_,state=c._observe(packet);c.selection=type('Selection',(),{'state':'HIKING'})();c.navigation_direction=np.array([1.,0.])
        c.terrain_task_reference(q,q,zero,state,np.ones(2,np.int32),np.ones(2)*160.,0.)
        _,row=c.terrain_task_reference(q,q,zero,state,np.ones(2,np.int32),np.ones(2)*160.,.3)
        np.testing.assert_allclose(row['com_reference'],state.com,atol=1e-12)
        self.assertGreater(np.linalg.norm(np.array(row['gait_com_intent'])-state.com),.005)
        acceleration=c.centroidal.next_acceleration.copy()
        _,row=c.terrain_task_reference(q,q,zero,state,np.ones(2,np.int32),np.ones(2)*160.,.305)
        np.testing.assert_allclose(row['com_reference'],state.com+.005*state.velocity+.5*.005**2*acceleration,atol=1e-12)
        np.testing.assert_allclose(row['com_velocity_reference'],state.velocity+.005*acceleration,atol=1e-12)

    def test_one_estimator_gate_and_observation_per_command(self):
        model=n.RigidModel('assets/generated/g1_cad_dynamics.xml')
        with mock.patch.object(n,'StateEstimator',wraps=n.StateEstimator) as estimator, mock.patch.object(n,'CommandGate',wraps=n.CommandGate) as gate:
            c=VisualActionFusion(list(model.names),np.max(abs(model.motor_limits()),axis=1),.005,experimental_braking=True)
            self.assertEqual(estimator.call_count,1);self.assertEqual(gate.call_count,1)
        self.assertFalse(hasattr(c.fast_engine,'gate'));self.assertFalse(hasattr(c.hiking_engine,'estimator'))
        c.navigation_map=nav.NavigationMap(-2,-2,.04,150,100);c.navigation_map.update(plane(),0.)
        c.consume_depth(np.ones((36,64),np.float32),0.,1);c.tracking_valid=True;c.vision_timestamp=0.
        q=c.fast_engine.nominal_position_model.copy();q[model.names.index('left_shoulder_roll_joint')]=.45;q[model.names.index('right_shoulder_roll_joint')]=-.45
        packet={'timestamp':0.,'joint_pos':q,'joint_vel':np.zeros(29),'imu_acc':np.array([0.,0.,9.81]),'imu_gyro':np.zeros(3),
            'foot_contact':np.ones(2,np.int32),'foot_load':np.array([160.,160.])}
        # Actual native WBC with frozen proprioception: verifies wiring and
        # sequence ownership only. No simulated movement/speed claim follows.
        with mock.patch.object(c,'_observe',wraps=c._observe) as observe:
            for i in range(8):
                packet['timestamp']=i*.005;command,row=c.update(packet)
                self.assertEqual(row['sequence'],i+1);self.assertEqual(command.shape,(29,))
                self.assertEqual(row['gate_status'],0);self.assertIn(row['source'],'VISUAL_ACTION_FUSION')
            self.assertEqual(observe.call_count,8)
        # Exercise the first fractional blend at the real control period. A
        # preview shorter than dt must never reach native project_policy.
        c.selection=type('Selection',(),{'fast_weight':.95,'state':'BLEND_HIKING'})()
        packet['timestamp']=.04;c.last_policy=.04
        command,row=c.update(packet)
        self.assertGreaterEqual(c.joint_preview_horizon,c.dt)
        self.assertLess(c.alpha,1.);self.assertEqual(row['sequence'],9)
        c.ever_fast=True;c.selection=type('Selection',(),{'fast_weight':1.,'state':'BRAKE_FAST'})()
        packet['timestamp']=.045;c.last_policy=.045;_,row=c.update(packet)
        self.assertEqual(c.control_family,'braking');self.assertEqual(c.period,c.fast_engine.period)
        self.assertEqual(row['velocity_command_mps'],0.)
        self.assertTrue(c.braking_capture_steps)
        # A measured back foot must remain releasable for a capture step while
        # the selected Fast policy is still in authority; no early stance lock.
        s=c.model.state();planned=c.planned_contacts(q,q,np.zeros(29),s,np.ones(2,np.int32),np.ones(2)*160.,.2)
        np.testing.assert_array_equal(planned,[1,0])
        shared=c.policy_wbc;c.command=0.;c.observation_pose.active=True;c.observation_pose.pitch=-.1
        torque,info=c.observation_reference(q,q,np.zeros(29),s,np.ones(2,np.int32),np.ones(2)*160.,.05)
        self.assertIs(c.policy_wbc,shared);self.assertEqual(torque.shape,(29,));self.assertEqual(info['selected_reference'],'observation_task_space')
        self.assertLess(info['floating_dynamics_residual'],1e-4)
        points=np.array(info['force_contact_points_world'])
        for side in range(2):
            sole=c.model.sole_candidates(side)
            for point in points[4*side:4*side+4]:self.assertLess(np.linalg.norm(sole-point,axis=1).min(),1e-10)
        c.selection=type("Selection",(),{"state":"HIKING"})();c.centroidal=None
        torque,info=c.terrain_task_reference(q,q,np.zeros(29),s,np.ones(2,np.int32),np.ones(2)*160.,.055)
        self.assertIs(c.policy_wbc,shared);self.assertEqual(info["selected_reference"],"measured_terrain_tasks")
        self.assertEqual(torque.shape,(29,));self.assertLess(info["floating_dynamics_residual"],1e-4)
        c.observation_anchor_ready=False
        c.observation_reference(q,q,np.zeros(29),s,np.ones(2,np.int32),np.ones(2)*160.,.055)
        self.assertEqual(c.centroidal_model,'point_contacts')
        c.terrain_task_reference(q,q,np.zeros(29),s,np.ones(2,np.int32),np.ones(2)*160.,.055)
        self.assertEqual(c.centroidal_model,'finite_material');self.assertEqual(c.centroidal.contact_point_forces.shape,(12,24))
        c.observation_pose.active=False;c.observation_pose.state="IDLE"
        c.cautious_terrain=True;c.alpha=0.;c.selection=type("Selection",(),{"fast_weight":0.,"state":"HIKING"})()
        c.last_policy=.055;packet["timestamp"]=.055
        _,row=c.update(packet)
        self.assertEqual(c.command,0.);self.assertEqual(row["selected_reference"],"measured_terrain_tasks")


if __name__=='__main__':unittest.main()
