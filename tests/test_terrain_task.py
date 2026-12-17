import unittest
import numpy as np
from scipy.spatial.transform import Rotation
import visual_control as native
from visual_runtime.terrain_task import TerrainTaskReference,stationary_transfer_ready,step_reachability,measured_observation_margin
from test_control import MODEL,posture


class TerrainTaskTests(unittest.TestCase):
    def test_contact_evidence_is_distinct_from_loaded_flat_support(self):
        from types import SimpleNamespace
        m,s=self.scene();task=TerrainTaskReference()
        ref=SimpleNamespace(phase='LOAD_SUPPORT',completed_steps=0,failed=False,ready=False,contacts=np.ones(2,np.int32))
        task.gait=SimpleNamespace(update=lambda *args:ref)
        raw=np.array([0,1],np.int32)
        _,diag=task.update(s,m,raw,np.array([2.,325.]),None,0.,False,None,None,s.feet)
        np.testing.assert_array_equal(diag['planned_contacts'],[1,1])
        self.assertEqual(diag['measured_light_contact_acquisition'],[True,False])
        _,diag=task.update(s,m,raw,np.array([0.,325.]),None,.01,False,None,None,s.feet)
        np.testing.assert_array_equal(diag['planned_contacts'],[0,1])
        _,diag=task.update(s,m,raw,np.array([.05,325.]),None,.015,False,None,None,s.feet)
        np.testing.assert_array_equal(diag['planned_contacts'],[1,1])
        _,diag=task.update(s,m,raw,np.array([-.05,325.]),None,.017,False,None,None,s.feet)
        np.testing.assert_array_equal(diag['planned_contacts'],[0,1])
        ref.phase='LIFT';ref.contacts=np.array([0,1],np.int32)
        _,diag=task.update(s,m,raw,np.array([2.,325.]),None,.02,False,None,None,s.feet)
        np.testing.assert_array_equal(diag['planned_contacts'],[0,1])
        ref.phase='SETTLE';ref.contacts=np.ones(2,np.int32)
        _,diag=task.update(s,m,raw,np.array([.4,325.]),None,.022,False,None,None,s.feet)
        np.testing.assert_array_equal(diag['planned_contacts'],[1,1])
        ref.phase='LOAD_SUPPORT';q=m.joint_positions();q[m.names.index('left_ankle_pitch_joint')]+=.06
        m.update(np.array([0.,0.,.72]),np.array([1.,0,0,0]),np.zeros(3),np.zeros(3),q,np.zeros(29))
        _,diag=task.update(m.state(),m,raw,np.array([2.,325.]),None,.025,False,None,None,m.state().feet)
        np.testing.assert_array_equal(diag['planned_contacts'],[1,1])
        points=m.sole_force_points(0)
        self.assertEqual(np.linalg.matrix_rank(points-points.mean(axis=0),tol=1e-9),1)

    def test_search_skips_nearer_unreachable_patch_without_inventing_support(self):
        import visual_navigation as nav
        from test_navigation import plane
        feet=np.array([[0.,.1,0.],[0.,-.1,0.]])
        for side in range(2):
            sign=1. if side==0 else -1.
            desired=np.array([.18,sign*.07,0.]);faces=step_reachability(feet,side,np.array([1.,0.]))
            m=nav.NavigationMap(-1.,-1.,.04,100,100)
            self.assertFalse(m.foothold(desired,0.,xy_halfspaces=faces).valid)
            m.update(plane(-.5,.8,-.5,.5,spacing=.006),0.)
            nearer=m.foothold(desired,0.,length=.19,width=.11)
            self.assertTrue(nearer.valid)
            self.assertGreater(np.max(faces[:,:2]@nearer.position[:2]-faces[:,2]),.001)
            reachable=m.foothold(desired,0.,length=.19,width=.11,xy_halfspaces=faces)
            self.assertTrue(reachable.valid)
            self.assertLessEqual(np.max(faces[:,:2]@reachable.position[:2]-faces[:,2]),1e-9)
            self.assertFalse(m.foothold(desired,1.,length=.19,width=.11,xy_halfspaces=faces,maximum_age=.5).valid)

    def scene(self):
        m=native.RigidModel(str(MODEL));q=posture(m.names);z=np.zeros(3)
        m.update(np.array([0.,0.,.72]),np.array([1.,0,0,0]),z,z,q,np.zeros(29))
        return m,m.state()

    def test_native_kinematic_retention_never_supplies_an_unmeasured_force(self):
        m,s=self.scene();task=TerrainTaskReference();raw=np.ones(2,np.int32);loads=np.ones(2)*s.mass*9.81/2
        ref,diag=task.update(s,m,raw,loads,None,0.,False,None,None,s.feet)
        self.assertIsNotNone(ref)
        raw[0]=0;loads[0]=0.
        ref,diag=task.update(s,m,raw,loads,None,.01,False,None,None,s.feet)
        self.assertEqual(ref.contacts[0],1)  # Historic kinematic prior exists.
        self.assertEqual(diag['planned_contacts'][0],0)  # It cannot become force.
        self.assertEqual(task.decisions,[])

    def test_transfer_refuses_unloaded_fast_or_rolling_support(self):
        m,s=self.scene();raw=np.ones(2,np.int32);loads=np.ones(2)*160.
        self.assertTrue(stationary_transfer_ready(m,s,raw,loads))
        self.assertFalse(stationary_transfer_ready(m,s,np.array([0,1]),loads))
        self.assertFalse(stationary_transfer_ready(m,s,raw,np.array([10.,310.])))
        q=m.joint_positions();m.update(np.array([0.,0.,.72]),np.array([1.,0,0,0]),np.array([.2,0.,0.]),np.zeros(3),q,np.zeros(29))
        self.assertFalse(stationary_transfer_ready(m,m.state(),raw,loads))
        m.update(np.array([0.,0.,.72]),np.array([np.cos(.03),np.sin(.03),0,0]),np.zeros(3),np.zeros(3),q,np.zeros(29))
        self.assertFalse(stationary_transfer_ready(m,m.state(),raw,loads))

    def test_stationary_scan_uses_actual_loaded_support_but_refuses_unbalanced_candidate(self):
        m,s=self.scene();raw=np.ones(2,np.int32);loads=np.ones(2)*160.
        # No map is supplied; this describes only feet already carrying load.
        self.assertGreater(measured_observation_margin(m,s,raw,loads,s.com),.025)
        self.assertLess(measured_observation_margin(m,s,raw,loads,s.com+[.5,0.,0.]),0.)
        self.assertFalse(np.isfinite(measured_observation_margin(m,s,np.array([0,1]),loads,s.com)))
        self.assertFalse(np.isfinite(measured_observation_margin(m,s,raw,np.array([10.,310.]),s.com)))

    def test_measured_scan_support_handles_real_encoder_stance_at_unequal_levels(self):
        import json
        from pathlib import Path
        x=json.loads((Path(__file__).parent/'data/unequal_stance_v73.json').read_text());m,s=self.scene()
        args=[np.array(x[k]) for k in ['estimate_position','estimate_quaternion_wxyz','estimate_velocity']]
        q=np.array(x['joint_position']);dq=np.array(x['joint_velocity'])
        m.update(*args,np.zeros(3),q,dq);state=m.state();levels=[m.sole_candidates(i)[:,2].min() for i in range(2)]
        self.assertGreater(abs(levels[0]-levels[1]),.10)
        candidate=native.RigidModel(str(MODEL));q[m.names.index('waist_pitch_joint')]=-.35
        candidate.update(*args,np.zeros(3),q,np.zeros(29))
        margin=measured_observation_margin(m,state,np.array(x['measured_foot_contact']),np.array(x['foot_load']),candidate.state().com)
        self.assertGreater(margin,.025)

    def test_preview_clamps_phase_without_advancing_measured_contact_FSM(self):
        m,state=self.scene();gait=native.ContactGait(state,0.)
        self.assertTrue(gait.begin_step(0,state.feet[0]+[.16,0.,0.],np.eye(3),0.,state))
        future=gait.preview_com(.5,state,12,.06)
        np.testing.assert_allclose(future[-1,:2],state.feet[1,:2],atol=1e-12)
        np.testing.assert_allclose(future[-1,3:],0.,atol=1e-12)
        ref=gait.update(.01,state,np.ones(2,np.int32),np.ones(2)*160.)
        self.assertEqual(ref.phase,'SHIFT')
        np.testing.assert_allclose(gait.preview_com(.01,state)[0,:3],ref.com,atol=1e-12)
        with self.assertRaises(ValueError):gait.preview_com(0.,state)

    def test_shared_odom_correction_carries_native_stance_anchors(self):
        m,s=self.scene();task=TerrainTaskReference();raw=np.ones(2,np.int32);loads=np.ones(2)*160.
        ref,_=task.update(s,m,raw,loads,None,0.,False,None,None,s.feet);feet=ref.feet.copy()
        R=Rotation.from_euler('z',.1).as_matrix();t=np.array([.2,-.1,.03]);task.shift_odom(R,t)
        ref,_=task.update(s,m,raw,loads,None,.01,False,None,None,s.feet)
        np.testing.assert_allclose(ref.feet,feet@R.T+t,atol=1e-12)
        with self.assertRaises(ValueError):task.shift_odom(Rotation.from_euler('x',.1).as_matrix(),t)


if __name__=='__main__':unittest.main()
