import unittest
from types import SimpleNamespace
import numpy as np
from scipy.spatial.transform import Rotation
import visual_control as native
from visual_runtime.terrain_reference import TerrainPolicyReference
from visual_runtime.controller import MODEL
from test_control import posture


class StepMap:
    def __init__(self,down=False,unknown=False,edge=.155,high=.151,low=.001):
        self.down=down;self.unknown=unknown;self.edge=edge;self.high=high;self.low=low
    def surface(self,x,y,now):
        high=(x<self.edge) if self.down else (x>=self.edge)
        return SimpleNamespace(valid=not self.unknown,height=self.high if high else self.low,roughness=0.)
    def foothold(self,*args):return SimpleNamespace(valid=False,position=np.zeros(3))


class TerrainReferenceTests(unittest.TestCase):
    def scene(self):
        m=native.RigidModel(str(MODEL));q=posture(m.names);z=np.zeros(3)
        m.update(z,np.array([1.,0,0,0]),z,z,q,np.zeros(29));height=-m.state().feet[:,2].min()+.001
        m.update(np.array([0.,0,height]),np.array([1.,0,0,0]),z,z,q,np.zeros(29));return m,q

    def test_unknown_cells_do_not_create_support_or_joint_corrections(self):
        m,q=self.scene();p=TerrainPolicyReference(.005);s=m.state()
        target,info=p.update(q,m,s,np.array([0,1]),np.array([0,s.mass*9.81]),StepMap(unknown=True),0.)
        np.testing.assert_array_equal(target,q);self.assertEqual(info,[])

    def test_far_policy_foot_target_does_not_trigger_on_a_distant_stair(self):
        m,q=self.scene();p=TerrainPolicyReference(.005);s=m.state()
        r=m.foot_ik(0,s.feet[0]+[.06,0,0],s.foot_rotation[0]);self.assertTrue(r.valid)
        # Outside the actual footprint's 3cm map uncertainty reserve, but
        # inside the distant policy target's 6cm forward displacement.
        edge=float(m.sole_candidates(0)[:,0].max())+.05
        _,info=p.update(r.joints,m,s,np.array([0,1]),np.array([0,s.mass*9.81]),StepMap(edge=edge),0.)
        self.assertEqual(info,[]);np.testing.assert_array_equal(p.target_correction,np.zeros(29))

    def test_near_edge_requests_clearance_without_mutating_live_robot_model(self):
        m,q=self.scene();p=TerrainPolicyReference(.005);s=m.state();feet=s.feet.copy()
        edge=float(m.sole_candidates(0)[:,0].max())-.005
        target,info=p.update(q,m,s,np.array([0,1]),np.array([0,s.mass*9.81]),StepMap(edge=edge,high=.081),0.)
        self.assertEqual(info[0]['phase'],'CLEAR_OBSERVED_EDGE');self.assertGreater(info[0]['required_lift_m'],.08)
        np.testing.assert_array_equal(m.joint_positions(),q);np.testing.assert_array_equal(m.state().feet,feet)
        self.assertTrue(np.isfinite(target).all())

    def test_each_point_uses_its_own_support_height_at_a_downward_edge(self):
        points=np.array([[-.1,0,.451],[.1,0,.301]])
        lift,levels=TerrainPolicyReference.point_clearance(StepMap(down=True,edge=0.,high=.451,low=.301),points,0.,.015)
        self.assertAlmostEqual(lift,.015);self.assertAlmostEqual(levels.max()-levels.min(),.15)

    def test_grid_edge_uncertainty_does_not_disappear_when_heel_centre_crosses(self):
        terrain=StepMap(edge=0.,high=.15,low=0.)
        points=np.array([[.01,0.,.15]])
        _,exact=TerrainPolicyReference.point_clearance(terrain,points,0.,.03)
        lift,reserved=TerrainPolicyReference.point_clearance(terrain,points,0.,.03,.03)
        self.assertEqual(exact.max()-exact.min(),0.)
        self.assertAlmostEqual(reserved.max()-reserved.min(),.15);self.assertAlmostEqual(lift,.03)
        self.assertEqual(len(reserved),1)
        _,unknown=TerrainPolicyReference.point_clearance(StepMap(unknown=True),points,0.,.03,.03)
        self.assertEqual(len(unknown),0)

    def test_loaded_stance_is_not_lifted_by_a_swing_residual(self):
        m,q=self.scene();s=m.state();p=TerrainPolicyReference(.005)
        edge=float(m.sole_candidates(0)[:,0].max())-.005
        target,info=p.update(q,m,s,np.ones(2,np.int32),np.array([.3,.7])*s.mass*9.81,StepMap(edge=edge,high=.081),0.)
        self.assertEqual(info,[]);np.testing.assert_array_equal(target,q);self.assertFalse(p.waiting)

    def test_vertical_clearance_preserves_policy_forward_placement(self):
        m,q=self.scene();s=m.state();p=TerrainPolicyReference(.005)
        forward=m.foot_ik(0,s.feet[0]+[.06,0,0],s.foot_rotation[0]);self.assertTrue(forward.valid)
        p.model.update(m.body_position(m.body_id('pelvis')),np.array([1.,0,0,0]),np.zeros(3),np.zeros(3),forward.joints,np.zeros(29))
        expected=p.model.state().feet[0].copy();edge=float(m.sole_candidates(0)[:,0].max())-.005
        _,info=p.update(forward.joints,m,s,np.array([0,1]),np.array([0,s.mass*9.81]),StepMap(edge=edge,high=.081),0.)
        self.assertTrue(info);np.testing.assert_allclose(info[0]['requested_foot_position'][:2],expected[:2],atol=1e-12)
        if info[0]['ik_valid']:self.assertFalse(p.waiting)

    def test_current_heel_clearance_is_not_capped_by_a_distant_policy_target(self):
        m,q=self.scene();s=m.state();p=TerrainPolicyReference(.005)
        forward=m.foot_ik(0,s.feet[0]+[.06,0,0],s.foot_rotation[0]);self.assertTrue(forward.valid)
        edge=float(m.sole_candidates(0)[:,0].max())-.005
        _,info=p.update(forward.joints,m,s,np.array([0,1]),np.array([0,s.mass*9.81]),StepMap(edge=edge,high=.151),0.)
        self.assertTrue(info);d=info[0];self.assertGreater(d['required_lift_m'],.15)
        self.assertGreaterEqual(d['requested_foot_position'][2],s.feet[0,2]+d['required_lift_m']-1e-10)

    def test_retracting_policy_phase_cannot_pull_clearance_behind_actual_swing(self):
        m,q=self.scene();state=m.state();p=TerrainPolicyReference(.005)
        retracted=m.foot_ik(0,state.feet[0]+[-.22,0,.05],state.foot_rotation[0]);self.assertTrue(retracted.valid)
        edge=float(m.sole_candidates(0)[:,0].max())-.005
        _,info=p.update(retracted.joints,m,state,np.array([0,1]),np.array([0,state.mass*9.81]),StepMap(edge=edge,high=.081),0.)
        self.assertTrue(info);self.assertEqual(info[0]['horizontal_placement_source'],'estimated_swing')
        np.testing.assert_allclose(info[0]['requested_foot_position'][:2],state.feet[0,:2],atol=1e-12)
        self.assertEqual(info[0]['requested_orientation'],'yaw_flat')
        np.testing.assert_array_equal(m.joint_positions(),q)

    def test_only_gravity_preserving_corrections_shift_support_history(self):
        p=TerrainPolicyReference(.005);p.support_heights[:]=[.1,.25]
        p.shift_odom(Rotation.from_euler('z',.2).as_matrix(),np.array([.3,-.1,.05]));np.testing.assert_allclose(p.support_heights,[.15,.3])
        with self.assertRaises(ValueError):p.shift_odom(Rotation.from_euler('x',.2).as_matrix(),np.zeros(3))


if __name__=='__main__':unittest.main()
