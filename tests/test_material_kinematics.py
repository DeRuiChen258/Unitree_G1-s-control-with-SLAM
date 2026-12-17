"""Current CAD contact rank and no-slip dynamics; not physical task proof."""
import unittest
import numpy as np
from scipy.spatial.transform import Rotation
import visual_control as n
from test_control import MODEL,posture


class MaterialKinematicsTests(unittest.TestCase):
    def test_knee_internal_reserve_keeps_the_forward_bending_branch(self):
        import json
        from pathlib import Path
        d=json.loads((Path(__file__).parent/'fixtures/lift_encoder_pose_v84.json').read_text())
        m=n.RigidModel(str(MODEL));zero=np.zeros(3);q=np.array(d['joint_position'])
        m.update(np.array(d['position']),np.array(d['quaternion_wxyz']),zero,zero,q,np.zeros(29));s=m.state()
        limits=m.motor_limits()
        for i,name in enumerate(m.names):
            if 'ankle_' in name or 'waist_roll' in name or 'waist_pitch' in name:limits[i]=[-25.,25.]
        w=n.WholeBodyController(m,q,.005,limits);feet=s.feet.copy();feet[1]=np.array(d['target'])
        rotations=list(s.foot_rotation);rotations[1]=np.array(d['planned_rotation'])@Rotation.from_euler('y',.2).as_matrix()
        args=(s.com,zero,zero,s.torso,feet,np.zeros((2,3)),np.zeros((2,3)),rotations,np.array([1,0],np.int32),np.tile([0.,0.,1.],(2,1)),.5)
        options=dict(material_contact_kinematics=True,joint_position_reserve=.04,joint_barrier_gain=12.,
            contact_force_reference=np.array([[0.,0.,s.mass*9.81],[0.,0.,0.]]),contact_force_weight=10.)
        baseline=w.solve(*args,**options);out=w.solve(*args,**options,knee_position_reserve=.25)
        self.assertTrue(baseline.qp.valid);self.assertTrue(out.qp.valid,out.qp.status)
        knee=m.names.index('right_knee_joint');a=out.acceleration[m.velocity_indices()[knee]];lower=m.limits()[knee,0]+.25
        self.assertGreater(a,10.)
        self.assertGreaterEqual(q[knee]+.5*.12**2*a,lower-1e-6)
        self.assertGreaterEqual(a+12.**2*(q[knee]-lower),-1e-6)
        self.assertLess(out.dynamics_residual,1e-5)
        self.assertTrue(np.all(out.torque>=limits[:,0]-1e-5));self.assertTrue(np.all(out.torque<=limits[:,1]+1e-5))
        disabled=w.solve(*args,**options,knee_position_reserve=0.)
        np.testing.assert_allclose(disabled.torque,baseline.torque,atol=1e-6)
        for bad in [-.1,.6,float('nan'),float('inf')]:
            with self.assertRaises(ValueError):w.solve(*args,**options,knee_position_reserve=bad)

    def test_mpc_resultant_force_reference_allocates_existing_contact_forces(self):
        m=n.RigidModel(str(MODEL));zero=np.zeros(3);q=posture(m.names)
        m.update(np.array([0.,0.,.78]),np.array([1.,0,0,0]),zero,zero,q,np.zeros(29));s=m.state()
        w=n.WholeBodyController(m,q,.005,m.motor_limits())
        args=[s.com,zero,zero,s.torso,s.feet,np.zeros((2,3)),np.zeros((2,3)),s.foot_rotation,
            np.ones(2,np.int32),np.tile([0.,0.,1.],(2,1)),.5]
        target=np.array([[0.,0.,.45*s.mass*9.81],[0.,0.,.55*s.mass*9.81]])
        baseline=w.solve(*args,material_contact_kinematics=True)
        out=w.solve(*args,material_contact_kinematics=True,contact_force_reference=target,contact_force_weight=10.)
        self.assertTrue(baseline.qp.valid);self.assertTrue(out.qp.valid,out.qp.status)
        old=baseline.forces.reshape(2,4,3).sum(1);actual=out.forces.reshape(2,4,3).sum(1)
        self.assertLess(np.linalg.norm(actual-target),.05*np.linalg.norm(old-target))
        self.assertLess(out.dynamics_residual,1e-5);self.assertGreaterEqual(out.forces[:,2].min(),-1e-5)
        self.assertLessEqual(np.max(np.abs(out.forces[:,:2])-.5/np.sqrt(2)*out.forces[:,2,None]),1e-5)
        disabled=w.solve(*args,material_contact_kinematics=True,contact_force_reference=target,contact_force_weight=0.)
        np.testing.assert_allclose(disabled.torque,baseline.torque,atol=1e-6)
        for invalid in [-1.,float('nan'),float('inf')]:
            with self.assertRaises(ValueError):w.solve(*args,contact_force_reference=target,contact_force_weight=invalid)
        for bad in [np.ones((1,3)),np.ones((2,2)),np.full((2,3),np.nan)]:
            with self.assertRaises(ValueError):w.solve(*args,contact_force_reference=bad,contact_force_weight=10.)
        with self.assertRaises(ValueError):w.solve(*args,contact_force_weight=10.)
        args[8]=np.array([1,0],np.int32)
        with self.assertRaises(ValueError):w.solve(*args,contact_force_reference=target,contact_force_weight=10.)

    def test_balanced_centroidal_tasks_track_both_linear_and_angular_dynamics(self):
        m=n.RigidModel(str(MODEL));zero=np.zeros(3)
        for pitch,roll in [(0.,0.),(.06,0.),(.06,.06)]:
            with self.subTest(pitch=pitch,roll=roll):
                q=posture(m.names);q[m.names.index('left_ankle_pitch_joint')]+=pitch
                q[m.names.index('left_ankle_roll_joint')]+=roll
                m.update(np.array([0.,0.,.78]),np.array([1.,0,0,0]),zero,zero,q,np.zeros(29));s=m.state()
                limits=m.motor_limits()
                for i,name in enumerate(m.names):
                    if 'ankle_' in name or 'waist_roll' in name or 'waist_pitch' in name:limits[i]=[-25.,25.]
                w=n.WholeBodyController(m,q,.005,limits)
                args=(s.com,zero,np.array([.1,-.05,-.1]),s.torso,s.feet,np.zeros((2,3)),np.zeros((2,3)),s.foot_rotation,
                    np.ones(2,np.int32),np.tile([0.,0.,1.],(2,1)),.5)
                # Generate an attainable six-dimensional target from another
                # valid solve with the SAME hard constraints. An arbitrary
                # acceleration/moment pair need not be kinematically feasible.
                probe_args=list(args);probe_args[3]=s.torso@Rotation.from_euler('x',.04).as_matrix()
                feasible=w.solve(*probe_args,material_contact_kinematics=True)
                self.assertTrue(feasible.qp.valid,feasible.qp.status)
                acceleration=feasible.forces.sum(0)/s.mass-np.array([0.,0.,9.81])
                moment=np.cross(feasible.force_positions-s.com,feasible.forces).sum(0)/s.mass
                args=list(args);args[2]=acceleration
                untracked=w.solve(*args,material_contact_kinematics=True)
                self.assertTrue(untracked.qp.valid,untracked.qp.status)
                out=w.solve(*args,material_contact_kinematics=True,angular_momentum_rate_reference=moment,
                    centroidal_moment_weight=1e6,com_task_weight=1000.)
                self.assertTrue(out.qp.valid,out.qp.status);self.assertLess(out.dynamics_residual,1e-5)
                actual_acceleration=out.forces.sum(0)/s.mass-np.array([0.,0.,9.81])
                actual_moment=np.cross(out.force_positions-s.com,out.forces).sum(0)/s.mass
                # These remain finite-cost tasks, subordinate to all hard
                # constraints. Compare a six-dimensional error in matching
                # acceleration units rather than demand exact soft tracking.
                def error(result):
                    linear=result.forces.sum(0)/s.mass-np.array([0.,0.,9.81])
                    angular=np.cross(result.force_positions-s.com,result.forces).sum(0)/s.mass
                    return np.linalg.norm(linear-acceleration)**2+np.linalg.norm((angular-moment)/.7)**2
                self.assertLess(error(out),.1*error(untracked))
                self.assertTrue(np.all(out.torque>=limits[:,0]-1e-5));self.assertTrue(np.all(out.torque<=limits[:,1]+1e-5))
                for bad in [0.,-1.,float('nan'),float('inf')]:
                    with self.assertRaises(ValueError):w.solve(*args,com_task_weight=bad)

    def test_centroidal_moment_task_uses_actual_material_force_moments(self):
        m=n.RigidModel(str(MODEL));zero=np.zeros(3);q=posture(m.names)
        for pitch,roll in [(0.,0.),(.06,0.),(.06,.06)]:
            with self.subTest(pitch=pitch,roll=roll):
                q=posture(m.names);q[m.names.index('left_ankle_pitch_joint')]+=pitch
                q[m.names.index('left_ankle_roll_joint')]+=roll
                m.update(np.array([0.,0.,.78]),np.array([1.,0,0,0]),zero,zero,q,np.zeros(29));s=m.state()
                args=(s.com,zero,zero,s.torso,s.feet,np.zeros((2,3)),np.zeros((2,3)),s.foot_rotation,
                    np.ones(2,np.int32),np.tile([0.,0.,1.],(2,1)),.5)
                w=n.WholeBodyController(m,q,.005,m.motor_limits());target=np.array([.1,0.,0.])
                baseline=w.solve(*args,material_contact_kinematics=True)
                enabled=w.solve(*args,material_contact_kinematics=True,
                    angular_momentum_rate_reference=target,centroidal_moment_weight=1e6)
                self.assertTrue(baseline.qp.valid,baseline.qp.status);self.assertTrue(enabled.qp.valid,enabled.qp.status)
                actual=lambda result:np.cross(result.force_positions-s.com,result.forces).sum(0)/s.mass
                self.assertLess(np.linalg.norm(actual(enabled)-target),np.linalg.norm(actual(baseline)-target)*.15)
                self.assertLess(enabled.dynamics_residual,1e-5)
                self.assertGreaterEqual(enabled.forces[:,2].min(),-1e-5)
                self.assertLessEqual(np.max(np.abs(enabled.forces[:,:2])-.5/np.sqrt(2)*enabled.forces[:,2,None]),1e-5)
                self.assertTrue(np.all(enabled.torque>=m.motor_limits()[:,0]-1e-5))
                self.assertTrue(np.all(enabled.torque<=m.motor_limits()[:,1]+1e-5))
                # Weight zero must preserve the old QP even with a nonzero
                # optional target; this also checks the default API path.
                disabled=w.solve(*args,material_contact_kinematics=True,
                    angular_momentum_rate_reference=target,centroidal_moment_weight=0.)
                np.testing.assert_allclose(disabled.torque,baseline.torque,atol=1e-6)
                gated=w.solve(*args,material_contact_kinematics=True,
                    angular_momentum_rate_reference=target,centroidal_moment_weight=1e6,moment_on_degenerate_support_only=True)
                self.assertTrue(gated.qp.valid,gated.qp.status)
                if pitch==0. and roll==0.:
                    self.assertEqual(gated.centroidal_moment_weight_applied,0.)
                    np.testing.assert_allclose(gated.torque,baseline.torque,atol=1e-6)
                else:
                    self.assertEqual(gated.centroidal_moment_weight_applied,1e6)
                    np.testing.assert_allclose(gated.torque,enabled.torque,atol=1e-6)
                for invalid in [-1.,float('nan'),float('inf')]:
                    with self.assertRaises(ValueError):w.solve(*args,centroidal_moment_weight=invalid)
                with self.assertRaises(ValueError):w.solve(*args,angular_momentum_rate_reference=np.array([np.nan,0.,0.]))

    def test_full_patch_preserves_validated_sole_pose_stabilization(self):
        m=n.RigidModel(str(MODEL));q=posture(m.names);z=np.zeros(3)
        m.update(np.array([0.,0.,.78]),np.array([1.,0,0,0]),z,z,q,np.zeros(29));s=m.state()
        w=n.WholeBodyController(m,q,.005,m.motor_limits());feet=s.feet.copy();feet[:,2]-=.001
        args=(s.com,z,z,s.torso,feet,np.zeros((2,3)),np.zeros((2,3)),s.foot_rotation,np.ones(2,np.int32),np.tile([0.,0.,1.],(2,1)),.5)
        previous=w.solve(*args);material=w.solve(*args,material_contact_kinematics=True)
        self.assertTrue(previous.qp.valid);self.assertTrue(material.qp.valid,material.qp.status)
        np.testing.assert_array_equal(material.contact_kinematic_rank,[6,6])
        np.testing.assert_allclose(material.torque,previous.torque,atol=1e-6)
        np.testing.assert_allclose(material.acceleration,previous.acceleration,atol=1e-6)

    def test_moving_edge_pivot_keeps_material_constraints_and_exact_bias(self):
        m=n.RigidModel(str(MODEL));q=posture(m.names);q[m.names.index('left_ankle_pitch_joint')]+=.06;zero=np.zeros(3)
        m.update(np.array([0.,0.,.78]),np.array([1.,0,0,0]),zero,zero,q,np.zeros(29));s=m.state()
        J=np.vstack([m.jacobian(m.foot(side),p) for side in range(2) for p in m.sole_force_points(side)])
        _,singular,Vt=np.linalg.svd(J,full_matrices=True);null=Vt[np.count_nonzero(singular>1e-9):].T
        pivot=m.jacobian(m.foot(0),s.feet[0],True)[1];v=null@(null.T@pivot);v*=.05/(pivot@v)
        m.update(np.array([0.,0.,.78]),np.array([1.,0,0,0]),v[:3],v[3:6],q,v[np.array(m.velocity_indices())]);s=m.state()
        np.testing.assert_allclose(J@m.generalized_velocity(),0.,atol=1e-12)
        w=n.WholeBodyController(m,q,.005,m.motor_limits())
        out=w.solve(s.com,s.velocity,zero,s.torso,s.feet,np.zeros((2,3)),np.zeros((2,3)),[np.eye(3),np.eye(3)],
            np.ones(2,np.int32),np.tile([0.,0.,1.],(2,1)),.5,material_contact_kinematics=True)
        self.assertTrue(out.qp.valid,out.qp.status);self.assertLess(out.dynamics_residual,1e-5)
        points=[]
        for side in range(2):
            body=m.foot(side)
            for p in m.sole_force_points(side):
                points.append((body,m.rotation(body).T@(p-m.body_position(body)),m.jacobian(body,p)))
        # Independent finite difference along the same generalized velocity;
        # each test point stays attached to its material body during the step.
        eps=1e-7;quat=Rotation.from_rotvec(eps*v[3:6]).as_quat()[[3,0,1,2]]
        m.update(np.array([0.,0.,.78])+eps*v[:3],quat,v[:3],v[3:6],q+eps*v[np.array(m.velocity_indices())],v[np.array(m.velocity_indices())])
        for body,local,J0 in points:
            p=m.body_position(body)+m.rotation(body)@local
            drift=(m.jacobian(body,p)-J0)@v/eps
            np.testing.assert_allclose(J0@out.acceleration+drift,0.,atol=1e-5)

    def test_point_edge_and_patch_preserve_only_their_actual_kinematic_rank(self):
        m=n.RigidModel(str(MODEL));zero=np.zeros(3)
        for pitch,roll,expected in [(0.,0.,6),(.06,0.,5),(.06,.06,3)]:
            q=posture(m.names);q[m.names.index('left_ankle_pitch_joint')]+=pitch;q[m.names.index('left_ankle_roll_joint')]+=roll
            m.update(np.array([0.,0.,.78]),np.array([1.,0,0,0]),zero,zero,q,np.zeros(29));s=m.state()
            w=n.WholeBodyController(m,q,.005,m.motor_limits());rotations=[np.eye(3),np.eye(3)]
            out=w.solve(s.com,zero,zero,s.torso,s.feet,np.zeros((2,3)),np.zeros((2,3)),rotations,np.ones(2,np.int32),
                np.tile([0.,0.,1.],(2,1)),.5,material_contact_kinematics=True)
            self.assertTrue(out.qp.valid,out.qp.status);self.assertLess(out.dynamics_residual,1e-5)
            self.assertEqual(out.contact_kinematic_rank[0],expected);self.assertEqual(out.contact_kinematic_rank[1],6)
            for side in range(2):
                for point in out.force_positions[4*side:4*side+4]:
                    np.testing.assert_allclose(m.jacobian(m.foot(side),point)@out.acceleration,0.,atol=1e-5)
            self.assertGreaterEqual(out.forces[:,2].min(),-1e-5)
            if expected==5:
                # The actual edge stays fixed while the free pivot moves the
                # pitched sole toward flat; it is not a fictitious rigid weld.
                angular=m.jacobian(m.foot(0),s.feet[0],True)@out.acceleration
                self.assertLess(angular[1],-.01)


if __name__=='__main__':unittest.main()
