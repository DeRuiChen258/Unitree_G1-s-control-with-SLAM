import unittest
from pathlib import Path
import numpy as np
import visual_control as native
from scipy.spatial.transform import Rotation
from test_control import posture

ROOT=Path(__file__).resolve().parents[1]


class DynamicControlTests(unittest.TestCase):
    def test_task_wbc_brakes_before_a_joint_stop_instead_of_returning_after_it(self):
        m=native.RigidModel(str(ROOT/'assets/generated/g1_cad_dynamics.xml'));q=posture(m.names);z=np.zeros(3)
        ankle=m.names.index('right_ankle_pitch_joint');limits=m.limits();q[ankle]=limits[ankle,0]+.10
        dq=np.zeros(29);dq[ankle]=-.8
        m.update(np.array([0.,0.,.78]),np.array([1.,0,0,0]),z,z,q,dq);s=m.state()
        w=native.WholeBodyController(m,q,.005,m.motor_limits())
        args=(s.com,z,z,s.torso,s.feet,np.zeros((2,3)),np.zeros((2,3)),s.foot_rotation,np.array([1,0],np.int32),np.tile([0.,0.,1.],(2,1)),.5)
        out=w.solve(*args,joint_position_reserve=.04,joint_barrier_gain=12.)
        self.assertTrue(out.qp.valid,out.qp.status);self.assertLess(out.dynamics_residual,1e-5)
        acceleration=out.acceleration[m.velocity_indices()[ankle]]
        self.assertGreater(acceleration,0.)
        minimum=q[ankle]-dq[ankle]**2/(2.*acceleration)
        self.assertGreater(minimum,limits[ankle,0]+.04)
        for bad in [-1.,float('nan'),41.]:
            with self.assertRaises(ValueError):w.solve(*args,joint_barrier_gain=bad)
        for bad in [-.01,float('nan'),.16]:
            with self.assertRaises(ValueError):w.solve(*args,joint_position_reserve=bad)

    def test_joint_policy_weights_preserve_identity_and_free_swing_drive(self):
        m=native.RigidModel(str(ROOT/"assets/generated/g1_cad_dynamics.xml"));q=posture(m.names);z=np.zeros(3)
        m.update(np.array([0.,0.,.78]),np.array([1.,0,0,0]),z,z,q,np.zeros(29));w=native.WholeBodyController(m,q,.001,m.motor_limits())
        desired=np.zeros(29);desired[m.names.index('left_knee_joint')]=5.;gain=np.ones(29)*.002
        args=(desired,np.array([0.,0.,-9.81]),np.zeros(2,np.int32),np.zeros(2),gain)
        base=w.project_policy(*args);identity=w.project_policy(*args,joint_policy_weights=np.ones(29))
        self.assertTrue(base.qp.valid);self.assertTrue(identity.qp.valid)
        np.testing.assert_allclose(identity.torque,base.torque,atol=1e-6)
        weights=np.ones(29)
        for i,name in enumerate(m.names):
            if name.startswith('right_'):weights[i]=.01
        weighted=w.project_policy(*args,joint_policy_weights=weights)
        self.assertTrue(weighted.qp.valid,weighted.qp.status)
        knee=m.names.index('left_knee_joint');dof=m.velocity_indices()[knee]
        # Changing another joint's task can change coupled acceleration and
        # torque. The preserved task is the implicit drive response.
        base_drive=base.torque[knee]+gain[knee]*base.acceleration[dof]
        weighted_drive=weighted.torque[knee]+gain[knee]*weighted.acceleration[dof]
        self.assertLessEqual(abs(weighted_drive-desired[knee]),abs(base_drive-desired[knee])+1e-4)
        self.assertLess(weighted.dynamics_residual,1e-5)
        for invalid in [np.ones(28),np.full(29,np.nan),np.zeros(29),np.ones(29)*1.01]:
            with self.assertRaises(ValueError):w.project_policy(*args,joint_policy_weights=invalid)

    def test_policy_priority_does_not_reduce_unconstrained_joint_drive_response(self):
        m=native.RigidModel(str(ROOT/"assets/generated/g1_cad_dynamics.xml"));q=posture(m.names);z=np.zeros(3)
        m.update(np.array([0.,0.,.78]),np.array([1.,0,0,0]),z,z,q,np.zeros(29));w=native.WholeBodyController(m,q,.001,m.motor_limits())
        desired=np.zeros(29);desired[m.names.index('left_knee_joint')]=5.;gain=np.ones(29)*.002
        a=w.project_policy(desired,np.array([0.,0.,-9.81]),np.zeros(2,np.int32),np.zeros(2),gain,policy_torque_weight=100.)
        b=w.project_policy(desired,np.array([0.,0.,-9.81]),np.zeros(2,np.int32),np.zeros(2),gain,policy_torque_weight=1.)
        self.assertTrue(a.qp.valid,a.qp.status);self.assertTrue(b.qp.valid,b.qp.status)
        np.testing.assert_allclose(a.torque,b.torque,atol=1e-5)
        np.testing.assert_allclose(a.acceleration,b.acceleration,atol=1e-4)

    def test_pelvis_feedback_restores_tilt_hidden_by_opposite_waist_rotation(self):
        m=native.RigidModel(str(ROOT/"assets/generated/g1_cad_dynamics.xml"));q=posture(m.names);z=np.zeros(3)
        q[m.names.index('waist_pitch_joint')]=-.15;quat=Rotation.from_euler('y',.15).as_quat()[[3,0,1,2]]
        m.update(np.array([0.,0.,.78]),quat,z,z,q,np.zeros(29));s=m.state();contact=np.ones(2,np.int32)
        self.assertLess(np.arccos(np.clip(s.torso[2,2],-1,1)),.01)
        w=native.WholeBodyController(m,q,.001,m.motor_limits());load=np.ones(2)*s.mass*9.81/2
        desired=m.bias()[np.array(m.velocity_indices())]
        a=w.project_policy(desired,z,contact,load,hard_contact_translation=True,policy_torque_weight=1.)
        b=w.project_policy(desired,z,contact,load,hard_contact_translation=True,policy_torque_weight=1.,upright_weight=144.)
        self.assertTrue(a.qp.valid,a.qp.status);self.assertTrue(b.qp.valid,b.qp.status)
        J=m.jacobian(m.body_id('pelvis'),m.body_position(m.body_id('pelvis')),True)
        restoring=-60.*np.sin(.15)
        self.assertLess(abs((J@b.acceleration)[1]-restoring),abs((J@a.acceleration)[1]-restoring))
        self.assertAlmostEqual((J@b.acceleration)[1],restoring,delta=.1)

    def test_centroidal_moment_reference_enters_actual_contact_force_distribution(self):
        m=native.RigidModel(str(ROOT/"assets/generated/g1_cad_dynamics.xml"));q=posture(m.names);z=np.zeros(3)
        m.update(np.array([0.,0.,.78]),np.array([1.,0,0,0]),z,z,q,np.zeros(29));s=m.state()
        w=native.WholeBodyController(m,q,.001,m.motor_limits());target=np.array([.1,0.,0.])
        out=w.project_policy(np.zeros(29),z,np.ones(2,np.int32),np.ones(2)*s.mass*9.81/2,
            hard_contact_translation=True,policy_torque_weight=1.,angular_momentum_rate_reference=target,
            centroidal_moment_weight=1e5,vertical_com_weight=1e4,horizontal_com_weight=1e3)
        self.assertTrue(out.qp.valid,out.qp.status)
        actual=np.cross(out.force_positions-s.com,out.forces).sum(0)/s.mass
        np.testing.assert_allclose(actual,target,atol=.01);self.assertLess(out.dynamics_residual,1e-5)
        with self.assertRaises(ValueError):w.project_policy(np.zeros(29),z,np.ones(2,np.int32),np.ones(2),centroidal_moment_weight=-1.)

    def test_explicit_torso_upright_feedback_restores_tilt_without_fixing_yaw(self):
        m=native.RigidModel(str(ROOT/"assets/generated/g1_cad_dynamics.xml"));q=posture(m.names);z=np.zeros(3)
        q[m.names.index('waist_pitch_joint')]=.15
        m.update(np.array([0.,0.,.78]),np.array([1.,0,0,0]),z,z,q,np.zeros(29));s=m.state();contact=np.ones(2,np.int32)
        w=native.WholeBodyController(m,q,.001,m.motor_limits())
        static=w.solve(s.com,z,z,s.torso,s.feet,np.zeros((2,3)),np.zeros((2,3)),s.foot_rotation,contact,np.tile([0.,0,1.],(2,1)),.5)
        self.assertTrue(static.qp.valid,static.qp.status)
        load=np.ones(2)*s.mass*9.81/2
        low=w.project_policy(static.torque,z,contact,load,hard_contact_translation=True,policy_torque_weight=1.)
        high=w.project_policy(static.torque,z,contact,load,hard_contact_translation=True,policy_torque_weight=1.,upright_weight=144.)
        self.assertTrue(low.qp.valid,low.qp.status);self.assertTrue(high.qp.valid,high.qp.status)
        J=m.jacobian(m.torso(),m.body_position(m.torso()),True)
        self.assertLess((J@high.acceleration)[1],(J@low.acceleration)[1]-.1)
        with self.assertRaises(ValueError):w.project_policy(static.torque,z,contact,load,upright_weight=float('nan'))

    def test_com_bias_is_exact_after_initialization_and_derivative_reset(self):
        m=native.RigidModel(str(ROOT/"assets/generated/g1_cad_dynamics.xml"));q=posture(m.names);z=np.zeros(3);dq=np.zeros(29)
        for i,name in enumerate(m.names):
            if 'shoulder_' in name:dq[i]=3.
        m.update(np.array([0.,0,.78]),np.array([1.,0,0,0]),z,z,q,dq)
        M=m.mass_matrix();bias=m.bias();J=m.com_jacobian();v=m.generalized_velocity();drift=bias[:3]/M[0,0]-[0,0,9.81]
        np.testing.assert_allclose(M[:3]/M[0,0],J,atol=1e-12)
        eps=1e-7;m.update(np.array([0.,0,.78]),np.array([1.,0,0,0]),z,z,q+eps*dq,dq)
        np.testing.assert_allclose((m.com_jacobian()-J)@v/eps,drift,atol=1e-5)
        m.update(np.array([0.,0,.78]),np.array([1.,0,0,0]),z,z,q,dq)
        w=native.WholeBodyController(m,q,.001,m.motor_limits())
        for reset in [False,True]:
            if reset:w.reset_derivatives()
            out=w.project_policy(bias[np.array(m.velocity_indices())],z,np.ones(2,np.int32),np.ones(2)*M[0,0]*9.81/2,
                vertical_com_weight=1e6,horizontal_com_weight=1e6,hard_contact_translation=True)
            self.assertTrue(out.qp.valid,out.qp.status)
            # Independently check acceleration from floating-base force balance.
            np.testing.assert_allclose(out.forces.sum(0)/M[0,0]-[0,0,9.81],0.,atol=.02)
            self.assertLess(out.dynamics_residual,1e-5)

    def test_sticking_cad_contact_constrains_translation_and_allows_rotation(self):
        m=native.RigidModel(str(ROOT/"assets/generated/g1_cad_dynamics.xml"));q=posture(m.names);z=np.zeros(3)
        m.update(z,np.array([1.,0,0,0]),z,z,q,np.zeros(29));h=-m.state().feet[:,2].min()
        m.update(np.array([0.,0.,h]),np.array([1.,0,0,0]),z,z,q,np.zeros(29))
        w=native.WholeBodyController(m,q,.005,m.motor_limits());desired=np.zeros(29);desired[m.names.index('left_ankle_pitch_joint')]=5.
        result=w.project_policy(desired,z,np.ones(2,np.int32),np.ones(2)*m.state().mass*9.81/2,hard_contact_translation=True)
        self.assertTrue(result.qp.valid,result.qp.status);angular=[]
        for side in range(2):
            p=result.force_positions[4*side:4*side+4].mean(0)
            np.testing.assert_allclose(m.jacobian(m.foot(side),p)@result.acceleration,0.,atol=1e-5)
            angular.append(np.linalg.norm(m.jacobian(m.foot(side),p,True)@result.acceleration))
        self.assertGreater(max(angular),1e-3);self.assertLess(result.dynamics_residual,1e-5)
        self.assertTrue(np.all(result.forces[:,2]>=-1e-5))
        self.assertTrue(np.all(abs(result.forces[:,:2])<=.5/np.sqrt(2)*result.forces[:,2,None]+1e-5))

    def test_centroidal_height_envelope_follows_observed_descending_support(self):
        n=12;m=native.CentroidalMpc(n,.06);mass=33.341142
        feet=np.tile([0.,.11,.34,0.,-.11,.17],(n,1));contacts=np.ones((n,2),np.int32);contacts[0]=[1,0]
        position=np.array([0.,0.,.885]);velocity=np.array([0.,0.,-1.4]);z=np.zeros(3)
        old=m.solve(position,velocity,z,mass,z,.34,feet,contacts)
        self.assertFalse(old.qp.valid)
        ground=np.full((n,2),.17);ground[0]=.34
        r=m.solve(position,velocity,z,mass,z,.34,feet,contacts,ground)
        self.assertTrue(r.qp.valid,r.qp.status)
        self.assertTrue(np.all(r.position[:,2]>=ground[:,0]+.48-1e-5));self.assertTrue(np.all(r.position[:,2]<=ground[:,1]+.82+1e-5))
        np.testing.assert_allclose(r.position[1],position+.06*velocity+.5*.06**2*r.next_acceleration,atol=1e-6)
        self.assertTrue(np.all(r.forces[:,[2,5]]<=600.+1e-5));self.assertTrue(np.all(r.forces[:,[2,5]]>=-1e-5))
        for bad in [np.zeros((2,2)),np.full((n,2),np.nan),np.tile([.3,.1],(n,1))]:
            with self.assertRaises(ValueError):m.solve(position,velocity,z,mass,z,.34,feet,contacts,bad)

    def test_estimator_and_wbc_share_the_observed_cad_contact_patch(self):
        m=native.RigidModel(str(ROOT/"assets/generated/g1_cad_dynamics.xml"));q=posture(m.names);z=np.zeros(3)
        q[m.names.index('left_ankle_pitch_joint')]+=.25
        m.update(z,np.array([1.,0,0,0]),z,z,q,np.zeros(29));mask=np.array([1<<8,0],np.int32)
        selected=m.contact_kinematics(np.eye(3),mask);candidate=m.sole_candidates(0)[8]
        np.testing.assert_allclose(selected.points[0],candidate,atol=1e-12)
        self.assertGreater(candidate[2],m.sole_candidates(0)[:,2].min()+.01)
        w=native.WholeBodyController(m,q,.005,m.motor_limits());s=m.state()
        r=w.project_policy(np.zeros(29),z,np.ones(2,np.int32),np.ones(2)*s.mass*9.81/2,support_masks=mask)
        self.assertTrue(r.qp.valid,r.qp.status);self.assertLess(r.dynamics_residual,1e-5)
        np.testing.assert_allclose(r.force_positions[:4],np.tile(candidate,(4,1)),atol=1e-12)
        with self.assertRaises(ValueError):m.contact_kinematics(np.eye(3),np.array([1<<20,0],np.int32))

    def test_foot_ik_checks_limits_without_mutating_the_online_model(self):
        m=native.RigidModel(str(ROOT/"assets/generated/g1_cad_dynamics.xml"));q=posture(m.names);z=np.zeros(3)
        m.update(z,np.array([1.,0,0,0]),z,z,q,np.zeros(29));s=m.state()
        for side in [0,1]:
            a=m.foot_ik(side,s.feet[side],s.foot_rotation[side]);self.assertTrue(a.valid)
            self.assertFalse(m.foot_ik(side,s.feet[side]+[2.,0,0],s.foot_rotation[side]).valid)
        np.testing.assert_array_equal(m.joint_positions(),q)
        np.testing.assert_array_equal(m.state().feet,s.feet)

    def test_stance_ik_is_private_and_rejects_reflections_and_degenerate_heading(self):
        m=native.RigidModel(str(ROOT/"assets/generated/g1_cad_dynamics.xml"));q=posture(m.names);z=np.zeros(3)
        m.update(z,np.array([1.,0,0,0]),z,z,q,np.zeros(29));s=m.state()
        result=m.stance_ik(s.com,s.feet,s.foot_rotation,np.eye(3))
        self.assertTrue(result.valid)
        np.testing.assert_array_equal(m.joint_positions(),q)
        np.testing.assert_array_equal(m.state().feet,s.feet)
        reflection=np.diag([-1.,1.,1.])
        with self.assertRaises(ValueError):m.foot_ik(0,s.feet[0],reflection)
        with self.assertRaises(ValueError):m.stance_ik(s.com,s.feet,[reflection,np.eye(3)],np.eye(3))
        with self.assertRaises(ValueError):m.stance_ik(s.com,s.feet,s.foot_rotation,Rotation.from_euler('y',np.pi/2).as_matrix())

    def test_gait_stance_references_follow_gravity_aligned_odom_corrections(self):
        m=native.RigidModel(str(ROOT/"assets/generated/g1_cad_dynamics.xml"));q=posture(m.names);z=np.zeros(3)
        m.update(z,np.array([1.,0,0,0]),z,z,q,np.zeros(29));s=m.state();g=native.ContactGait(s,0.)
        contact=np.ones(2,np.int32);loads=np.ones(2)*s.mass*9.81/2
        before=g.update(.5,s,contact,loads);R=Rotation.from_euler("z",.3);t=np.array([.4,-.2,.1])
        g.shift_odom(R.as_matrix(),t);quat=R.as_quat()
        m.update(t,quat[[3,0,1,2]],z,z,q,np.zeros(29));after=g.update(.5,m.state(),contact,loads)
        np.testing.assert_allclose(after.feet,before.feet@R.as_matrix().T+t,atol=1e-9)
        np.testing.assert_allclose(after.com,R.apply(before.com)+t,atol=1e-9)
        with self.assertRaises(ValueError):g.shift_odom(Rotation.from_euler("x",.1).as_matrix(),t)

    def test_ik_residuals_describe_the_returned_final_configuration(self):
        m=native.RigidModel(str(ROOT/"assets/generated/g1_cad_dynamics.xml"));q=posture(m.names);z=np.zeros(3)
        m.update(z,np.array([1.,0,0,0]),z,z,q,np.zeros(29));s=m.state()
        check=native.RigidModel(str(ROOT/"assets/generated/g1_cad_dynamics.xml"))
        for offset in [[.015,.01,-.03],[.8,.5,-.4]]:
            target=s.com+offset;r=m.stance_ik(target,s.feet,s.foot_rotation,np.eye(3))
            quat=Rotation.from_matrix(r.pelvis).as_quat()[[3,0,1,2]]
            check.update(r.base_position,quat,z,z,r.joints,np.zeros(29));actual=check.state()
            position=max(np.linalg.norm(actual.com-target),*np.linalg.norm(actual.feet-s.feet,axis=1))
            angular=max(Rotation.from_matrix(a@b.T).magnitude() for a,b in zip(s.foot_rotation,actual.foot_rotation))
            self.assertAlmostEqual(r.position_error,position,places=10)
            self.assertAlmostEqual(r.rotation_error,angular,places=10)
            self.assertTrue(np.all(r.joints>=m.limits()[:,0]));self.assertTrue(np.all(r.joints<=m.limits()[:,1]))

    def test_contact_locus_and_visual_corrections_preserve_the_same_gauge(self):
        e=native.StateEstimator();z=np.zeros(3);e.initialize(np.array([0.,0,.78]),np.array([1.,0,0,0]),0.)
        feet=np.array([[0,.1,-.78],[0,-.1,-.78]]);contacts=np.ones(2,np.int32)
        e.contact_update(feet,np.zeros((2,3)),contacts,z)
        feet[0,0]+=.1;e.shift_contact(0,np.array([.1,0,0]))
        state=e.contact_update(feet,np.zeros((2,3)),contacts,z)
        np.testing.assert_allclose(state.position,[0,0,.78],atol=1e-9)
        corrected=e.vision_update(np.array([.03,0,.78]),np.array([1.,0,0,0]),1e-8).position.copy()
        for i in range(100):
            e.propagate(np.array([0.,0,9.81]),z,(i+1)*.005)
            state=e.contact_update(feet,np.zeros((2,3)),contacts,z)
        np.testing.assert_allclose(state.position,corrected,atol=1e-7)
        self.assertGreater(np.linalg.eigvalsh(state.covariance).min(),0)

    def test_rolling_support_point_comes_from_own_sole_geometry(self):
        m=native.RigidModel(str(ROOT/"assets/generated/g1_cad_dynamics.xml"));q=posture(m.names);z=np.zeros(3)
        m.update(z,np.array([1.,0,0,0]),z,z,q,np.zeros(29))
        flat=m.contact_kinematics(np.eye(3));self.assertEqual(flat.modes[0],flat.modes[1]);self.assertNotEqual(flat.modes[0],0)
        self.assertEqual(m.sole_candidates(0).shape,(13,3))
        q[m.names.index("left_ankle_pitch_joint")]+=.18
        m.update(z,np.array([1.,0,0,0]),z,z,q,np.zeros(29));edge=m.contact_kinematics(np.eye(3))
        self.assertNotEqual(edge.modes[0],flat.modes[0]);self.assertEqual(edge.modes[1],flat.modes[1])
        self.assertLess(edge.points[0,2],m.state().feet[0,2])
        e=native.StateEstimator()
        with self.assertRaises(ValueError):e.reset_contact(2)

    def test_centroidal_dynamics_friction_and_real_force_scale(self):
        n=12;dt=.06;mass=33.341142036
        contacts=np.ones((n,2),np.int32);feet=np.tile([0,.12,0,0,-.12,0],(n,1)).astype(float)
        mpc=native.CentroidalMpc(n,dt)
        static=mpc.solve(np.array([0.,0,.7]),np.zeros(3),np.zeros(3),mass,np.zeros(3),0.,feet,contacts)
        self.assertTrue(static.qp.valid,static.qp.status)
        self.assertAlmostEqual(static.forces[0,[2,5]].sum(),mass*9.81,delta=2.)
        contacts[:6,1]=0;contacts[6:,0]=0;feet[6:,3]=.45
        target=np.array([.8,0.,0.]);pos=np.array([0.,0,.7])
        moving=mpc.solve(pos,np.array([.4,0,0]),np.zeros(3),mass,target,0.,feet,contacts)
        self.assertTrue(moving.qp.valid,moving.qp.status)
        forces=moving.forces.reshape(n,2,3)
        self.assertLess(np.max(abs(forces[contacts==0])),.01)
        self.assertTrue(np.all(abs(forces[:,:,:2])<=.5/np.sqrt(2)*forces[:,:,2,None]+.01))
        acceleration=forces.sum(axis=1)/mass+[0,0,-9.81]
        np.testing.assert_allclose(moving.velocity[1:],moving.velocity[:-1]+dt*acceleration[:-1],atol=1e-4)
        np.testing.assert_allclose(moving.position[1:],moving.position[:-1]+dt*moving.velocity[:-1]+.5*dt**2*acceleration[:-1],atol=1e-4)
        np.testing.assert_allclose(moving.next_acceleration,acceleration[0],atol=1e-6)
        for k in range(n-1):
            nominal=pos+target*(k*dt)
            rate=sum((np.cross(feet[k,3*s:3*s+3]-nominal,forces[k,s]) for s in range(2)))/mass
            np.testing.assert_allclose(moving.momentum[k+1]-moving.momentum[k],dt*rate,atol=1e-4)

    def test_policy_projection_preserves_feasible_gravity_torques(self):
        m=native.RigidModel(str(ROOT/"assets/generated/g1_cad_dynamics.xml"));q=posture(m.names);z=np.zeros(3)
        m.update(z,np.array([1.,0,0,0]),z,z,q,np.zeros(29));height=-m.state().feet[:,2].min()
        m.update(np.array([0.,0,height]),np.array([1.,0,0,0]),z,z,q,np.zeros(29));state=m.state()
        w=native.WholeBodyController(m,q,.005,m.motor_limits());contacts=np.ones(2,np.int32)
        reference=w.solve(state.com,z,z,np.eye(3),state.feet,np.zeros((2,3)),np.zeros((2,3)),state.foot_rotation,
                          contacts,np.tile([0.,0,1.],(2,1)),.5)
        self.assertTrue(reference.qp.valid)
        result=w.project_policy(reference.torque,np.zeros(3),contacts,np.ones(2)*state.mass*9.81/2)
        self.assertTrue(result.qp.valid,result.qp.status);self.assertLess(result.dynamics_residual,1e-5)
        self.assertLess(result.qp.violation,1e-4)
        self.assertTrue(np.all(result.forces.reshape(2,4,3)[:,:,2].sum(axis=1)<=1200.+1e-5))
        self.assertTrue(np.all(result.torque>=m.motor_limits()[:,0]-1e-5))
        self.assertTrue(np.all(result.torque<=m.motor_limits()[:,1]+1e-5))

    def test_vertical_balance_task_weight_changes_real_constrained_acceleration(self):
        m=native.RigidModel(str(ROOT/"assets/generated/g1_cad_dynamics.xml"));q=posture(m.names);z=np.zeros(3)
        m.update(z,np.array([1.,0,0,0]),z,z,q,np.zeros(29));h=-m.state().feet[:,2].min()
        m.update(np.array([0.,0,h]),np.array([1.,0,0,0]),z,z,q,np.zeros(29));s=m.state();contact=np.ones(2,np.int32)
        w=native.WholeBodyController(m,q,.005,m.motor_limits())
        static=w.solve(s.com,z,z,np.eye(3),s.feet,np.zeros((2,3)),np.zeros((2,3)),s.foot_rotation,contact,np.tile([0.,0,1.],(2,1)),.5)
        self.assertTrue(static.qp.valid)
        target=np.array([0.,0.,2.]);load=np.ones(2)*s.mass*9.81/2
        low=w.project_policy(static.torque,target,contact,load,np.zeros(29),0.,25.)
        high=w.project_policy(static.torque,target,contact,load,np.zeros(29),0.,250.)
        self.assertTrue(low.qp.valid,low.qp.status);self.assertTrue(high.qp.valid,high.qp.status)
        a=m.com_jacobian()@low.acceleration;b=m.com_jacobian()@high.acceleration
        self.assertLess(abs(b[2]-2.),abs(a[2]-2.));self.assertLess(high.dynamics_residual,1e-5)
        with self.assertRaises(ValueError):w.project_policy(static.torque,target,contact,load,np.zeros(29),0.,float('nan'))
        horizontal=np.array([.75,0.,0.])
        low=w.project_policy(static.torque,horizontal,contact,load,horizontal_com_weight=25.)
        high=w.project_policy(static.torque,horizontal,contact,load,horizontal_com_weight=1000.)
        self.assertTrue(low.qp.valid,low.qp.status);self.assertTrue(high.qp.valid,high.qp.status)
        self.assertLess(abs((m.com_jacobian()@high.acceleration)[0]-.75),abs((m.com_jacobian()@low.acceleration)[0]-.75))
        self.assertLess(high.dynamics_residual,1e-5)
        with self.assertRaises(ValueError):w.project_policy(static.torque,horizontal,contact,load,horizontal_com_weight=-1.)
        priority=w.project_policy(static.torque,horizontal,contact,load,horizontal_com_weight=1000.,policy_torque_weight=1.)
        self.assertTrue(priority.qp.valid,priority.qp.status)
        self.assertLess(abs((m.com_jacobian()@priority.acceleration)[0]-.75),abs((m.com_jacobian()@high.acceleration)[0]-.75))
        with self.assertRaises(ValueError):w.project_policy(static.torque,horizontal,contact,load,policy_torque_weight=0.)

    def test_joint_damper_brakes_toward_narrow_limits_and_preserves_hard_bounds(self):
        m=native.RigidModel(str(ROOT/"assets/generated/g1_cad_dynamics.xml"));q=posture(m.names);z=np.zeros(3)
        m.update(z,np.array([1.,0,0,0]),z,z,q,np.zeros(29));w=native.WholeBodyController(m,q,.005,m.motor_limits())
        desired=np.zeros(29);j=m.names.index('left_ankle_roll_joint');desired[j]=10.
        a=w.project_policy(desired,z,np.zeros(2,np.int32),np.zeros(2),np.ones(29)*.02,12.)
        self.assertTrue(a.qp.valid,a.qp.status)
        ddq=a.acceleration[np.array(m.velocity_indices())];dt=.005
        qnext=q+.5*dt*dt*ddq;vnext=dt*ddq;limits=m.limits()
        self.assertTrue(np.all(vnext<=12*(limits[:,1]-qnext)+a.velocity_damper_slack+1e-5))
        self.assertTrue(np.all(vnext>=-12*(qnext-limits[:,0])-a.velocity_damper_slack-1e-5))
        with self.assertRaises(ValueError):w.project_policy(desired,z,np.zeros(2,np.int32),np.zeros(2),np.ones(29)*.02,-1.)

    def test_impact_speed_can_be_braked_without_assuming_constant_acceleration_for_100ms(self):
        m=native.RigidModel(str(ROOT/"assets/generated/g1_cad_dynamics.xml"));q=posture(m.names);z=np.zeros(3)
        j=m.names.index('left_ankle_pitch_joint');q[j]=-.45;dq=np.zeros(29);dq[j]=15.
        m.update(z,np.array([1.,0,0,0]),z,z,q,dq);w=native.WholeBodyController(m,q,.005,m.motor_limits())
        r=w.project_policy(np.zeros(29),z,np.zeros(2,np.int32),np.zeros(2),np.ones(29)*.02,12.)
        self.assertTrue(r.qp.valid,r.qp.status)
        a=r.acceleration[np.array(m.velocity_indices())];next_q=q+.005*dq+.5*.005**2*a;next_v=dq+.005*a
        self.assertTrue(np.all(next_q>=m.limits()[:,0]-1e-5));self.assertTrue(np.all(next_q<=m.limits()[:,1]+1e-5))
        self.assertTrue(np.all(abs(next_v)<=20.+1e-5))
        self.assertLess(next_v[j],dq[j])

    def test_joint_preview_brakes_before_the_stop_without_relaxing_physical_limits(self):
        m=native.RigidModel(str(ROOT/"assets/generated/g1_cad_dynamics.xml"));q=posture(m.names);z=np.zeros(3)
        j=m.names.index('left_ankle_pitch_joint');q[j]=.4;dq=np.zeros(29);dq[j]=3.
        m.update(z,np.array([1.,0,0,0]),z,z,q,dq);w=native.WholeBodyController(m,q,.001,m.motor_limits())
        desired=np.zeros(29);desired[j]=40.;contacts=np.zeros(2,np.int32);load=np.zeros(2);gain=np.ones(29)*.002
        # A faster velocity envelope isolates the preview's own contribution.
        old=w.project_policy(desired,z,contacts,load,gain,30.)
        result=w.project_policy(desired,z,contacts,load,gain,30.,joint_preview_horizon=.04,joint_preview_margin=.02)
        self.assertTrue(old.qp.valid,old.qp.status);self.assertTrue(result.qp.valid,result.qp.status)
        a=result.acceleration[np.array(m.velocity_indices())];limits=m.limits()
        self.assertLess(a[j],old.acceleration[m.velocity_indices()[j]])
        future=q+.04*dq+.5*.04**2*a
        self.assertTrue(np.all(future>=limits[:,0]+.02-1e-5));self.assertTrue(np.all(future<=limits[:,1]-.02+1e-5))
        next_q=q+.001*dq+.5*.001**2*a
        self.assertTrue(np.all(next_q>=limits[:,0]-1e-5));self.assertTrue(np.all(next_q<=limits[:,1]+1e-5))
        self.assertLess(result.dynamics_residual,1e-5)
        self.assertTrue(np.all(result.torque>=m.motor_limits()[:,0]-1e-5));self.assertTrue(np.all(result.torque<=m.motor_limits()[:,1]+1e-5))
        for horizon,margin in [(-.01,.02),(.0005,.02),(.04,-.01),(.04,1.)]:
            with self.assertRaises(ValueError):w.project_policy(desired,z,contacts,load,gain,12.,joint_preview_horizon=horizon,joint_preview_margin=margin)

    def test_directional_preview_allows_immediate_braking_near_an_ankle_stop(self):
        m=native.RigidModel(str(ROOT/"assets/generated/g1_cad_dynamics.xml"));q=posture(m.names);z=np.zeros(3)
        j=m.names.index('left_ankle_pitch_joint');q[j]=.519;dq=np.zeros(29);dq[j]=6.2
        m.update(z,np.array([1.,0,0,0]),z,z,q,dq);w=native.WholeBodyController(m,q,.001,m.motor_limits())
        r=w.project_policy(np.zeros(29),z,np.zeros(2,np.int32),np.zeros(2),np.ones(29)*.002,12.,joint_preview_horizon=.04)
        self.assertTrue(r.qp.valid,r.qp.status)
        a=r.acceleration[np.array(m.velocity_indices())];next_q=q+.001*dq+.5*.001**2*a
        self.assertLess(a[j],-3000.)
        self.assertTrue(np.all(next_q>=m.limits()[:,0]-1e-5));self.assertTrue(np.all(next_q<=m.limits()[:,1]+1e-5))
        # Holding that emergency acceleration for 40ms would cross the other
        # stop; the real controller replans after 1ms and must allow braking.
        self.assertLess(q[j]+.04*dq[j]+.5*.04**2*a[j],m.limits()[j,0])

    def test_implicit_drive_projection_uses_acceleration_and_rejects_bad_gains(self):
        m=native.RigidModel(str(ROOT/"assets/generated/g1_cad_dynamics.xml"));q=posture(m.names);z=np.zeros(3)
        m.update(z,np.array([1.,0,0,0]),z,z,q,np.zeros(29))
        w=native.WholeBodyController(m,q,.005,m.motor_limits());contacts=np.zeros(2,np.int32)
        desired=np.zeros(29);desired[m.names.index("left_knee_joint")]=5.
        gain=np.full(29,.02)
        result=w.project_policy(desired,z,contacts,np.zeros(2),gain)
        self.assertTrue(result.qp.valid,result.qp.status)
        indices=np.array(m.velocity_indices(),dtype=int)
        # In flight the motor response includes the predicted acceleration;
        # matching raw instantaneous PD instead gives a different response.
        self.assertLess(np.linalg.norm(result.torque+gain*result.acceleration[indices]-desired),.5)
        self.assertGreater(np.linalg.norm(result.torque-desired),.5)
        for bad in [np.ones(2),np.full(29,-.1),np.full(29,np.nan)]:
            with self.assertRaises(ValueError):w.project_policy(desired,z,contacts,np.zeros(2),bad)


if __name__=="__main__":unittest.main(verbosity=2)
