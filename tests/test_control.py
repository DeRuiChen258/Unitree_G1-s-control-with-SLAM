"""Dynamics/optimization/estimation invariants before connecting real actuators."""
from pathlib import Path
import unittest
import numpy as np
import visual_control as control

ROOT=Path(__file__).resolve().parents[1]
MODEL=ROOT/"assets/generated/g1_cad_dynamics.xml"


def posture(names):
    q=np.zeros(len(names))
    for i,name in enumerate(names):
        if "hip_pitch" in name:q[i]=-.1
        elif "knee" in name:q[i]=.3
        elif "ankle_pitch" in name:q[i]=-.2
        elif "shoulder_pitch" in name:q[i]=.3
        elif "shoulder_roll" in name:q[i]=.25 if name.startswith("left") else -.25
        elif "elbow" in name:q[i]=.97
        elif "wrist_roll" in name:q[i]=.15 if name.startswith("left") else -.15
    return q


class ControlTests(unittest.TestCase):
    def test_final_reference_governor_bounds_policy_jumps_and_reset_inputs(self):
        lo=np.array([-.8,-.25]);hi=np.array([.5,.25]);speed=np.array([6.,4.]);dt=.001
        governor=control.JointReferenceGovernor(lo,hi,speed,dt)
        with self.assertRaises(RuntimeError):governor.step(np.zeros(2))
        for invalid in [np.zeros(3),np.array([np.nan,0.]),np.array([1.,0.])]:
            with self.assertRaises(ValueError):governor.reset(invalid)
        prior=np.zeros(2);governor.reset(prior)
        for i in range(600):
            target=np.array([3.,-2.]) if i<300 else np.array([-3.,2.])
            result=governor.step(target)
            self.assertTrue(np.all(abs(result-prior)<=speed*dt+1e-12))
            self.assertTrue(np.all(result>=lo));self.assertTrue(np.all(result<=hi));prior=result
        np.testing.assert_allclose(prior,[lo[0],hi[1]],atol=1e-12)
        with self.assertRaises(ValueError):governor.step(np.array([np.inf,0.]))
        governor.reset(np.zeros(2));np.testing.assert_allclose(governor.step(np.ones(2)),[.006,.004])
        governor.set_speed(np.array([2.,1.]))
        np.testing.assert_allclose(governor.step(np.ones(2)),[.008,.005])
        for invalid in [np.array([0.,1.]),np.ones(3),np.array([np.nan,1.])]:
            with self.assertRaises(ValueError):governor.set_speed(invalid)
    def test_rotated_support_polygon_constrains_real_mpc(self):
        a=np.pi/4;rotation=np.array([[np.cos(a),-np.sin(a),0],[np.sin(a),np.cos(a),0],[0,0,1.]])
        feet=np.array([[0.,0,0],[.2,-.25,0]])
        faces=control.support_polygon(feet,[rotation,np.eye(3)],np.array([1,0],np.int32))
        self.assertEqual(faces.shape,(4,3))
        self.assertFalse(np.all(faces[:,:2]@np.array([.06,-.06])<=faces[:,2]))
        n=25;mpc=control.LipmMpc(n,.04)
        out=mpc.solve(np.array([0.,0,.7]),np.zeros(3),np.tile([.04,-.04,.7],(n,1)),
                      np.full((n,2),-.2),np.full((n,2),.2),np.ones(n)*.7,faces)
        self.assertTrue(out.qp.valid,out.qp.status)
        self.assertLessEqual(np.max(out.zmp@faces[:,:2].T-faces[:,2]),1e-4)
        capture=out.position[-1,:2]+np.sqrt(.7/9.81)*out.velocity[-1,:2]
        self.assertTrue(np.all(faces[:,:2]@capture<=faces[:,2]+1e-4))

    def test_active_set_matrix_lifetime_and_changed_working_set(self):
        solver=control.ActiveSetQp()
        for i in range(80):
            angle=i*.03;rotation=np.array([[np.cos(angle),-np.sin(angle)],[np.sin(angle),np.cos(angle)]])
            result=solver.solve(np.eye(2),-rotation.T@np.array([2.,-2.]),rotation,-np.ones(2),np.ones(2))
            self.assertTrue(result.valid,result.status)
            np.testing.assert_allclose(rotation@result.x,[1.,-1.],atol=1e-6)
            self.assertLess(result.dual,1e-5)
            # Allocate differently shaped storage between calls: the native
            # hotstart must retain its own previous H/A, not an Eigen temporary.
            np.full((100,13),i,dtype=float)
        bad=solver.solve(np.eye(1),np.zeros(1),np.ones((2,1)),np.array([1.,-2.]),np.array([2.,-1.]))
        self.assertFalse(bad.valid)
        good=solver.solve(np.eye(1),np.array([-2.]),np.eye(1),np.zeros(1),np.ones(1))
        self.assertTrue(good.valid);self.assertAlmostEqual(good.x[0],1,places=6)

    def test_self_clearance_is_a_kinematic_constraint(self):
        m=control.RigidModel(str(MODEL));q=posture(m.names);z=np.zeros(3)
        m.update(np.array([0.,0,.78]),np.array([1.,0,0,0]),z,z,q,np.zeros(29))
        rows=m.self_separation()
        self.assertEqual(rows.shape[1],37);self.assertTrue(np.isfinite(rows).all())
        active=(np.linalg.norm(rows[:,:35],axis=1)>1e-5)&(rows[:,36]>.005)&(rows[:,36]<.12)
        self.assertTrue(active.any())
        np.testing.assert_allclose(rows[active,35],2*(.015-rows[active,36])/.12**2,atol=1e-6)

    def test_qp_solution_update_and_infeasibility(self):
        q=control.DenseQp()
        a=q.solve(np.eye(2),np.array([-1.,-2.]),np.eye(2),np.zeros(2),np.ones(2))
        self.assertTrue(a.valid);np.testing.assert_allclose(a.x,[1,1],atol=1e-4)
        b=q.solve(np.eye(2),np.array([0.,0.]),np.eye(2),np.zeros(2),np.ones(2))
        self.assertTrue(b.valid);np.testing.assert_allclose(b.x,0,atol=1e-4)
        with self.assertRaises(ValueError):
            q.solve(np.eye(2),np.zeros(2),np.eye(2),np.ones(2),np.zeros(2))
        impossible=q.solve(np.eye(1),np.zeros(1),np.ones((2,1)),np.array([1.,-2.]),np.array([2.,-1.]))
        self.assertFalse(impossible.valid)

    def test_self_distance_broad_phase_preserves_all_active_constraints(self):
        m=control.RigidModel(str(MODEL));rng=np.random.default_rng(823);q0=posture(m.names)
        for rate in [0.,.3,3.,15.]:
            for _ in range(4):
                q=np.clip(q0+rng.uniform(-.12,.12,29),m.limits()[:,0]+.01,m.limits()[:,1]-.01)
                dq=rng.uniform(-rate,rate,29);v=rng.uniform(-rate,rate,3)
                m.update(np.array([0.,0,.78]),np.array([1.,0,0,0]),v,v,q,dq)
                optimized=m.self_separation();exact=m.self_separation(broad_phase=False)
                active=exact[:,35]>-1e19
                np.testing.assert_array_equal(optimized[:,35]>-1e19,active)
                np.testing.assert_allclose(optimized[active],exact[active],rtol=1e-11,atol=1e-10)

    def test_stationary_imu_covariance_and_contact(self):
        e=control.StateEstimator();e.initialize(np.array([0.,0.,.78]),np.array([1.,0,0,0]),0)
        for i in range(100):
            state=e.propagate(np.array([0.,0,9.81]),np.zeros(3),.005*(i+1))
        np.testing.assert_allclose(state.position,[0,0,.78],atol=1e-12)
        np.testing.assert_allclose(state.velocity,0,atol=1e-12)
        feet=np.array([[0,.1,-.78],[0,-.1,-.78]])
        state=e.contact_update(feet,np.zeros((2,3)),np.ones(2,dtype=np.int32),np.zeros(3))
        self.assertGreater(np.linalg.eigvalsh(state.covariance).min(),0)
        with self.assertRaises(ValueError):
            e.propagate(np.zeros(3),np.zeros(3),.5)

    def test_known_model_mass_jacobian_and_gravity_wbc(self):
        m=control.RigidModel(str(MODEL));q=posture(m.names);z=np.zeros(3)
        m.update(z,np.array([1.,0,0,0]),z,z,q,np.zeros(29))
        h=-m.state().feet[:,2].min()
        m.update(np.array([0.,0,h]),np.array([1.,0,0,0]),z,z,q,np.zeros(29))
        state=m.state();mass=m.mass_matrix()
        np.testing.assert_allclose(mass,mass.T,atol=1e-10)
        self.assertGreater(np.linalg.eigvalsh(mass).min(),0)
        self.assertAlmostEqual(state.mass,33.341142036,places=4)
        w=control.WholeBodyController(m,q,.005,m.motor_limits())
        out=w.solve(state.com,z,z,np.eye(3),state.feet,np.zeros((2,3)),np.zeros((2,3)),
                    state.foot_rotation,np.ones(2,dtype=np.int32),np.tile([0.,0,1.],(2,1)),.7)
        self.assertTrue(out.qp.valid,out.qp.status)
        self.assertLess(out.dynamics_residual,.02)
        self.assertLess(out.qp.violation,.03)
        self.assertAlmostEqual(out.forces[:,2].sum(),state.mass*9.81,delta=.5)
        self.assertTrue(np.all(out.torque<=m.motor_limits()[:,1]+.03))
        self.assertTrue(np.all(out.torque>=m.motor_limits()[:,0]-.03))

    def test_mpc_dynamics_support_and_changed_goal(self):
        n=20;dt=.04;mpc=control.LipmMpc(n,dt)
        ref=np.tile([.03,0,.7],(n,1));lo=np.tile([-.05,-.08],(n,1));hi=np.tile([.12,.08],(n,1))
        a=mpc.solve(np.array([0.,0,.7]),np.zeros(3),ref,lo,hi,np.ones(n)*.7)
        self.assertTrue(a.qp.valid,a.qp.status)
        np.testing.assert_allclose(a.position[1:,:2],a.position[:-1,:2]+dt*a.velocity[:-1,:2]+.5*dt*dt*a.acceleration[:-1,:2],atol=1e-4)
        self.assertTrue(np.all(a.zmp>=lo-1e-4));self.assertTrue(np.all(a.zmp<=hi+1e-4))
        ref[:,0]=-.03
        b=mpc.solve(np.array([0.,0,.7]),np.zeros(3),ref,lo,hi,np.ones(n)*.7)
        self.assertTrue(b.qp.valid,b.qp.status)
        self.assertGreater(a.next_acceleration[0],b.next_acceleration[0])


if __name__=="__main__":unittest.main(verbosity=2)
