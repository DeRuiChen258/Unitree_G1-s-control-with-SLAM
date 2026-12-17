"""Finite sole support and force/moment dynamics, not physical mission proof."""
import unittest
import numpy as np
import visual_control as n
from test_control import MODEL,posture


class MaterialWrenchTests(unittest.TestCase):
    def test_preload_result_has_exact_zero_air_force_and_consistent_prediction(self):
        import json
        from pathlib import Path
        fixture=json.loads((Path(__file__).parent/'fixtures/inactive_force_plan_v86.json').read_text())
        mpc=n.CentroidalMpc(12,.06)
        for d in fixture['plans']:
            out=mpc.solve(np.array(d['position']),np.array(d['velocity']),np.array(d['momentum_per_mass']),d['mass'],
                np.array(d['velocity_reference']),d['ground_height'],np.array(d['foot_positions']),np.array(d['contacts'],np.int32),
                np.array(d['ground_height_plan']),[np.array(v) for v in d['support_vertices']],np.array(d['state_reference']),
                np.array(d['minimum_normal_force_plan']))
            self.assertTrue(out.qp.valid,out.qp.status)
            contacts=np.array(d['contacts'],bool)
            np.testing.assert_array_equal(out.forces.reshape(12,2,3)[~contacts],0.)
            np.testing.assert_array_equal(out.contact_moments.reshape(12,2,3)[~contacts],0.)
            raw=out.qp.x.reshape(12,2,6);realized=out.realized_contact_variables.reshape(12,2,6)
            np.testing.assert_array_equal(realized[~contacts],0.)
            np.testing.assert_array_equal(realized[contacts],raw[contacts])
            raw_force=d['mass']*9.81*np.concatenate([raw[:,:,:2],raw[:,:,2:].sum(2,keepdims=True)],axis=2)
            np.testing.assert_allclose(raw_force.reshape(12,6),out.raw_solver_forces,atol=1e-10)
            np.testing.assert_allclose(out.next_acceleration,out.forces[0].reshape(2,3).sum(0)/d['mass']-[0.,0.,9.81],atol=1e-12)
            physical=sum((np.cross(np.array(d['foot_positions'])[0,3*side:3*side+3]-d['position'],out.forces[0,3*side:3*side+3])
                +out.contact_moments[0,3*side:3*side+3] for side in range(2)),start=np.zeros(3))
            np.testing.assert_allclose(out.momentum[1]-out.momentum[0],.06*physical/d['mass'],atol=1e-10)
            self.assertLessEqual(out.realized_constraint_violation,1e-4)

    def test_preload_is_a_real_force_bound_only_on_current_contacts(self):
        feet=np.tile([0.,.1,0.,0.,-.1,0.],(12,1));contact=np.ones((12,2),np.int32)
        position=np.array([0.,.075,.65]);zero=np.zeros(3);floor=np.full((12,2),25.)
        for vertices in [[],[self.points,self.points]]:
            with self.subTest(material=bool(vertices)):
                mpc=n.CentroidalMpc(12,.06)
                args=(position,zero,zero,33.341142,zero,0.,feet,contact,np.empty((0,2)),vertices)
                baseline=mpc.solve(*args);out=mpc.solve(*args,minimum_normal_force_plan=floor)
                self.assertTrue(baseline.qp.valid);self.assertTrue(out.qp.valid,out.qp.status)
                self.assertGreaterEqual(out.forces[:,[2,5]].min(),25.-1e-5)
                self.assertLessEqual(out.forces[:,[2,5]].max(),600.+1e-5)
                np.testing.assert_allclose(out.next_acceleration,out.forces[0].reshape(2,3).sum(0)/33.341142-[0.,0.,9.81],atol=1e-10)
                legacy=mpc.solve(*args,minimum_normal_force_plan=np.zeros((12,2)))
                np.testing.assert_allclose(legacy.forces,baseline.forces,atol=1e-6)
        for bad in [np.zeros((11,2)),np.zeros((12,3)),np.full((12,2),np.nan),-floor,np.full((12,2),601.)]:
            with self.assertRaises(ValueError):n.CentroidalMpc().solve(position,zero,zero,33.,zero,0.,feet,contact,minimum_normal_force_plan=bad)
        air=np.tile([1,0],(12,1)).astype(np.int32)
        with self.assertRaises(ValueError):n.CentroidalMpc().solve(position,zero,zero,33.,zero,0.,feet,air,minimum_normal_force_plan=floor)

    points=np.array([[-.08,-.035,0.],[-.08,.035,0.],[.08,-.035,0.],[.08,.035,0.]])

    def test_tracking_error_does_not_move_the_measured_initial_moment_arm(self):
        position=np.array([0.,0.,.65]);zero=np.zeros(3);mass=33.341142;dt=.06
        feet=np.tile([0.,.1,0.,0.,-.1,0.],(12,1));contacts=np.ones((12,2),np.int32)
        reference=np.tile([.04,.015,.65,0.,0.,0.],(12,1))
        for vertices in [[],[self.points,self.points]]:
            with self.subTest(material=bool(vertices)):
                out=n.CentroidalMpc(12,dt).solve(position,zero,zero,mass,zero,0.,feet,contacts,np.empty((0,2)),vertices,reference)
                self.assertTrue(out.qp.valid,out.qp.status)
                physical=sum((np.cross(feet[0,3*side:3*side+3]-position,out.forces[0,3*side:3*side+3])
                    +out.contact_moments[0,3*side:3*side+3] for side in range(2)),start=np.zeros(3))
                np.testing.assert_allclose(out.momentum[1]-out.momentum[0],dt*physical/mass,atol=1e-10)

    def test_exact_material_hull_preserves_line_and_point_degeneracy(self):
        for points in [self.points,np.array([[.02,.01,0.],[.08,.04,0.]]),np.tile([.02,.01,0.],(4,1))]:
            faces=n.support_polygon_from_points(points)
            self.assertTrue(np.all(points[:,:2]@faces[:,:2].T<=faces[:,2]+1e-12))
            if len(points)==2 or np.ptp(points,axis=0).max()==0.:
                p=points[:,:2].mean()+np.array([0.,.001])
                self.assertGreater(np.max(faces[:,:2]@p-faces[:,2]),1e-6)
        for bad in [np.empty((0,3)),np.zeros((2,2)),np.zeros((65,3)),np.array([[0.,0.,0.],[0.,0.,.01]])]:
            with self.assertRaises(ValueError):n.support_polygon_from_points(bad)

    def test_shared_force_geometry_uses_owned_actual_CAD_points(self):
        m=n.RigidModel(str(MODEL));q=posture(m.names);z=np.zeros(3);m.update(z,np.array([1.,0,0,0]),z,z,q,np.zeros(29))
        for side in range(2):
            candidates=m.sole_candidates(side);points=m.sole_force_points(side)
            for point in points:
                self.assertLess(np.linalg.norm(candidates-point,axis=1).min(),1e-12)
                self.assertLess(point[2],candidates[:,2].min()+.00075)
            selected=m.sole_force_points(side,1);np.testing.assert_allclose(selected,np.tile(candidates[0],(4,1)))
            for bad in [-1,1<<len(candidates)]:
                with self.assertRaises(ValueError):m.sole_force_points(side,bad)
            points[:]=999.;self.assertLess(abs(m.sole_force_points(side)).max(),10.)

    def test_finite_sole_balances_static_offset_without_fictitious_air_wrench(self):
        mass=33.341142;dt=.06;mpc=n.CentroidalMpc(12,dt);feet=np.zeros((12,6));contacts=np.tile([1,0],(12,1)).astype(np.int32)
        pos=np.array([.06,0.,.65]);zero=np.zeros(3);faces=n.support_polygon_from_points(self.points)
        point=mpc.solve(pos,zero,zero,mass,zero,0.,feet,contacts)
        out=mpc.solve(pos,zero,zero,mass,zero,0.,feet,contacts,np.empty((0,2)),[self.points,self.points])
        self.assertTrue(point.qp.valid);self.assertTrue(out.qp.valid,out.qp.status)
        self.assertLess(abs(out.next_acceleration[0]),1e-4)
        self.assertLess(np.linalg.norm(out.momentum[-1]),.01*np.linalg.norm(point.momentum[-1]))
        self.assertLess(abs(out.forces[:,3:]).max(),.001);self.assertLess(abs(out.contact_moments[:,3:]).max(),.001)
        force=out.forces[0,:3];moment=out.contact_moments[0,:3];cop=np.array([-moment[1],moment[0]])/force[2]
        np.testing.assert_allclose(cop,[.06,0.],atol=.001)
        self.assertTrue(np.all(faces[:,:2]@cop<=faces[:,2]+1e-8))
        point_forces=out.contact_point_forces.reshape(12,2,4,3)
        self.assertGreaterEqual(point_forces[:,:,:,2].min(),-1e-5)
        self.assertTrue(np.all(abs(point_forces[:,:,:,:2])<=.5/np.sqrt(2.)*point_forces[:,:,:,2,None]+1e-5))
        np.testing.assert_allclose(point_forces.sum(axis=2).reshape(12,6),out.forces,atol=1e-10)
        np.testing.assert_allclose(np.cross(self.points[None,None,:,:],point_forces).sum(axis=2).reshape(12,6),out.contact_moments,atol=1e-10)
        for k in range(11):
            expected=sum((np.cross(feet[k,3*s:3*s+3]-pos,out.forces[k,3*s:3*s+3])+out.contact_moments[k,3*s:3*s+3] for s in range(2)),start=np.zeros(3))
            np.testing.assert_allclose(out.momentum[k+1]-out.momentum[k],dt*expected/mass,atol=1e-10)
        again=mpc.solve(pos,zero,zero,mass,zero,0.,feet,contacts)
        self.assertTrue(again.qp.valid);np.testing.assert_allclose(again.forces,point.forces,atol=1e-6)

    def test_reference_horizon_and_terminal_capture_are_physically_bounded(self):
        m=n.RigidModel(str(MODEL));q=posture(m.names);zero=np.zeros(3)
        m.update(np.array([0.,0.,.72]),np.array([1.,0,0,0]),zero,zero,q,np.zeros(29));state=m.state()
        gait=n.ContactGait(state,0.);self.assertTrue(gait.begin_step(0,state.feet[0]+[.16,0.,0.],np.eye(3),0.,state))
        reference=gait.preview_com(.5,state);vertices=[m.sole_force_points(side)-state.feet[side] for side in range(2)]
        feet=np.tile(state.feet.reshape(-1),(12,1));contacts=np.ones((12,2),np.int32);ground=float(state.feet[:,2].mean())
        mpc=n.CentroidalMpc(12,.06)
        out=mpc.solve(state.com,zero,zero,state.mass,zero,ground,feet,contacts,np.empty((0,2)),vertices,reference)
        self.assertTrue(out.qp.valid,out.qp.status)
        world=np.vstack([vertices[side]+state.feet[side] for side in range(2)]);world[:,2]=0.
        faces=n.support_polygon_from_points(world);scale=np.sqrt(np.clip(reference[-1,2]-ground,.3,.9)/9.81)
        capture=out.position[-1,:2]+scale*out.velocity[-1,:2]
        self.assertLessEqual(np.max(faces[:,:2]@capture-faces[:,2]),1e-5)
        self.assertLess(out.position[-1,1],state.com[1]-.01)
        for bad in [np.zeros((12,5)),reference+np.array([3.,0,0,0,0,0]),reference+np.array([0,0,0,0,3.,0])]:
            with self.assertRaises(ValueError):mpc.solve(state.com,zero,zero,state.mass,zero,ground,feet,contacts,np.empty((0,2)),vertices,bad)

    def test_stationary_position_error_is_closed_inside_the_constrained_MPC(self):
        mpc=n.CentroidalMpc(12,.06);mass=33.341142;position=np.array([0.,0.,.65]);velocity=np.zeros(3);momentum=np.zeros(3)
        reference=np.tile([0.,.02,.65,0.,0.,0.],(12,1));feet=np.zeros((12,6));contacts=np.tile([1,0],(12,1)).astype(np.int32)
        # Model-only receding-horizon check, not a physical episode.
        for _ in range(20):
            out=mpc.solve(position,velocity,momentum,mass,np.zeros(3),0.,feet,contacts,np.empty((0,2)),[self.points,self.points],reference)
            self.assertTrue(out.qp.valid,out.qp.status)
            position=out.position[1].copy();velocity=out.velocity[1].copy();momentum=out.momentum[1].copy()
        self.assertLess(abs(position[1]-.02),.01)
        self.assertGreater(position[1],.01)

    def test_wrench_API_refuses_invalid_or_unphysical_material_points(self):
        m=n.CentroidalMpc(12,.06);feet=np.zeros((12,6));contacts=np.ones((12,2),np.int32)
        for bad in [[self.points],[np.ones((4,3)),self.points],[np.zeros((3,3)),self.points],[np.full((4,3),np.nan),self.points]]:
            with self.assertRaises(ValueError):m.solve(np.array([0.,0.,.65]),np.zeros(3),np.zeros(3),33.,np.zeros(3),0.,feet,contacts,np.empty((0,2)),bad)


if __name__=='__main__':unittest.main()
