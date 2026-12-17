import unittest
from pathlib import Path
import numpy as np
import visual_control as native
from visual_runtime.wbc_source_reference import SourceStairGait,source_posture
from test_control import posture

ROOT=Path(__file__).resolve().parents[1]


class WbcSourceTests(unittest.TestCase):
    def test_case_function_outputs_match_original_with_only_rigid_visual_transform(self):
        import ast,copy
        from types import SimpleNamespace
        from scipy.spatial.transform import Rotation
        from visual_runtime.wbc_source_reference import source_components
        cls,config,_=source_components()
        path=Path(cls.plan.__code__.co_filename)
        tree=ast.parse(path.read_text());node=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='AlternatingStairs')
        context=dict(cls.plan.__globals__)
        exec(compile(ast.Module(body=[node],type_ignores=[]),str(path),'exec'),context)
        original=context['AlternatingStairs']
        for height in [.15,-.15]:
            m,q=self.model(True);s=m.state();g=SourceStairGait(s,0.,m.names);raw=np.ones(2,np.int32);load=np.ones(2)*s.mass*9.81/2
            g.update(0.,s,raw,load)
            correction=Rotation.from_euler('z',.27).as_matrix();translation=np.array([.2,-.3,0.])
            g.shift_odom(correction,translation)
            m.update(correction@np.array([0.,0.,.77])+translation,np.r_[np.cos(.27/2),0.,0.,np.sin(.27/2)],np.zeros(3),np.zeros(3),q,np.zeros(29));s=m.state()
            goal=s.feet[0]+correction@np.array([.3,0.,height]);frame=g.frame.copy();origin=g.origin.copy()
            self.assertTrue(g.begin_step(0,goal,frame,.005,s))
            np.testing.assert_array_equal(g.frame,frame);np.testing.assert_array_equal(g.origin,origin)
            oracle=original.__new__(original);oracle.__dict__=copy.deepcopy(g.engine.__dict__)
            for t in [0.,.8,1.49,1.51,1.7,1.9,2.2,2.4,2.6,3.0]:
                local=SimpleNamespace(time=t,com=g._local(s.com),vel=s.velocity@g.frame,feet=g._local(s.feet),
                    touch=raw.astype(bool),grf=np.column_stack([np.zeros((2,2)),load]))
                oracle.step(local,0);actual=g.update(.005+t,s,raw,load);expected=oracle.solver
                self.assertAlmostEqual(g.engine.clock,oracle.clock,places=12)
                np.testing.assert_allclose(actual.feet,g._world(np.array([x[0] for x in expected.feet])),atol=1e-12)
                for side in range(2):np.testing.assert_allclose(actual.rotation[side],g.frame@expected.feet[side][1],atol=1e-12)
                np.testing.assert_allclose(actual.foot_velocity,np.array([x[0] for x in expected.feet_motion])@g.frame.T,atol=1e-12)
                np.testing.assert_allclose(actual.foot_acceleration,np.array([x[1] for x in expected.feet_motion])@g.frame.T,atol=1e-12)
                np.testing.assert_allclose(actual.foot_angular_velocity,np.array([x[0] for x in expected.feet_angular_motion])@g.frame.T,atol=1e-12)
                np.testing.assert_allclose(actual.foot_angular_acceleration,np.array([x[1] for x in expected.feet_angular_motion])@g.frame.T,atol=1e-12)
            self.assertEqual(g.engine.cfg,config['alternating_stairs'])

    def test_observed_foothold_uses_case_offsets_instead_of_visual_heading(self):
        import visual_navigation as nav
        from visual_runtime.terrain_task import TerrainTaskReference
        from test_navigation import plane
        m,q=self.model(True);s=m.state();terrain=nav.NavigationMap(-1.,-1.,.04,100,100)
        terrain.update(plane(-.4,1.5,-.6,.6,spacing=.006),0.)
        task=TerrainTaskReference(.005,True,m.names)
        task.update(s,m,np.ones(2,np.int32),np.ones(2)*s.mass*9.81/2,terrain,0.,True,np.array([0.,1.]),2.,s.feet)
        self.assertTrue(task.decisions[-1]['accepted'])
        goal=task.gait._local(task.gait.pending['target'])
        self.assertAlmostEqual(goal[1],task.gait.cfg['half_width_m'],places=12)
        self.assertAlmostEqual(goal[0],task.gait.initial_forward_targets[0],places=12)
        np.testing.assert_allclose(task.gait.frame,np.eye(3),atol=1e-12)
        self.assertEqual(task.decisions[-1]['visual_goal_frame'],'fixed_original_case')

    def test_mpc_per_stage_material_matches_static_default_and_force_moments(self):
        from scipy.spatial.transform import Rotation
        m,q=self.model(True);s=m.state();n=12;dt=.06
        feet=np.tile(s.feet.reshape(-1),(n,1));contact=np.ones((n,2),np.int32)
        vertices=[m.sole_force_points(side)-s.feet[side] for side in range(2)]
        ref=np.tile(np.r_[s.com,np.zeros(3)],(n,1));minimum=np.zeros((n,2))
        def solve(points):return native.CentroidalMpc(n,dt).solve(s.com,np.zeros(3),np.zeros(3),s.mass,np.zeros(3),0.,feet,contact,
            support_vertices=points,state_reference=ref,minimum_normal_force_plan=minimum)
        old=solve(vertices);same=solve(vertices*n)
        self.assertTrue(old.qp.valid,old.qp.status);self.assertTrue(same.qp.valid,same.qp.status)
        np.testing.assert_allclose(old.forces,same.forces,atol=1e-10)
        changing=[v@Rotation.from_euler('z',.03*k).as_matrix().T for k in range(n) for v in vertices]
        out=solve(changing);self.assertTrue(out.qp.valid,out.qp.status)
        for k in range(n):
            for side in range(2):
                forces=out.contact_point_forces[k,12*side:12*side+12].reshape(4,3)
                expected=np.cross(changing[2*k+side],forces).sum(axis=0)
                np.testing.assert_allclose(out.contact_moments[k,3*side:3*side+3],expected,atol=1e-9)
            if k<n-1:
                rate=(np.cross(feet[k].reshape(2,3)-s.com,out.forces[k].reshape(2,3))+out.contact_moments[k].reshape(2,3)).sum(axis=0)/s.mass
                np.testing.assert_allclose(out.momentum[k+1]-out.momentum[k],dt*rate,atol=1e-8)

    def test_recorded_landing_prediction_keeps_current_patch_and_rejects_late_drift(self):
        import json
        from types import SimpleNamespace
        from visual_runtime.wbc_source_reference import source_contact_horizon
        f=json.loads((ROOT/'tests/data/stair_mpc_landing_failure_v4.json').read_text());i=f['mpc_input'];c=f['sensor_context']
        m=native.RigidModel(str(ROOT/'assets/generated/g1_cad_dynamics.xml'))
        m.update(np.array(c['estimate_position']),np.array(c['estimate_quaternion_wxyz']),np.zeros(3),np.zeros(3),np.array(c['joint_position']),np.array(c['joint_velocity']))
        origins=np.array(i['foot_positions'][0]).reshape(2,3);relative=[np.array(x) for x in i['support_vertices']]
        contacts=np.array(i['contacts'][0],np.int32);material=np.array([origins[s]+relative[s] for s in range(2)])
        gait=SimpleNamespace(pending={'side':0,'end':0.,'target':np.array(f['landing_target'])},engine=SimpleNamespace(clock=1.),frame=np.array(f['landing_rotation']))
        future=source_contact_horizon(gait,m.state(),m,contacts,origins,material)
        np.testing.assert_array_equal(future['contacts'][0],contacts)
        np.testing.assert_array_equal(future['foot_positions'][0],np.array(i['foot_positions'][0]))
        for side in range(2):np.testing.assert_allclose(future['support_vertices'][side],relative[side],atol=1e-15)
        self.assertFalse(future['tentative_contact'][0].any());self.assertTrue(future['tentative_contact'][2:,0].all())
        minimum=np.array(i['minimum_normal_force_plan']);minimum[future['tentative_contact']]=0.
        def solve(feet,contact,ground,vertices,min_force):return native.CentroidalMpc(12,.06).solve(np.array(i['position']),np.array(i['velocity']),np.array(i['momentum_per_mass']),i['mass'],np.array(i['velocity_reference']),i['ground_height'],np.array(feet),np.array(contact,np.int32),np.array(ground),vertices,np.array(i['state_reference']),min_force)
        old=solve(i['foot_positions'],i['contacts'],i['ground_height_plan'],relative,np.array(i['minimum_normal_force_plan']))
        self.assertFalse(old.qp.valid)
        predicted=solve(future['foot_positions'],future['contacts'],future['ground_plan'],future['support_vertices'],minimum)
        # This measured state is already drifting too fast. A prospective
        # landing is not permission to accept an infeasible current state.
        self.assertFalse(predicted.qp.valid)
        # Separate the geometry/API check from the real failed episode. This
        # synthetic lower velocity is NEVER sent to the running controller.
        slower=native.CentroidalMpc(12,.06).solve(np.array(i['position']),.5*np.array(i['velocity']),
            np.array(i['momentum_per_mass']),i['mass'],np.array(i['velocity_reference']),i['ground_height'],
            future['foot_positions'],future['contacts'],future['ground_plan'],future['support_vertices'],
            np.array(i['state_reference']),minimum)
        self.assertTrue(slower.qp.valid,slower.qp.status)

    def test_source_footprint_covers_asymmetric_toe_and_grid_uncertainty(self):
        import visual_navigation as nav
        from test_navigation import plane
        from visual_runtime.terrain_task import source_footprint
        m,q=self.model(True);state=m.state();desired=np.array([.62,.1,0.]);edge=.72
        terrain=nav.NavigationMap(-1.,-1.,.04,100,100)
        terrain.update(np.r_[plane(-.4,edge,-.5,.5,spacing=.006),plane(edge,1.2,-.5,.5,z=.15,spacing=.006)],0.)
        old=terrain.foothold(desired,0.,length=.19,width=.11,height_tolerance=.18)
        self.assertTrue(old.valid)
        offset,length,width=source_footprint(m,state,0,np.eye(3))
        points=(m.sole_candidates(0)-state.feet[0])@state.foot_rotation[0]
        self.assertGreater(points[:,0].max(),.19/2)  # Old centred patch misses the toe by 1cm.
        safe=terrain.foothold(desired+offset,0.,length=length,width=width,height_tolerance=.18)
        self.assertTrue(safe.valid)
        old_margin=edge-old.position[0]-points[:,0].max()
        safe_margin=edge-(safe.position[0]-offset[0]+points[:,0].max())
        self.assertGreaterEqual(safe_margin,old_margin+offset[0]-1e-12)
        self.assertGreater(safe_margin,.02)
        self.assertLessEqual(points[:,0].max()+.02,offset[0]+length/2+1e-12)
        self.assertGreaterEqual(points[:,0].min()-.02,offset[0]-length/2-1e-12)

    def test_actual_upper_arm_contacts_have_own_cad_separation_rows(self):
        import json
        import mujoco as mj
        fixture=json.loads((ROOT/'tests/data/wbc_upper_arm_contact_v1.json').read_text())
        model=mj.MjModel.from_xml_path(str(ROOT/'assets/generated/g1_cad_dynamics.xml'))
        private=mj.MjData(model);native_model=native.RigidModel(str(ROOT/'assets/generated/g1_cad_dynamics.xml'))
        for record in fixture['records']:
            q=np.asarray(record['joint_position']);dq=np.asarray(record['joint_velocity'])
            native_model.update(np.zeros(3),np.array([1.,0,0,0]),np.zeros(3),np.zeros(3),q,dq)
            private.qpos[:]=0.;private.qpos[3]=1.;private.qvel[:]=0.
            for i,name in enumerate(native_model.names):
                j=model.joint(name).id;private.qpos[model.jnt_qposadr[j]]=q[i];private.qvel[model.jnt_dofadr[j]]=dq[i]
            mj.mj_forward(model,private)
            arm=model.body(record['side']+'_shoulder_yaw_link').id;torso=model.body('torso_link').id
            pairs=[]
            for ga in np.flatnonzero((model.geom_bodyid==arm)&(model.geom_group==0)):
                for gb in np.flatnonzero((model.geom_bodyid==torso)&(model.geom_group==0)):
                    points=np.zeros(6);distance=mj.mj_geomDistance(model,private,int(ga),int(gb),5.,points)
                    pairs.append((distance,ga,gb,points))
            distance,ga,gb,points=min(pairs,key=lambda x:x[0]);pa,pb=points[:3],points[3:]
            direction=pb-pa;direction/=np.linalg.norm(direction)
            if distance<0:direction=-direction
            ja=np.zeros((3,model.nv));jb=np.zeros_like(ja)
            mj.mj_jac(model,private,ja,None,pa,arm);mj.mj_jac(model,private,jb,None,pb,torso)
            expected=direction@(jb-ja);rows=native_model.self_separation(broad_phase=False)
            matches=(np.abs(rows[:,-1]-distance)<1e-7)&(np.linalg.norm(rows[:,:model.nv]-expected,axis=1)<1e-6)
            self.assertLess(distance,.015)
            self.assertTrue(matches.any(),record['side']+' upper-arm/torso missing from WBC separation constraints')

    def model(self,source=False):
        m=native.RigidModel(str(ROOT/'assets/generated/g1_cad_dynamics.xml'))
        q=source_posture(m.names) if source else posture(m.names)
        m.update(np.array([0.,0.,.77]),np.array([1.,0,0,0]),np.zeros(3),np.zeros(3),q,np.zeros(29))
        return m,q

    def test_angular_feedforward_enters_constrained_inverse_dynamics(self):
        m,q=self.model();s=m.state();z=np.zeros(3);feet=np.zeros((2,3))
        args=(s.com,z,z,s.torso,s.feet,feet,feet,s.foot_rotation,np.array([1,0],np.int32),np.tile([0.,0.,1.],(2,1)),.5)
        def solve(**kw):return native.WholeBodyController(m,q,.005,m.motor_limits()).solve(*args,**kw)
        old=solve();identity=solve(foot_angular_velocity=feet,foot_angular_acceleration=feet,posture_reference=q)
        self.assertTrue(old.qp.valid,old.qp.status);self.assertTrue(identity.qp.valid,identity.qp.status)
        np.testing.assert_allclose(identity.torque,old.torque,atol=1e-12,rtol=1e-12)
        omega=feet.copy();omega[1,1]=.4;alpha=feet.copy();alpha[1,1]=.7
        out=solve(foot_angular_velocity=omega,foot_angular_acceleration=alpha)
        self.assertTrue(out.qp.valid,out.qp.status);self.assertLess(out.dynamics_residual,1e-5)
        self.assertGreater(np.linalg.norm(out.torque-old.torque),.01)
        J=m.jacobian(m.foot(1),s.feet[1],True)
        self.assertGreater((J@out.acceleration)[1],(J@old.acceleration)[1])
        for kw in [{'foot_angular_velocity':np.zeros((3,3))},{'foot_angular_acceleration':np.full((2,3),np.nan)},
                   {'posture_reference':np.zeros(28)},{'posture_reference':m.limits()[:,1]+.01}]:
            with self.assertRaises(ValueError):solve(**kw)

    def test_source_observed_goal_requires_load_and_keeps_frame_covariance(self):
        m,q=self.model(True);s=m.state();load=np.ones(2)*s.mass*9.81/2
        g=SourceStairGait(s,0.,m.names)
        self.assertFalse(g.begin_step(0,s.feet[0]+[.3,0,.15],np.eye(3),0.,s))
        ref=g.update(0.,s,np.ones(2,np.int32),load)
        self.assertTrue(ref.ready);self.assertEqual(g.preview_com(0.,s).shape,(12,6))
        self.assertTrue(g.begin_step(0,s.feet[0]+[.3,0,.15],np.eye(3),.005,s))
        self.assertEqual(g.preview_com(.005,s).shape,(12,6))
        ref=g.update(.005,s,np.ones(2,np.int32),load)
        self.assertEqual(ref.phase,'SHIFT')
        self.assertFalse(g.begin_step(1,s.feet[1],np.eye(3),.005,s))
        R=np.array([[0.,-1.,0.],[1.,0.,0.],[0.,0.,1.]]);t=np.array([.2,-.4,0.])
        before=g.preview_com(.005,s)
        target=g.pending['target'].copy()
        g.shift_odom(R,t);after=g.preview_com(.005,s)
        np.testing.assert_allclose(g.pending['target'],R@target+t,atol=1e-12)
        np.testing.assert_allclose(after[:,:3],before[:,:3]@R.T+t,atol=1e-12)
        np.testing.assert_allclose(after[:,3:],before[:,3:]@R.T,atol=1e-12)
        for forbidden in ['model','data','scene','robot','sim','controller','gate']:
            self.assertFalse(hasattr(g,forbidden))

    def test_source_descent_position_and_angle_have_consistent_derivatives(self):
        m,q=self.model(True);s=m.state();load=np.ones(2)*s.mass*9.81/2
        g=SourceStairGait(s,0.,m.names);g.update(0.,s,np.ones(2,np.int32),load)
        self.assertTrue(g.begin_step(0,s.feet[0]+[.3,0,-.15],np.eye(3),.005,s))
        g.update(.005,s,np.ones(2,np.int32),load)
        center=.005+g.pending['start']+.25;eps=1e-5
        a=g.update(center-eps,s,np.ones(2,np.int32),load)
        b=g.update(center,s,np.ones(2,np.int32),load)
        c=g.update(center+eps,s,np.ones(2,np.int32),load)
        np.testing.assert_allclose((c.feet-a.feet)/(2*eps),b.foot_velocity,atol=1e-6)
        np.testing.assert_allclose((c.foot_velocity-a.foot_velocity)/(2*eps),b.foot_acceleration,atol=1e-5)
        pitch=lambda r:np.arctan2(r.rotation[0][0,2],r.rotation[0][0,0])
        self.assertAlmostEqual((pitch(c)-pitch(a))/(2*eps),b.foot_angular_velocity[0,1],delta=1e-6)
        np.testing.assert_allclose((c.foot_angular_velocity-a.foot_angular_velocity)/(2*eps),b.foot_angular_acceleration,atol=1e-5)
