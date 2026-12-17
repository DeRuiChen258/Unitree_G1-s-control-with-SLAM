"""One observed-state controller and torque owner for FastWalk and depth Hiking.

Only the two read-only reference engines have separate policy histories. They
cannot observe a simulator, reset physics, estimate state or send commands.
"""
import hashlib
import numpy as np
from scipy.spatial.transform import Rotation
import visual_behavior as behavior
import visual_control as native
from .controller import StandingController
from .fast_policy import FastWbcAdapter
from .hiking_policy import HikingWbc,goal_speed_scale
from .references import FastReferenceEngine,HikingReferenceEngine
from .capture_reference import CaptureStepReference
from .observation_pose import ObservationPose,missing_support_requires_observation,observation_pitch_offset
from .edge_clearance import observed_edge_clearance
from .terrain_task import TerrainTaskReference,stationary_transfer_ready,measured_observation_margin
from .fast_policy import solve_centroidal_with_retry


def blend_references(fast,hiking,alpha,measured):
    """Blend the PD torques, including unequal gains, in model joint order."""
    if not np.isfinite(alpha) or not 0<=alpha<=1:raise ValueError('Reference blend weight')
    kp=alpha*fast.kp+(1-alpha)*hiking.kp;kd=alpha*fast.kd+(1-alpha)*hiking.kd
    numerator=alpha*fast.kp*fast.position+(1-alpha)*hiking.kp*hiking.position
    position=np.divide(numerator,kp,out=np.array(measured,dtype=float,copy=True),where=kp>0)
    return position,kp,kd


class VisualActionFusion(HikingWbc):
    def __init__(self,joint_names,effort_limits,dt,fast_speed=1.1,hiking_speed=.25,experimental_braking=False,observe_terrain=False,observation_probe=False,observation_task_space=False,cautious_terrain=False):
        # Call the shared base exactly once. Do not construct legacy controllers.
        StandingController.__init__(self,joint_names,effort_limits,dt)
        self.contact_hold_seconds=0.;self.use_mapped_contact_support=False
        self.fast_engine=FastReferenceEngine(self.model.names);self.hiking_engine=HikingReferenceEngine(self.model.names)
        self.selector=behavior.VisualMotionSelector(fast_speed,hiking_speed,.4,.35)
        self.position_limits=self.model.limits();self.model_to_actor=np.arange(29)
        self.joint_target=self.hiking_engine.nominal_position_model.copy()
        self._initialize_wbc(preserve_gate=True)
        # Start from the nearest validated Hiking transfer profile (v16), with
        # the later exact CoM bias fix retained. Experimental v28 did not pass.
        self.policy_torque_weight=100.;self.horizontal_com_weight=25.;self.vertical_com_weight=25.
        self.centroidal_moment_weight=0.;self.upright_weight=0.;self.hard_contact_translation=False
        self.fast_command=0.;self.hiking_command=0.;self.command=0.;self.target_speed=hiking_speed
        self.kp=self.fast_engine.kp_model.copy();self.kd=self.fast_engine.kd_model.copy()
        self.joint_target=self.fast_engine.nominal_position_model.copy();self.period=self.fast_engine.period
        self.last_policy=-1.;self.policy_dt=.02;self.selection=None;self.alpha=1.;self.control_family='fast'
        self.touchdowns=0;self.previous_contact=np.zeros(2,bool);self.last_ground_height=None;self.last_ground_time=-1.
        self.last_navigation=-1.;self.navigation_direction=None;self.navigation_valid=False;self.goal_memory=None;self.goal_distance=None
        self.yaw_command=0.;self.smoothed_yaw=0.;self.corridor_diagnostic={};self.last_goal_heading=None;self.arrival_since=None;self.task_complete=False
        self.last_reference=None;self.previous_alpha=1.;self.previous_family='fast'
        self.governor_active=False
        self.balance_authority=0.;self.ever_fast=False
        self.experimental_braking=bool(experimental_braking)
        self.observe_terrain=bool(observe_terrain);self.waist_pitch=self.model.names.index('waist_pitch_joint')
        self.observation_pose=ObservationPose(self.hiking_engine.nominal_position_model[self.waist_pitch],-.35)
        self.observation_candidate={}
        self.observation_probe=bool(observation_probe);self.observation_ready_since=None
        self.observation_feedforward_weight=0.
        self.observation_anchor_ready=False
        self.observation_task_space=bool(observation_task_space)
        self.observation_joint_anchor=None
        self.cautious_terrain=bool(cautious_terrain);self.terrain_task=TerrainTaskReference(self.dt)
        self.terrain_transfer_since=None;self.cautious_wait=False
        if self.cautious_terrain:self.alpha=0.
        self.observation_anchor_contact=np.zeros(2,np.int32)
        self.capture_reference=CaptureStepReference(dt)
        self.reference_governor=native.JointReferenceGovernor(self.position_limits[:,0],self.position_limits[:,1],np.full(29,6.),dt)

    @property
    def depth_timestamp(self):return self.hiking_engine.depth_timestamp

    @property
    def depth_valid_fraction(self):return self.hiking_engine.depth_valid_fraction

    def consume_depth(self,depth,timestamp,sequence):self.hiking_engine.consume_depth(depth,timestamp,sequence)

    def body_half_width(self,state,forward):
        lateral=np.array([-forward[1],forward[0],0.]);width=.0
        for model in [self.model,self.reference_model]:
            if model is self.reference_model:
                estimate=self.estimator.state()
                model.update(estimate.position,estimate.quaternion_wxyz,np.zeros(3),np.zeros(3),self.joint_target,np.zeros(29))
            for box in model.self_geometry_boxes():
                width=max(width,abs(lateral@(box[:3]-state.com))+np.abs(box[3:12].reshape(3,3).T@lateral)@box[12:15])
        return float(width+.03)

    def visual_guards(self,state,now):
        forward=self.model.rotation(self.model.body_id('pelvis'))[:2,0].copy();forward/=np.linalg.norm(forward)
        width=self.body_half_width(state,forward)
        if getattr(self,'prefer_map_route',False):
            self.navigation_radius=width+.07
            self.navigation_fallback_radius=max(.27,width-.02)
            self.goal_memory_max_age=15.
            if self.last_goal_heading is None:
                self.last_goal_heading=forward.copy()
        self.navigate(state,now)
        if (getattr(self,'prefer_map_route',False) and self.cautious_terrain
                and self.navigation_valid and self.navigation_direction is not None):
            from .route_bearing import step_tangent
            self.navigation_direction=step_tangent(forward,self.navigation_direction)
        support=self.measured_support.astype(bool)
        if support.any():
            self.last_ground_height=float(self.support_points_world[support,2].mean());self.last_ground_time=now
        fresh=bool(self.navigation_map is not None and self.tracking_valid and 0<=now-self.vision_timestamp<=.3)
        flat=False;self.flat_diagnostic={'reason':'fresh_visual_support_unavailable'}
        if fresh and self.last_ground_height is not None and now-self.last_ground_time<=.12:
            corridor=self.navigation_map.flat_corridor(state.com,forward,now,self.last_ground_height,width,.3,2.6,.5)
            flat=bool(corridor.valid)
            self.flat_diagnostic={'reason':corridor.reason,'checked_cells':corridor.checked_cells,
                'blocked_point':corridor.blocked_point.tolist(),'body_half_width_m':width,'near_m':.3,'far_m':2.6}
        if self.cautious_terrain:flat=False
        if getattr(self,'prefer_map_route',False):
            from .route_bearing import straight_route
            route_ready=self.navigation_valid and straight_route(
                getattr(self,'route_points',None),state.com,forward,2.6)
            self.flat_diagnostic['straight_route_through_horizon']=bool(route_ready)
            flat=flat and route_ready and getattr(self,'guide_memory',None) is None
        if flat and self.goal_distance is None and not getattr(self,'prefer_map_route',False):
            # A fully observed straight corridor is itself an exploration
            # subgoal. Grid-path quantization must not invent a required turn.
            self.navigation_direction=forward.copy();self.navigation_valid=True;self.yaw_command=0.
        terrain=bool(fresh and self.hiking_engine.depth_ready(now) and self.support_corridor(state,now,forward))
        if terrain:
            # Cover the full body corridor between legacy foot-support rays.
            # Unknown cells are refused; only actual visual surface cells count.
            lateral=np.array([-forward[1],forward[0]])
            lookahead=float(np.clip(.45+np.linalg.norm(state.velocity[:2])**2/1.2+.12*np.linalg.norm(state.velocity[:2]),.5,1.1))
            body_top=max(b[2]+np.abs(b[3:12].reshape(3,3)[2])@b[12:15] for b in self.model.self_geometry_boxes())+.04
            levels=np.full(len(np.arange(-width,width+.02,.04)),self.last_ground_height)
            edge_checks=[]
            max_age=1.5 if getattr(self,'prefer_map_route',False) else .5
            for distance in np.arange(.3,lookahead+.02,.04):
                if self.goal_distance is not None and distance>max(.35,self.goal_distance-.45):break
                for i,side in enumerate(np.arange(-width,width+.02,.04)):
                    xy=state.com[:2]+distance*forward+side*lateral;s=self.navigation_map.surface(*map(float,xy),now)
                    if not s.valid or s.age>max_age or s.roughness>.24 or abs(s.height-levels[i])>.23:
                        edge=observed_edge_clearance(self.navigation_map,self.free_space,xy,forward,body_top,now) if self.observe_terrain and not s.valid else None
                        if edge is not None and edge['pass']:
                            edge_checks.append({'position':xy.tolist(),**edge});continue
                        terrain=False;self.corridor_diagnostic={'reason':'unknown_or_obstructed_full_body_terrain','position':xy.tolist(),
                            'valid':bool(s.valid),'age_s':float(s.age),'roughness_m':float(s.roughness),
                            'height_m':float(s.height) if s.valid else None,'previous_level_m':float(levels[i]),'observed_edge_check':edge};break
                    levels[i]=s.height
                if not terrain:break
            if terrain and edge_checks:self.corridor_diagnostic={'reason':'observed_step_edges_with_camera_clearance','edges':edge_checks}
        # After stationary observation has been exhausted, search adjacent
        # route segments. Keep the original forward gate for fast walking.
        if (not terrain and not flat and fresh and self.hiking_engine.depth_ready(now)
                and getattr(self,'prefer_map_route',False) and self.cautious_terrain
                and self.navigation_valid and self.navigation_direction is not None
                and self.observation_pose.attempts>=2 and self.observation_pose.completed_successfully
                and not self.observation_pose.active and self.terrain_task.phase=='READY'
                and support.all() and np.all(self.current_loads>.08*state.mass*9.81)
                and np.linalg.norm(state.velocity[:2])<.05
                and missing_support_requires_observation(self.corridor_diagnostic)):
            from .route_bearing import observed_turn
            option=observed_turn(self.navigation_map,state.com,forward,self.navigation_direction,now,
                                 self.last_ground_height,lambda d:self.body_half_width(state,d))
            if option is not None:
                tangent,diagnostic=option
                if self.support_corridor(state,now,tangent):
                    self.navigation_direction=tangent
                    self.yaw_command=float(np.clip(1.2*np.deg2rad(diagnostic['yaw_offset_deg']),-.6,.6))
                    self.corridor_diagnostic={'reason':'observed_flat_detour',**diagnostic}
                    terrain=True
        direction=self.navigation_direction if self.navigation_valid and self.navigation_direction is not None else forward
        heading=float(np.arctan2(forward[0]*direction[1]-forward[1]*direction[0],forward@direction))
        f=behavior.MotionFeedback();f.now=now;f.vision_age=max(0.,now-self.vision_timestamp);f.tracking=fresh
        f.flat_clear=flat and not self.observation_pose.active;f.terrain_clear=terrain and self.navigation_valid and not self.observation_pose.active;f.depth_ready=self.hiking_engine.depth_ready(now)
        f.speed=float(np.linalg.norm(state.velocity[:2]));f.heading_error=heading
        f.tilt=float(np.arccos(np.clip(self.model.rotation(self.model.body_id('pelvis'))[2,2],-1,1)))
        f.goal_distance=self.goal_distance if self.goal_distance is not None else 1e9
        f.double_support=bool(support.all() and np.all(self.current_loads>.08*state.mass*9.81))
        return self.selector.update(f)

    def planned_contacts(self,position,q,dq,state,contacts,loads,now):
        if self.observation_pose.active or self.cautious_wait:return contacts*(loads>.08*state.mass*9.81)
        if self.control_family in ['fast','braking']:return FastWbcAdapter.planned_contacts(self,position,q,dq,state,contacts,loads,now)
        return HikingWbc.planned_contacts(self,position,q,dq,state,contacts,loads,now)

    def centroidal_reference(self,state,contacts,now):
        if self.control_family in ['fast','braking']:
            acceleration,info=FastWbcAdapter.centroidal_reference(self,state,contacts,now)
            if self.control_family=='braking' and info.get('mpc_active'):
                rate=np.cross(self.centroidal_foot_positions-state.com,self.centroidal.forces[0].reshape(2,3)).sum(0)/state.mass
                info['mpc_angular_momentum_rate_reference']=rate.tolist()
            return acceleration,info
        return HikingWbc.centroidal_reference(self,state,contacts,now)

    def observation_reference(self,position,q,dq,state,contacts,loads,now):
        """Reuse the same native WBC for explicit torso/pelvis tasks."""
        if not hasattr(self,'policy_wbc'):self.policy_wbc=native.WholeBodyController(self.model,self.nominal,self.dt,self.limits)
        planned=contacts*(loads>.08*state.mass*9.81)
        new_support=not self.observation_anchor_contact.all() and np.any(planned>self.observation_anchor_contact)
        if not self.observation_anchor_ready or new_support:
            self.observation_anchor_contact=planned.copy()
            self.foot_reference=state.feet.copy();self.foot_rotation=[R.copy() for R in state.foot_rotation]
            self.com_reference=state.com.copy();self.torso_reference=state.torso.copy()
            R=self.model.rotation(self.model.body_id('pelvis'))
            self.pelvis_reference=Rotation.from_euler('z',np.arctan2(R[1,0],R[0,0])).as_matrix()
            self.centroidal=None;self.observation_anchor_ready=True
        acceleration,mpc_info=HikingWbc.centroidal_reference(self,state,planned,now)
        self.torso_target=self.torso_reference@Rotation.from_euler('y',self.observation_pose.pitch-self.observation_pose.neutral).as_matrix()
        zeros=np.zeros((2,3))
        out=self.policy_wbc.solve(self.com_reference,np.zeros(3),acceleration,self.torso_target,self.foot_reference,
            zeros,zeros,self.foot_rotation,planned,np.tile([0.,0.,1.],(2,1)),.5,pelvis_reference=self.pelvis_reference,
            joint_position_reserve=.04 if self.cautious_terrain else 0.,joint_barrier_gain=12. if self.cautious_terrain else 0.,
            material_contact_kinematics=self.cautious_terrain,knee_position_reserve=.25 if self.cautious_terrain else 0.)
        if not out.qp.valid:
            self.failure={'timestamp':now,'component':'observation_task_wbc','status':out.qp.status,'violation':out.qp.violation,
                'q':q.tolist(),'dq':dq.tolist(),'contacts':planned.tolist(),'com_reference':self.com_reference.tolist(),
                'foot_reference':self.foot_reference.tolist(),'torso_reference':self.torso_target.tolist(),'pelvis_reference':self.pelvis_reference.tolist()}
            raise RuntimeError('Observation task WBC failed: '+out.qp.status)
        excess=float(np.maximum(self.limits[:,0]-out.torque,out.torque-self.limits[:,1]).max())
        if excess>1e-5:raise RuntimeError('Observation WBC torque constraint exceeds numerical roundoff')
        torque=np.clip(out.torque,self.limits[:,0],self.limits[:,1])
        points=out.force_positions
        extra={'selected_reference':'observation_task_space','source':'OBSERVATION_TASK_MPC_WBC',
            'wbc_status':out.qp.status,'wbc_wall_ms':out.qp.wall_ms,'wbc_constraint_violation':out.qp.violation,
            'wbc_objective':out.qp.objective,'wbc_iterations':out.qp.iterations,'floating_dynamics_residual':out.dynamics_residual,
            'force_reference':out.forces.tolist(),'force_contact_points_world':points.tolist(),
            'contact_kinematic_rank':out.contact_kinematic_rank.tolist(),
            'force_geometry':'Own CAD lowest sole candidates; repeated force components share the same physical point',
            'knee_position_reserve_rad':.25 if self.cautious_terrain else 0.,
            'model_acceleration':out.acceleration.tolist(),'planned_contact':planned.tolist(),'joint_reference':None,
            'actuator_mode':'torque','command_position':None,'torque':torque.tolist(),'gate_roundoff_clip_max':max(0.,excess),
            'reference_torque_feedforward':np.zeros(29).tolist(),'gravity_compensation':'native floating dynamics bias',
            'observation_torso_reference':self.torso_target.tolist(),'observation_pelvis_reference':self.pelvis_reference.tolist()}
        extra.update(mpc_info);return torque,extra

    def terrain_task_reference(self,position,q,dq,state,raw,loads,now):
        if not hasattr(self,'policy_wbc'):self.policy_wbc=native.WholeBodyController(self.model,self.nominal,self.dt,self.limits)
        estimate=self.estimator.state()
        self.reference_model.update(estimate.position,estimate.quaternion_wxyz,np.zeros(3),np.zeros(3),position,np.zeros(29))
        initializing=self.terrain_task.gait is None
        ref,diagnostic=self.terrain_task.update(state,self.model,raw,loads,self.navigation_map,now,
            self.selection.state=='HIKING',self.navigation_direction,self.goal_distance,self.reference_model.state().feet)
        if ref is None:
            # Use the verified balancing task while acquiring a genuinely flat
            # double support, with no torso scan until that gate is satisfied.
            return self.observation_reference(position,q,dq,state,raw,loads,now)
        if initializing:self.centroidal=None
        source_tasks=bool(getattr(self.terrain_task,'whole_body_source',False))
        rotations=ref.rotation if source_tasks else self.terrain_task.swing_reference.update(self.model,state,ref,ref.rotation,now,self.plan_trace)
        contacts=np.asarray(diagnostic.pop('planned_contacts'),np.int32)
        ground=float(np.mean(self.support_points_world[contacts.astype(bool),2])) if contacts.any() else float(self.support_points_world[:,2].mean())
        feet=np.tile(self.support_points_world.reshape(-1),(12,1));schedule=np.tile(contacts,(12,1))
        velocity=ref.com_velocity.copy()
        state_reference=self.terrain_task.gait.preview_com(now,state,12,.06)
        heights=self.support_points_world[contacts.astype(bool),2]
        ground_plan=np.tile([float(heights.min()),float(heights.max())],(12,1)) if len(heights) else np.empty((0,2))
        material=np.array([self.model.sole_force_points(side) for side in range(2)])
        # A desired preload on a CURRENT measured support is a force-control
        # target, not evidence of contact. An air foot always has zero floor.
        minimum_force=schedule.astype(float)*(.08*state.mass*9.81)
        if ref.phase=='SHIFT' and ref.swing_side in [0,1]:
            minimum_force[:,ref.swing_side]=schedule[:,ref.swing_side]*(.02*state.mass*9.81)
        support_sets=[material[side]-self.support_points_world[side] for side in range(2)]
        tentative=np.zeros_like(schedule,dtype=bool)
        if source_tasks:
            from .wbc_source_reference import source_contact_horizon
            forecast=source_contact_horizon(self.terrain_task.gait,state,self.model,contacts,self.support_points_world,material)
            feet=forecast['foot_positions'];schedule=forecast['contacts'];ground_plan=forecast['ground_plan'];support_sets=forecast['support_vertices']
            tentative=forecast['tentative_contact'];minimum_force[tentative]=0.
        support_faces=[native.support_polygon_from_points(material[side]-self.support_points_world[side]) for side in range(2)]
        changed=self.centroidal is None or getattr(self,"centroidal_model",None)!="finite_material" or not np.array_equal(contacts,self.centroidal_contact)
        changed=changed or not hasattr(self,'terrain_mpc_minimum_force') or not np.array_equal(minimum_force,self.terrain_mpc_minimum_force)
        if hasattr(self,'terrain_mpc_material') and contacts.any():
            changed=changed or np.max(np.linalg.norm(material[contacts.astype(bool)]-self.terrain_mpc_material[contacts.astype(bool)],axis=2))>.003
        if changed or now-self.last_centroidal>=.04-1e-9:
            momentum=self.model.angular_momentum()/state.mass
            result,attempts=solve_centroidal_with_retry(self.dynamic_mpc,state.com,state.velocity,
                momentum,state.mass,velocity,ground,feet,schedule,ground_plan,support_sets,state_reference,minimum_force)
            if not result.qp.valid:
                self.failure={'timestamp':now,'component':'terrain_task_mpc','status':result.qp.status,
                    'com':state.com.tolist(),'velocity':state.velocity.tolist(),'contacts':contacts.tolist(),'phase':ref.phase,'solver_attempts':attempts,
                    'mpc_input':{'position':state.com.tolist(),'velocity':state.velocity.tolist(),'momentum_per_mass':momentum.tolist(),
                        'mass':state.mass,'velocity_reference':velocity.tolist(),'ground_height':ground,'foot_positions':feet.tolist(),
                        'contacts':schedule.tolist(),'ground_height_plan':ground_plan.tolist(),
                        'support_vertices':[vertices.tolist() for vertices in support_sets],'state_reference':state_reference.tolist(),
                        'minimum_normal_force_plan':minimum_force.tolist()},
                    'sensor_context':{'estimate_position':estimate.position.tolist(),'estimate_quaternion_wxyz':estimate.quaternion_wxyz.tolist(),
                        'joint_position':q.tolist(),'joint_velocity':dq.tolist(),'raw_contact':raw.tolist(),'loads_N':loads.tolist()}}
                raise RuntimeError('Terrain task MPC failed: '+result.qp.status)
            self.centroidal=result;self.last_centroidal=now;self.centroidal_contact=contacts.copy();self.mpc_solver_attempts=attempts;self.terrain_mpc_material=material.copy();self.centroidal_model="finite_material"
            self.terrain_mpc_position0=state.com.copy();self.terrain_mpc_velocity0=state.velocity.copy()
            self.terrain_mpc_force_origins=self.support_points_world.copy()
            self.terrain_mpc_minimum_force=minimum_force.copy()
            self.plan_trace.append({'timestamp':now,'component':'centroidal_mpc','model':'finite_CAD_material_pressure',
                'phase':ref.phase,'state_reference':state_reference.tolist(),'contact_plan':schedule.tolist(),
                'foot_plan':feet.tolist(),'ground_height_plan':ground_plan.tolist(),'minimum_normal_force_plan_N':minimum_force.tolist(),
                'material_vertices_relative':[vertices.tolist() for vertices in support_sets],'tentative_future_contacts':tentative.tolist(),
                'position':result.position.tolist(),'velocity':result.velocity.tolist(),'momentum_per_mass':result.momentum.tolist(),
                'forces_N':result.forces.tolist(),'raw_solver_forces_N':result.raw_solver_forces.tolist(),
                'inactive_force_roundoff_N':result.inactive_force_roundoff_N,'realized_constraint_violation':result.realized_constraint_violation,
                'material_point_forces_N':result.contact_point_forces.tolist(),'solver_attempts':attempts})
        elapsed=now-self.last_centroidal
        if not 0<=elapsed<=.06:raise RuntimeError('Expired terrain MPC prediction segment')
        acceleration=self.centroidal.next_acceleration
        mpc_com=self.terrain_mpc_position0+elapsed*self.terrain_mpc_velocity0+.5*elapsed**2*acceleration
        mpc_velocity=self.terrain_mpc_velocity0+elapsed*acceleration
        momentum_rate=(np.cross(self.terrain_mpc_force_origins-state.com,self.centroidal.forces[0].reshape(2,3))
            +self.centroidal.contact_moments[0].reshape(2,3)).sum(0)/state.mass
        direction=self.navigation_direction if self.navigation_direction is not None else self.model.rotation(self.model.body_id('pelvis'))[:2,0]
        torso=self.terrain_task.gait.frame.copy() if source_tasks else Rotation.from_euler('z',np.arctan2(direction[1],direction[0])).as_matrix()
        pelvis_target=torso.copy();source_kwargs={}
        if source_tasks:
            torso=torso@Rotation.from_euler('y',self.terrain_task.gait.cfg['torso_pitch_rad']).as_matrix()
            source_kwargs={'foot_angular_velocity':ref.foot_angular_velocity,'foot_angular_acceleration':ref.foot_angular_acceleration,
                'posture_reference':ref.posture_reference}
        out=self.policy_wbc.solve(mpc_com,mpc_velocity,acceleration,torso,
            ref.feet,ref.foot_velocity,ref.foot_acceleration,rotations,contacts,np.tile([0.,0.,1.],(2,1)),.5,pelvis_reference=pelvis_target,
            joint_position_reserve=.04,joint_barrier_gain=12.,material_contact_kinematics=True,
            contact_force_reference=self.centroidal.forces[0].reshape(2,3),contact_force_weight=10.,knee_position_reserve=.25,**source_kwargs)
        if not out.qp.valid:
            self.failure={'timestamp':now,'component':'terrain_task_wbc','status':out.qp.status,'violation':out.qp.violation,
                'q':q.tolist(),'dq':dq.tolist(),'contacts':contacts.tolist(),'phase':ref.phase,'com_reference':ref.com.tolist(),'foot_reference':ref.feet.tolist(),
                'model_input':{'position':estimate.position.tolist(),'quaternion_wxyz':estimate.quaternion_wxyz.tolist(),
                    'velocity':estimate.velocity.tolist(),'angular_velocity_body':self.model.generalized_velocity()[3:6].tolist(),
                    'joint_position':q.tolist(),'joint_velocity':dq.tolist(),'nominal':self.nominal.tolist(),'actuator_limits':self.limits.tolist()},
                'wbc_input':{'com':mpc_com.tolist(),'com_velocity':mpc_velocity.tolist(),'com_acceleration':acceleration.tolist(),
                    'torso':torso.tolist(),'pelvis_reference':pelvis_target.tolist(),'foot_position':ref.feet.tolist(),
                    'foot_velocity':ref.foot_velocity.tolist(),'foot_acceleration':ref.foot_acceleration.tolist(),
                    'foot_rotation':[r.tolist() for r in rotations],'contacts':contacts.tolist(),
                    'normals':np.tile([0.,0.,1.],(2,1)).tolist(),'friction':.5,
                    'joint_position_reserve':.04,'joint_barrier_gain':12.,'material_contact_kinematics':True,
                    'contact_force_reference':self.centroidal.forces[0].reshape(2,3).tolist(),'contact_force_weight':10.,'knee_position_reserve':.25}}
            if source_tasks:self.failure['wbc_input'].update({name:np.asarray(value).tolist() for name,value in source_kwargs.items()})
            raise RuntimeError('Terrain task WBC failed: '+out.qp.status)
        excess=float(np.maximum(self.limits[:,0]-out.torque,out.torque-self.limits[:,1]).max())
        if excess>1e-5:raise RuntimeError('Terrain task torque constraint exceeds roundoff')
        torque=np.clip(out.torque,self.limits[:,0],self.limits[:,1])
        return torque,{'selected_reference':'measured_terrain_tasks','terrain_task':diagnostic,'source':'TERRAIN_TASK_MPC_WBC',
            'whole_body_source_tasks':source_tasks,
            'foot_angular_velocity_reference':ref.foot_angular_velocity.tolist() if source_tasks else None,
            'foot_angular_acceleration_reference':ref.foot_angular_acceleration.tolist() if source_tasks else None,
            'wbc_status':out.qp.status,'wbc_wall_ms':out.qp.wall_ms,'wbc_constraint_violation':out.qp.violation,
            'floating_dynamics_residual':out.dynamics_residual,'wbc_objective':out.qp.objective,'wbc_iterations':out.qp.iterations,
            'force_reference':out.forces.tolist(),'force_contact_points_world':out.force_positions.tolist(),
            'contact_kinematic_rank':out.contact_kinematic_rank.tolist(),
            'model_acceleration':out.acceleration.tolist(),'planned_contact':contacts.tolist(),
            'foot_reference':ref.feet.tolist(),'foot_reference_valid':True,'gait_completed_steps':ref.completed_steps,
            'foot_velocity_reference':ref.foot_velocity.tolist(),'foot_acceleration_reference':ref.foot_acceleration.tolist(),
            'foot_rotation_reference':[r.tolist() for r in rotations],'torso_rotation_reference':torso.tolist(),
            'terrain_swing_orientation':self.terrain_task.swing_reference.diagnostic.copy(),
            'joint_reference':None,'actuator_mode':'torque','command_position':None,'torque':torque.tolist(),'gate_roundoff_clip_max':max(0.,excess),
            'mpc_status':self.centroidal.qp.status,'mpc_active':True,'mpc_wall_ms':sum(a['wall_ms'] for a in self.mpc_solver_attempts),
            'mpc_reference_timestamp':self.last_centroidal,'mpc_horizon_steps':12,'mpc_prediction_dt':.06,
            'com_reference':mpc_com.tolist(),'com_velocity_reference':mpc_velocity.tolist(),
            'gait_com_intent':ref.com.tolist(),'gait_com_velocity_intent':ref.com_velocity.tolist(),
            'mpc_segment_elapsed_s':elapsed,'mpc_contact_forces':self.centroidal.forces[0].tolist(),
            'mpc_contact_moments_Nm':self.centroidal.contact_moments[0].tolist(),
            'mpc_raw_solver_forces_N':self.centroidal.raw_solver_forces[0].tolist(),
            'mpc_inactive_force_roundoff_N':self.centroidal.inactive_force_roundoff_N,
            'mpc_realized_constraint_violation':self.centroidal.realized_constraint_violation,
            'mpc_angular_momentum_rate_reference':momentum_rate.tolist(),'centroidal_moment_weight':out.centroidal_moment_weight_applied,
            'task_com_weight':30.,'contact_force_weight':10.,'minimum_support_force_N':self.terrain_mpc_minimum_force[0].tolist(),
            'knee_position_reserve_rad':.25,
            'wbc_achieved_com_acceleration':(out.forces.sum(0)/state.mass-np.array([0.,0.,9.81])).tolist(),
            'wbc_achieved_momentum_rate_per_mass':(np.cross(out.force_positions-state.com,out.forces).sum(0)/state.mass).tolist(),
            'mpc_material_support_faces':[face.tolist() for face in support_faces],
            'mpc_material_vertices_relative':[(material[side]-self.support_points_world[side]).tolist() for side in range(2)],
            'mpc_material_point_forces_N':self.centroidal.contact_point_forces[0].reshape(8,3).tolist(),
            'mpc_force_reference_points':self.terrain_mpc_force_origins.tolist(),
            'mpc_contact_model':'finite_CAD_material_wrench',
            'velocity_command_mps':float(np.linalg.norm(mpc_velocity[:2]))}

    def update(self,packet):
        now,q,dq,contacts,loads,raw,estimate,state=self._observe(packet)
        self.gait_clock.update(raw*(loads>.08*state.mass*9.81),now)
        self.current_loads=loads
        policy_tick=self.last_policy<0 or now-self.last_policy>=self.policy_dt-1e-9
        if policy_tick:
            duration=self.policy_dt if self.last_policy<0 else now-self.last_policy;self.last_policy=now
            self.selection=self.visual_guards(state,now)
            if self.selection.safe_stop:raise RuntimeError('Fusion selector latched safe stop: '+self.selection.reason)
            fast_target=self.selection.fast_target
            hike_target=self.selection.hiking_target*goal_speed_scale(self.goal_distance,self.target_speed)
            if (getattr(self,'prefer_map_route',False) and not self.cautious_terrain
                    and self.selection.hiking_target>0 and self.goal_distance is not None and self.goal_distance>.72):
                hike_target=max(hike_target,min(self.selection.hiking_target,.21))
            if self.terrain_reference.waiting:hike_target=min(hike_target,.1)
            # A full-speed actor needs several contact cycles to decelerate.
            # The larger observed corridor reserves those cycles before the
            # obstacle. Sensor loss retains the faster emergency ramp.
            fresh_vis=self.tracking_valid and now-self.vision_timestamp<=.3
            brake_rate=.6 if fresh_vis else 1.8
            hike_brake=.55 if fresh_vis and getattr(self,'prefer_map_route',False) else .8
            self.fast_command+=np.clip(fast_target-self.fast_command,-brake_rate*duration,1.2*duration)
            self.hiking_command+=np.clip(hike_target-self.hiking_command,-hike_brake*duration,.5*duration)
        target_alpha=0. if (getattr(self,'prefer_map_route',False) and not self.ever_fast
            and self.selection.state not in ["FAST","BLEND_FAST","BRAKE_FAST"]) else self.selection.fast_weight
        self.alpha+=float(np.clip(target_alpha-self.alpha,-self.dt/.4,self.dt/.4))
        if self.cautious_terrain and not self.ever_fast and self.selection.state not in ["FAST","BLEND_FAST","BRAKE_FAST"]:self.alpha=0.
        rotation=Rotation.from_quat(estimate.quaternion_wxyz[[1,2,3,0]]).as_matrix()
        fast=self.fast_engine.sample(now,q,dq,rotation,packet['imu_gyro'],[self.fast_command,0.,0.])
        body=self.model.torso();torso_rotation=self.model.rotation(body)
        torso_gyro=torso_rotation.T@(self.model.jacobian(body,self.model.body_position(body),True)@self.model.generalized_velocity())
        yaw=self.yaw_command if self.tracking_valid and now-self.vision_timestamp<=.3 and not self.observation_pose.active else 0.
        if getattr(self,'prefer_map_route',False):
            yaw_lim=.32 if (getattr(self,'guide_memory',None) is not None or now-getattr(self,'last_guide_time',-1e9)<=8.) else .42
            yaw_target=float(np.clip(yaw,-yaw_lim,yaw_lim))
            if (self.selection.state=='HOLD' and self.navigation_valid
                    and not getattr(self,'marker_hold',False) and abs(yaw_target)>.10):
                yaw_target=float(np.copysign(min(.32,max(abs(yaw_target),.24)),yaw_target))
            slew=(1.8 if abs(yaw_target)<1e-6 else .85)*self.dt
            self.smoothed_yaw=float(self.smoothed_yaw+np.clip(yaw_target-self.smoothed_yaw,-slew,slew))
            yaw=self.smoothed_yaw
        hike=self.hiking_engine.sample(now,q,dq,torso_rotation,torso_gyro,[self.hiking_command,0.,yaw])
        # A stale/absent depth frame cannot acquire actuator authority.
        if self.alpha<1 and not self.hiking_engine.depth_ready(now):
            self.fast_command=max(0.,self.fast_command-1.8*self.dt);self.hiking_command=max(0.,self.hiking_command-.8*self.dt)
        if self.cautious_terrain and self.terrain_task.gait is None:
            ready=stationary_transfer_ready(self.model,state,raw,loads)
            self.terrain_transfer_since=now if ready and self.terrain_transfer_since is None else (self.terrain_transfer_since if ready else None)
            self.cautious_wait=self.alpha<1.-1e-6 and not (self.terrain_transfer_since is not None and now-self.terrain_transfer_since>=.25)
        else:self.cautious_wait=False
        position,self.kp,self.kd=blend_references(fast,hike,self.alpha,q)
        if self.cautious_terrain and self.alpha<1.-1e-6 and (self.alpha>1e-6 or self.cautious_wait):
            position=fast.position.copy();self.kp=fast.kp.copy();self.kd=fast.kd.copy()
        needed=(self.observe_terrain and self.free_space is not None and self.alpha<1e-6 and self.selection.state=='HOLD'
            and missing_support_requires_observation(self.corridor_diagnostic)
            and (self.goal_distance is None or self.goal_distance>=.7))
        region=self.corridor_diagnostic.get('position')
        if self.observation_probe and self.observe_terrain and self.free_space is not None and self.alpha<1e-6:
            needed=bool(self.selection.state=='HOLD' and self.goal_distance is not None and self.goal_distance<.7)
            region=self.goal_memory[1][:2] if self.goal_memory is not None else None
        if needed and not self.observation_pose.active:
            offset=-.35 if self.observation_probe or not self.observation_task_space else observation_pitch_offset(self.corridor_diagnostic,state.com[2])
            self.observation_pose.set_target(self.observation_pose.neutral+offset)
        stable=bool(np.linalg.norm(state.velocity[:2])<.15 and self.gait_clock.stable.all()
            and self.model.rotation(self.model.body_id('pelvis'))[2,2]>np.cos(.25))
        foot_speed=max(float(np.linalg.norm(self.model.jacobian(self.model.foot(side),state.feet[side])@self.model.generalized_velocity())) for side in range(2))
        common_plane=abs(self.support_points_world[0,2]-self.support_points_world[1,2])<.025
        scan_support=common_plane or (self.observation_task_space and abs(self.support_points_world[0,2]-self.support_points_world[1,2])<=.23)
        flat_stance=min(R[2,2] for R in state.foot_rotation)>.9995
        for side in range(2):
            sole=self.model.sole_candidates(side);patch=sole[sole[:,2]<sole[:,2].min()+.00075]
            flat_stance=flat_stance and len(patch)>=3 and np.ptp(patch[:,:2],axis=0).min()>.04
        ready=bool(needed and scan_support and flat_stance and foot_speed<.05 and np.linalg.norm(state.velocity[:2])<.05
            and raw.all() and np.all(loads>.15*state.mass*9.81))
        self.observation_ready_since=now if ready and self.observation_ready_since is None else (self.observation_ready_since if ready else None)
        eligible=bool(self.observation_ready_since is not None and now-self.observation_ready_since>=.25)
        if self.cautious_terrain and self.terrain_task.gait is not None:eligible=eligible and self.terrain_task.phase=="READY"
        if eligible and not self.observation_pose.active:
            candidate=q.copy();candidate[self.waist_pitch]=self.observation_pose.target
            self.reference_model.update(estimate.position,estimate.quaternion_wxyz,np.zeros(3),np.zeros(3),candidate,np.zeros(29))
            faces=native.support_polygon(state.feet,state.foot_rotation,raw)
            margin=float(np.min((faces[:,2]-faces[:,:2]@self.reference_model.state().com[:2])/np.linalg.norm(faces[:,:2],axis=1)))
            separation=float(self.reference_model.self_separation()[:,-1].min())
            patches=[self.navigation_map.foothold(state.feet[side],now,.03,.17,.085,
                float(np.arctan2(state.foot_rotation[side][1,0],state.foot_rotation[side][0,0])),np.empty((0,3)),.03,8.) for side in range(2)]
            if self.observation_task_space:
                # Encoders and loaded CAD contact certify CURRENT stance even
                # when the robot occludes its feet. This never refreshes visual
                # map cells or supplies evidence for a future landing patch.
                margin=measured_observation_margin(self.model,state,raw,loads,self.reference_model.state().com)
                supported=np.isfinite(margin)
            else:supported=all(p.valid for p in patches)
            eligible=bool(margin>=.025 and separation>=.02 and supported
                and self.position_limits[self.waist_pitch,0]+.03<candidate[self.waist_pitch]<self.position_limits[self.waist_pitch,1]-.03)
            self.observation_candidate={'com_support_margin_m':margin if np.isfinite(margin) else None,
                'self_separation_m':separation,'observed_stance_patches':[bool(p.valid) for p in patches],
                'support_source':'measured_loaded_CAD_patch' if self.observation_task_space else 'observed_stance_patches','eligible':eligible}
        previously_observing=self.observation_pose.active
        self.observation_pose.update(now,needed,eligible,self.tracking_valid and now-self.vision_timestamp<=.3,stable,region)
        if self.observation_pose.active:
            if not previously_observing:
                self.observation_joint_anchor=q.copy();self.observation_anchor_ready=False
            position=self.observation_joint_anchor.copy()
            position[self.waist_pitch]=self.observation_pose.pitch
            self.fast_command=0.;self.hiking_command=0.
        self.observation_feedforward_weight+=float(np.clip(float(self.observation_pose.active)-self.observation_feedforward_weight,-self.dt/.25,self.dt/.1))
        self.reference_torque_feedforward=np.zeros(29)
        if self.observation_feedforward_weight>0:
            dof=self.model.velocity_indices()[self.waist_pitch];weight=self.observation_feedforward_weight
            # The learned actor supplied its own gravity offset before this
            # joint reference was replaced. Restore actual own-model bias,
            # and damp the isolated posture servo near critical damping.
            self.reference_torque_feedforward[self.waist_pitch]=weight*self.model.bias()[dof]
            damping=2.*np.sqrt(self.kp[self.waist_pitch]*self.model.mass_matrix()[dof,dof])
            self.kd[self.waist_pitch]+=weight*max(0.,damping-self.kd[self.waist_pitch])
        self.joint_target=position.copy();self.command=self.alpha*self.fast_command+(1-self.alpha)*self.hiking_command
        if self.cautious_terrain:self.command=self.fast_command if self.alpha>1e-6 or self.cautious_wait else 0.
        self.ever_fast=self.ever_fast or self.fast_command>.3
        stopping=self.experimental_braking and self.ever_fast and self.selection.state in ['BRAKE_FAST','HOLD','BLEND_HIKING']
        self.balance_authority+=float(np.clip(float(stopping)-self.balance_authority,-self.dt/.6,self.dt/.15))
        self.control_family='braking' if self.balance_authority>.01 and self.alpha>=.5 and self.selection.state!='FAST' else ('fast' if self.alpha>=.5 or self.cautious_wait else 'hiking')
        if self.cautious_terrain and (self.alpha>1e-6 or self.cautious_wait):self.control_family='fast'
        self.braking_capture_steps=self.control_family=='braking'
        if self.braking_capture_steps:self.command=0.
        self.period=self.fast_engine.period if self.control_family in ['fast','braking'] else self.gait_clock.period
        if self.control_family!=self.previous_family:self.centroidal=None
        capture_active=self.control_family=='braking'
        position,capture_plan=self.capture_reference.update(position,self.model,state,raw,loads,self.navigation_map,now,capture_active)
        terrain_plan=[];requested=position.copy()
        if self.alpha<1. or self.governor_active or capture_active:
            margin=.08*(1-self.alpha)
            position=np.clip(position,self.position_limits[:,0]+margin,self.position_limits[:,1]-margin)
            if not getattr(self,'disable_terrain_reference',False):
                position,terrain_plan=self.terrain_reference.update(position,self.model,state,raw,loads,self.navigation_map,now)
                position=np.clip(position,self.position_limits[:,0]+margin,self.position_limits[:,1]-margin)
            if not self.governor_active or self.last_reference is None:self.reference_governor.reset(q if self.last_reference is None else self.last_reference)
            self.reference_governor_speed=12. if capture_active else (20. if self.alpha<1e-6 else 6.)
            self.reference_governor.set_speed(np.full(29,self.reference_governor_speed));position=self.reference_governor.step(position)
        else:position=np.clip(position,self.position_limits[:,0],self.position_limits[:,1])
        # Retain the handoff governor until its lag is exhausted, including the
        # first fully Fast sample. The physical state and policy history persist.
        self.governor_active=bool(self.alpha<1. or capture_active or (self.governor_active and np.max(abs(position-requested))>1e-8))
        self.last_reference=position.copy();self.previous_alpha=self.alpha
        self.previous_family=self.control_family
        # Smooth task priorities with the same policy authority, keeping every
        # exact physical bound and the single effort gate unchanged.
        residual=0. if self.cautious_wait else 1-self.alpha
        balance=self.balance_authority
        self.joint_velocity_damper_gain=12.*max(residual,balance)
        self.joint_preview_horizon=max(self.dt,.10*max(residual,balance)) if max(residual,balance)>0 else 0.
        self.joint_preview_margin=.05
        self.horizontal_com_weight=25.+9975.*balance;self.vertical_com_weight=25.+225.*residual+975.*balance
        self.upright_weight=144.*balance;self.hard_contact_translation=bool((self.alpha<1e-6 and not self.cautious_wait) or balance>.01)
        self.centroidal_moment_weight=1000.*balance
        self.joint_policy_weights=np.ones(29)
        for side,indices in enumerate(self.capture_reference.legs):
            bearing=float(raw[side])*float(np.clip(loads[side]/(.25*state.mass*9.81),0.,1.))
            self.joint_policy_weights[indices]=1.-.99*balance*bearing
        self.use_mapped_contact_support=bool(self.alpha<1.) and not getattr(self,'disable_mapped_contact',False)
        desired=np.clip(self.kp*(position-q)-self.kd*dq,self.limits[:,0],self.limits[:,1])
        if self.observation_pose.active and self.observation_task_space:
            command,extra=self.observation_reference(position,q,dq,state,raw,loads,now)
        elif self.cautious_terrain and self.alpha<1e-6:
            if self.cautious_wait:
                command,extra=self.observation_reference(position,q,dq,state,raw,loads,now)
                extra['selected_reference']='initial_measured_balance_tasks'
            else:
                self.observation_anchor_ready=False
                command,extra=self.terrain_task_reference(position,q,dq,state,raw,loads,now)
        else:
            self.observation_anchor_ready=False
            command,extra=FastWbcAdapter.filter_reference(self,position,desired,q,dq,state,raw,loads,now)
        status=self.gate.check(command,now,now,2.5*self.dt)
        if status:raise RuntimeError(f'Fusion command gate stopped: {status}')
        self.command_count+=1;self.tick+=1
        self.touchdowns+=int(np.count_nonzero(raw.astype(bool)&~self.previous_contact)) if now>1. else 0;self.previous_contact=raw.astype(bool)
        row={'timestamp':now,'sequence':self.command_count,'mode':self.selection.state,'source':'VISUAL_ACTION_FUSION',
            'estimate_position':estimate.position.tolist(),'estimate_quaternion_wxyz':estimate.quaternion_wxyz.tolist(),
            'estimate_velocity':estimate.velocity.tolist(),'com':state.com.tolist(),'joint_position':q.tolist(),'joint_velocity':dq.tolist(),
            'foot_contact':contacts.tolist(),'measured_foot_contact':raw.tolist(),'foot_load':loads.tolist(),'feet':state.feet.tolist(),
            'foot_reference':state.feet.tolist(),'foot_reference_valid':False,
            'gait_completed_steps':self.terrain_task.completed_steps if self.cautious_terrain else self.touchdowns,
            'measured_touchdown_events':self.touchdowns,
            'vision_updates':self.vision_updates,'tracking_valid':self.tracking_valid,'gate_status':status,
            'fast_weight':self.alpha,'fast_command_mps':self.fast_command,'hiking_command_mps':self.hiking_command,'cautious_transfer_wait':self.cautious_wait,
            'velocity_command_mps':self.command,'yaw_command_rps':yaw,'goal_distance_m':self.goal_distance,
            'depth_timestamp':self.depth_timestamp,'depth_valid_fraction':self.depth_valid_fraction,
            'reference_delta_limited_rad':float(np.max(abs(position-requested))),
            'reference_governor_speed_radps':getattr(self,'reference_governor_speed',None),
            'braking_balance_authority':balance,'mpc_contact_model':self.control_family,
            'horizontal_com_weight':self.horizontal_com_weight,'vertical_com_weight':self.vertical_com_weight,
            'policy_torque_weight':self.policy_torque_weight,'upright_weight':self.upright_weight,
            'centroidal_moment_weight':self.centroidal_moment_weight,
            'joint_policy_weights':self.joint_policy_weights.tolist(),
            'joint_preview_horizon_s':self.joint_preview_horizon,'joint_velocity_damper_gain':self.joint_velocity_damper_gain,
            'terrain_swing_reference':terrain_plan,'reference_sources':[fast.source,hike.source]}
        row['capture_step_reference']=capture_plan
        row['observation_pose']={'active':self.observation_pose.active,'state':self.observation_pose.state,
            'waist_pitch_reference':self.observation_pose.pitch,'attempts':self.observation_pose.attempts,'candidate':self.observation_candidate,
            'developer_goal_probe':self.observation_probe,'completed_successfully':self.observation_pose.completed_successfully,
            'stationary_joint_anchor':self.observation_joint_anchor.tolist() if self.observation_pose.active else None}
        row['observation_pose']['observed_region_xy']=self.observation_pose.scan_region.tolist() if self.observation_pose.scan_region is not None else None
        row['observation_pose']['attempt_group_region_xy']=self.observation_pose.region.tolist() if self.observation_pose.region is not None else None
        row['observation_pose']['target_pitch_rad']=self.observation_pose.target
        row['observation_pose']['feedforward_weight']=self.observation_feedforward_weight
        row['observation_pose']['waist_damping_Nms_per_rad']=float(self.kd[self.waist_pitch])
        row['observation_pose']['reference_mode']='task_space' if self.observation_pose.active and self.observation_task_space else 'joint_reference'
        row['observation_pose']['torso_pitch_offset_rad']=self.observation_pose.pitch
        if self.observation_pose.active and self.observation_task_space:
            row['observation_pose']['candidate_waist_pitch_rad']=self.observation_pose.pitch
            row['observation_pose']['waist_pitch_reference']=None
            row['observation_pose']['waist_damping_Nms_per_rad']=None
        if self.observation_pose.active:row['mode']='OBSERVE_TERRAIN'
        row.update(extra);row['source']='VISUAL_ACTION_FUSION'
        if policy_tick:
            self.plan_trace.append({'timestamp':now,'component':'visual_action_selector','state':self.selection.state,
                'reason':self.selection.reason,'fast_weight':self.alpha,'flat_corridor':self.flat_diagnostic,
                'terrain_corridor':self.corridor_diagnostic,'navigation_valid':self.navigation_valid,
                'estimated_speed_mps':float(np.linalg.norm(state.velocity[:2])),
                'fast_input_sha256':hashlib.sha256(fast.observation.tobytes()).hexdigest(),
                'hiking_input_sha256':hashlib.sha256(hike.observation.tobytes()).hexdigest() if hike.observation is not None else None,
                'fast_input':fast.observation.tolist(),'hiking_input':hike.observation.tolist() if hike.observation is not None else None})
        stationary_limit=.07 if getattr(self,'prefer_map_route',False) else .12
        goal_limit=.74 if getattr(self,'prefer_map_route',False) else .7
        speed_check=np.linalg.norm(state.velocity[:2]) if getattr(self,'prefer_map_route',False) else np.linalg.norm(state.velocity)
        arrived=(self.goal_distance is not None and self.goal_distance<goal_limit and speed_check<stationary_limit
            and bool(raw.all()) and self.tracking_valid and now-self.vision_timestamp<.3 and not self.observation_pose.active)
        self.arrival_since=now if arrived and self.arrival_since is None else (self.arrival_since if arrived else None)
        self.task_complete=bool(self.arrival_since is not None and now-self.arrival_since>=.5 and not self.observation_pose.active)
        if self.observation_probe:self.task_complete=self.task_complete and self.observation_pose.completed_successfully
        if self.cautious_terrain:self.task_complete=self.task_complete and self.terrain_task.phase=="READY"
        row['task_complete']=self.task_complete
        return command[self.to_sensor],row
