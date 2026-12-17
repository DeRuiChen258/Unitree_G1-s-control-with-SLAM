"""Existing visual stair actor, restricted to real depth and estimated proprioception.

This is explicitly an actor-only migration baseline until dynamic MPC/WBC
projection is separately integrated and validated. It cannot pass a mission.
"""
from collections import deque
import hashlib
import json
import cv2
import numpy as np
import onnxruntime as ort
import visual_control as native
from .controller import ROOT,StandingController
from .fast_policy import FastPolicyBaseline,FastWbcAdapter,solve_centroidal_with_retry


def select_depth_history(history,indices):
    if len(indices)!=8 or any(i>=0 for i in indices) or min(indices)<-len(history):
        raise ValueError("Hiking depth history indices")
    result=np.stack([history[i] for i in indices])
    if result.shape!=(8,18,32) or result.dtype!=np.float32 or not np.isfinite(result).all():
        raise ValueError("Hiking depth history tensor")
    return result


def goal_speed_scale(distance,target_speed):
    if distance is None:return 1.
    if distance<=.64 or target_speed<=0:return 0.
    # The learned gait stands still at very small velocity inputs. Preserve
    # its observed effective walking range until inside the stopping region.
    return max(float(np.clip((distance-.64)/.4,0.,1.)),min(1.,.15/target_speed))


class HikingBaseline(FastPolicyBaseline):
    def __init__(self,joint_names,effort_limits,dt,target_speed=.35):
        StandingController.__init__(self,joint_names,effort_limits,dt)
        self.contact_hold_seconds=0.
        self.use_mapped_contact_support=True
        self.cfg=json.loads((ROOT/"configs/hiking_actor.json").read_text())
        self.actor_names=self.cfg["sim_joint_names"]
        if len(set(self.actor_names))!=29 or set(self.actor_names)!=set(joint_names):raise ValueError("Hiking named joint ABI")
        self.actor_to_model=np.array([self.model.names.index(n) for n in self.actor_names]);self.model_to_actor=np.argsort(self.actor_to_model)
        self.signs=np.array(self.cfg["sim_to_physical_signs"]);self.actor_nominal=np.array(self.cfg["nominal_sim"])
        self.action_scale=np.array(self.cfg["action_scale"]);self.kp=np.array(self.cfg["kp_sim"]);self.kd=np.array(self.cfg["kd_sim"])
        options=ort.SessionOptions();options.intra_op_num_threads=1;options.inter_op_num_threads=1
        def session(key):
            info=self.cfg[key];p=ROOT.parent/info["path"]
            if hashlib.sha256(p.read_bytes()).hexdigest()!=info["sha256"]:raise ValueError("Hiking checkpoint checksum changed")
            return ort.InferenceSession(str(p),sess_options=options,providers=["CPUExecutionProvider"])
        self.actor=session("actor");self.encoder=session("depth_encoder")
        if self.actor.get_inputs()[0].shape!=[1,896] or self.encoder.get_inputs()[0].shape!=[1,8,18,32]:raise ValueError("Hiking exported observation shape")
        self.history={name:deque(maxlen=8) for name in self.cfg["proprio_terms"]}
        self.depth_sample_indices=tuple(self.cfg["depth_history_policy_indices"])
        if self.depth_sample_indices!=tuple(range(-22,0,3)):raise ValueError("Audited sim2sim depth history ABI")
        self.depth_history=deque(maxlen=30);self.depth_timestamp=-1.;self.depth_sequence=-1;self.depth_valid_fraction=0.
        self.last_policy=-1.;self.policy_dt=.02;self.target_speed=float(target_speed);self.command=0.;self.action=np.zeros(29)
        self.joint_target=self.actor_nominal*self.signs
        self.position_limits=self.model.limits();self.gate=native.CommandGate(self.position_limits[:,0],self.position_limits[:,1]);self.gate.arm(1,0.)
        self.touchdowns=0;self.previous_contact=np.zeros(2,bool);self.last_ground_height=None;self.last_ground_time=-1.
        self.last_navigation=-1.;self.navigation_direction=None;self.navigation_valid=False;self.goal_memory=None;self.goal_distance=None
        self.yaw_command=0.;self.corridor_diagnostic={};self.last_goal_heading=None;self.arrival_since=None;self.task_complete=False

    def navigate(self,state,now):
        R=self.model.rotation(self.model.torso());forward=R[:2,0].copy();forward/=np.linalg.norm(forward)
        if self.vision and self.vision.get("goal_visible"):
            self.goal_memory=(self.vision_timestamp,np.array(self.vision["goal_position"]))
        if self.vision and self.vision.get("guide_visible"):
            self.last_guide_time=self.vision_timestamp
            gpos=np.array(self.vision["guide_position"])
            gdelta=gpos[:2]-state.com[:2]
            if float(np.linalg.norm(gdelta))>.95 and float(gdelta@forward)>.45:
                self.guide_memory=(self.vision_timestamp,gpos)
        if getattr(self,'guide_memory',None) is not None:
            gdelta=self.guide_memory[1][:2]-state.com[:2]
            if now-self.guide_memory[0]>2.5 or float(np.linalg.norm(gdelta))<.80 or float(gdelta@forward)<.25:
                self.guide_memory=None
        self.goal_distance=float(np.linalg.norm(self.goal_memory[1][:2]-state.com[:2])) if self.goal_memory and now-self.goal_memory[0]<getattr(self,'goal_memory_max_age',2.) else None
        if self.navigation_map is None or not self.tracking_valid or now-self.vision_timestamp>.3:
            self.yaw_command=0.;self.navigation_valid=False;return
        if (getattr(self,'prefer_map_route',False) and not getattr(self,'cautious_terrain',False)
                and self.goal_distance is not None):
            from .route_bearing import stop_for_marker
            self.marker_hold=stop_for_marker(self.goal_memory[1][:2]-state.com[:2],
                                             state.velocity[:2],getattr(self,'marker_hold',False))
            if self.marker_hold:
                self.navigation_valid=False
                self.navigation_direction=None
                self.yaw_command=0.
                if self.last_navigation<0 or now-self.last_navigation>=.2:
                    self.last_navigation=now
                    self.plan_trace.append(dict(timestamp=now,component='visual_navigation',
                        kind='marker_brake',start=state.com.tolist(),goal=self.goal_memory[1].tolist(),
                        waypoint=None,valid=False,path=[],goal_distance_m=self.goal_distance))
                return
        if self.last_navigation<0 or now-self.last_navigation>=.2:
            self.last_navigation=now;start=state.com.copy();start[2]=state.feet[:,2].mean()
            self.navigation_map.contact_support(state.feet,self.measured_support,now)
            heading=np.r_[forward,0.];path=None;waypoint=None;kind="observed_frontier"
            if getattr(self,'prefer_map_route',False) and getattr(self,'guide_memory',None) is not None:
                guide=self.guide_memory[1].copy()
                sample=self.navigation_map.surface(float(guide[0]),float(guide[1]),now);guide[2]=sample.height if sample.valid else start[2]
                radius=getattr(self,'navigation_radius',.27)
                path=self.navigation_map.plan(start,guide,now,radius=radius);kind="observed_guide_path"
                if not path.valid and hasattr(self,'navigation_fallback_radius'):
                    path=self.navigation_map.plan(start,guide,now,radius=self.navigation_fallback_radius)
            elif self.goal_distance is not None and self.goal_distance>.01:
                goal=self.goal_memory[1].copy();direction=(goal[:2]-state.com[:2])/self.goal_distance
                self.last_goal_heading=direction.copy();heading[:2]=direction;goal[:2]-=(.68 if getattr(self,'prefer_map_route',False) else .65)*direction
                # A straight receding-horizon segment is usable only when the
                # measured corridor satisfies the same step/unknown guards.
                # This avoids steering around an observed stair merely because
                # the full, farther-away destination is not mapped yet.
                # A short clear approach cannot certify a route past an occluder.
                # A* and its reachable frontier fallback use the current CAD radius.
                if not getattr(self,'prefer_map_route',False) and self.support_corridor(state,now,direction):
                    self.navigation_valid=True;self.navigation_direction=direction;kind="observed_goal_corridor"
                    waypoint=start.copy();waypoint[:2]+=.5*direction
                else:
                    sample=self.navigation_map.surface(float(goal[0]),float(goal[1]),now);goal[2]=sample.height if sample.valid else start[2]
                    radius=getattr(self,'navigation_radius',.27)
                    path=self.navigation_map.plan(start,goal,now,radius=radius);kind="observed_goal_path"
                    if not path.valid and hasattr(self,'navigation_fallback_radius'):
                        path=self.navigation_map.plan(start,goal,now,radius=self.navigation_fallback_radius)
            if waypoint is None:
                if path is None or not path.valid:
                    if self.last_goal_heading is not None:heading[:2]=self.last_goal_heading
                    radius=getattr(self,'navigation_radius',.27)
                    goal=self.navigation_map.frontier(start,now,heading,radius=radius);path=self.navigation_map.plan(start,goal,now,radius=radius);kind="observed_frontier"
                    if not path.valid and hasattr(self,'navigation_fallback_radius'):
                        r2=self.navigation_fallback_radius
                        goal=self.navigation_map.frontier(start,now,heading,radius=r2);path=self.navigation_map.plan(start,goal,now,radius=r2)
                self.navigation_valid=bool(path.valid and len(path.points)>1)
                if self.navigation_valid:
                    points=np.array(path.points);distance=np.linalg.norm(points[:,:2]-start[:2],axis=1)
                    waypoint=points[np.argmax(distance>.4)] if np.any(distance>.4) else points[-1]
                    delta=waypoint[:2]-start[:2];self.navigation_direction=delta/max(1e-9,np.linalg.norm(delta))
            if getattr(self,'prefer_map_route',False):
                self.route_points=np.array(path.points) if path is not None and path.valid else None
            self.plan_trace.append({"timestamp":now,"component":"visual_navigation","kind":kind,
                "radius_m":getattr(self,'navigation_radius',.27),
                "start":start.tolist(),"goal":self.goal_memory[1].tolist() if self.goal_memory else None,
                "waypoint":waypoint.tolist() if waypoint is not None else None,"valid":self.navigation_valid,
                "path":np.array(path.points).tolist() if path is not None and path.valid else []})
        if self.navigation_valid and self.navigation_direction is not None:
            error=np.arctan2(forward[0]*self.navigation_direction[1]-forward[1]*self.navigation_direction[0],forward@self.navigation_direction)
            self.yaw_command=float(np.clip(1.2*error,-.6,.6))
        else:self.yaw_command=0.

    def consume_depth(self,depth,timestamp,sequence):
        depth=np.asarray(depth)
        if depth.dtype!=np.float32 or depth.shape!=(36,64) or not np.isfinite(timestamp):raise ValueError("Hiking raw optical depth schema")
        if timestamp<=self.depth_timestamp or sequence<=self.depth_sequence:raise ValueError("Stale/replayed policy camera")
        crop=depth[18:,16:48].copy();valid=np.isfinite(crop)&(crop>.08)&(crop<1000.)
        self.depth_valid_fraction=float(valid.mean())
        crop[~valid]=2.5
        # Same deterministic optics preprocessing as the original checkpoint.
        mask=(crop<.2).astype(np.uint8)
        if mask.any():crop=cv2.inpaint(crop,mask,3,cv2.INPAINT_NS)
        crop=cv2.GaussianBlur(crop,(3,3),1.,1.);crop=(np.clip(crop,0.,2.5)/2.5).astype(np.float32)
        if not self.depth_history:
            for _ in range(self.depth_history.maxlen):self.depth_history.append(crop.copy())
        else:self.depth_history.append(crop)
        self.depth_timestamp=float(timestamp);self.depth_sequence=int(sequence)

    def clear_corridor(self,state,now):
        self.corridor_diagnostic={"reason":"stale_tracking_or_camera"}
        if self.navigation_map is None or not self.tracking_valid or now-self.vision_timestamp>.3:return False
        if not self.depth_history or now-self.depth_timestamp>.08 or self.depth_valid_fraction<.75:return False
        R=self.model.rotation(self.model.torso());forward=R[:2,0].copy();forward/=np.linalg.norm(forward)
        return self.support_corridor(state,now,forward)

    def support_corridor(self,state,now,forward):
        lateral=np.array([-forward[1],forward[0]])
        support=self.measured_support.astype(bool)
        if support.any():
            height=float(self.support_points_world[support,2].mean());self.last_ground_height=height;self.last_ground_time=now
        elif self.last_ground_height is not None and now-self.last_ground_time<.12:height=self.last_ground_height
        else:return False
        speed=float(np.linalg.norm(state.velocity[:2]))
        # Sensor-to-stop distance plus a full prospective footstep. Unknown
        # beyond this rolling horizon does not prevent approaching to observe.
        lookahead=float(np.clip(.45+speed*speed/(2*.6)+.12*speed,.5,1.1))
        for distance in [.3,.5,.7,.9,1.1]:
            if distance>lookahead+1e-9:continue
            if self.goal_distance is not None and distance>max(.35,self.goal_distance-.45):continue
            levels=[]
            for side in [-.16,0.,.16]:
                xy=state.com[:2]+distance*forward+side*lateral;s=self.navigation_map.surface(float(xy[0]),float(xy[1]),now)
                if not s.valid or s.roughness>.24:
                    self.corridor_diagnostic={"reason":"unknown_or_rough_support","position":xy.tolist(),"valid":s.valid,"roughness":s.roughness};return False
                levels.append(s.height)
            level=float(np.median(levels))
            if abs(level-height)>.23:
                self.corridor_diagnostic={"reason":"support_step_outside_envelope","height_difference":level-height};return False
            height=level
        self.corridor_diagnostic={"reason":"observed_support_corridor"}
        return True

    def update(self,packet):
        now,q,dq,contacts,loads,raw,estimate,state=self._observe(packet);self.navigate(state,now);clear=self.clear_corridor(state,now)
        if not self.tracking_valid or now-self.vision_timestamp>.3 or now-self.depth_timestamp>.08 or self.depth_valid_fraction<.75:
            self.yaw_command=0.
        if self.model.rotation(self.model.body_id("pelvis"))[2,2]<np.cos(.7):raise RuntimeError("Estimated tilt protection during actor migration")
        if self.last_policy<0 or now-self.last_policy>=self.policy_dt-1e-9:
            duration=self.policy_dt if self.last_policy<0 else now-self.last_policy;self.last_policy=now
            target=self.target_speed if clear and self.navigation_valid else 0.
            if hasattr(self,"terrain_reference") and self.terrain_reference.waiting:target=min(target,.1)
            target*=max(0.,float(np.cos(min(np.pi,abs(self.yaw_command)/1.2))))
            target*=goal_speed_scale(self.goal_distance,self.target_speed)
            self.command+=np.clip(target-self.command,-.8*duration,.5*duration)
            if self.depth_history:
                body=self.model.torso();rotation=self.model.rotation(body)
                gyro=rotation.T@(self.model.jacobian(body,self.model.body_position(body),True)@self.model.generalized_velocity())
                terms={"base_ang_vel":gyro*.25,"projected_gravity":rotation.T@np.array([0.,0,-1.]),
                    "velocity_commands":np.array([self.command,0.,self.yaw_command]),
                    "joint_pos":q[self.actor_to_model]*self.signs-self.actor_nominal,
                    "joint_vel":dq[self.actor_to_model]*self.signs*.05,"actions":self.action.copy()}
                for name,history in self.history.items():
                    if not history:
                        for _ in range(8):history.append(np.asarray(terms[name],np.float32).copy())
                    else:history.append(np.asarray(terms[name],np.float32).copy())
                images=select_depth_history(self.depth_history,self.depth_sample_indices)[None,:]
                embedding=self.encoder.run(None,{self.encoder.get_inputs()[0].name:images})[0]
                proprio=np.concatenate([np.stack(self.history[n]).ravel() for n in self.cfg["proprio_terms"]])[None,:]
                obs=np.concatenate([proprio,embedding],axis=1).astype(np.float32)
                if obs.shape!=(1,896) or not np.isfinite(obs).all():raise ValueError("Hiking actor input contract")
                self.action=self.actor.run(None,{self.actor.get_inputs()[0].name:obs})[0][0].astype(float)
                if self.action.shape!=(29,) or not np.isfinite(self.action).all():raise ValueError("Hiking actor output contract")
                self.joint_target=(self.actor_nominal+self.action_scale*self.action)*self.signs
                self.joint_target[self.actor_names.index("left_shoulder_roll_joint")]=max(.45,self.joint_target[self.actor_names.index("left_shoulder_roll_joint")])
                self.joint_target[self.actor_names.index("right_shoulder_roll_joint")]=min(-.45,self.joint_target[self.actor_names.index("right_shoulder_roll_joint")])
                self.plan_trace.append({"timestamp":now,"source":"RL_HIKING_BASELINE","velocity_command_mps":self.command,
                    "observed_support_guard":bool(clear),"depth_valid_fraction":self.depth_valid_fraction,
                    "depth_timestamp":self.depth_timestamp,"actor_input_sha256":hashlib.sha256(obs.tobytes()).hexdigest(),
                    "yaw_command_rps":self.yaw_command,"goal_distance_m":self.goal_distance,"corridor":self.corridor_diagnostic,
                    "actor_input":obs[0].tolist()})
        position=np.clip(self.joint_target[self.model_to_actor],self.position_limits[:,0],self.position_limits[:,1])
        desired=self.kp[self.model_to_actor]*(position-q)-self.kd[self.model_to_actor]*dq
        command,extra=self.filter_reference(position,np.clip(desired,self.limits[:,0],self.limits[:,1]),q,dq,state,raw,loads,now)
        status=self.gate.check(command,now,now,2.5*self.dt)
        if status:raise RuntimeError(f"Hiking command gate stopped: {status}")
        self.command_count+=1;self.tick+=1
        self.touchdowns+=int(np.count_nonzero(raw.astype(bool)&~self.previous_contact)) if now>1. else 0;self.previous_contact=raw.astype(bool)
        row={"timestamp":now,"source":"RL_HIKING_BASELINE","mode":"HIKING_VISUAL_REFERENCE" if clear else "OBSERVE_BRAKE",
            "sequence":self.command_count,"estimate_position":estimate.position.tolist(),"estimate_quaternion_wxyz":estimate.quaternion_wxyz.tolist(),
            "estimate_velocity":estimate.velocity.tolist(),"com":state.com.tolist(),"com_reference":None,
            "joint_position":q.tolist(),"joint_velocity":dq.tolist(),"foot_contact":contacts.tolist(),"measured_foot_contact":raw.tolist(),"foot_load":loads.tolist(),
            "mpc_status":"NOT_USED_RL_HIKING_BASELINE","mpc_wall_ms":None,"mpc_constraint_violation":None,
            "wbc_status":"NOT_USED_RL_HIKING_BASELINE","wbc_wall_ms":None,"wbc_constraint_violation":None,"floating_dynamics_residual":None,
            "actuator_mode":"position_with_implicit_pd","command_position":position.tolist(),"torque":None,"predicted_pd_torque":desired.tolist(),
            "feet":state.feet.tolist(),"foot_reference":state.feet.tolist(),"foot_reference_valid":False,"planned_contact":contacts.tolist(),
            "gait_completed_steps":0,"contact_rising_edges":self.touchdowns,"velocity_command_mps":self.command,
            "vision_updates":self.vision_updates,"tracking_valid":self.tracking_valid,"gate_status":status,
            "depth_timestamp":self.depth_timestamp,"depth_valid_fraction":self.depth_valid_fraction}
        row["yaw_command_rps"]=self.yaw_command;row["goal_distance_m"]=self.goal_distance
        arrived=(self.goal_distance is not None and self.goal_distance<.70 and np.linalg.norm(state.velocity)<.12
            and bool(raw.all()) and self.tracking_valid and now-self.vision_timestamp<.3)
        self.arrival_since=now if arrived and self.arrival_since is None else (self.arrival_since if arrived else None)
        self.task_complete=bool(self.arrival_since is not None and now-self.arrival_since>=.5)
        row["task_complete"]=self.task_complete
        row.update(extra);return command[self.to_sensor],row


class HikingWbc(HikingBaseline):
    """Measured-contact depth references projected through real MPC and WBC."""
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self._initialize_wbc()

    def _initialize_wbc(self,preserve_gate=False):
        if not preserve_gate:
            self.gate=native.CommandGate(self.limits[:,0],self.limits[:,1]);self.gate.arm(1,0.)
        self.joint_velocity_damper_gain=12.;self.reference_joint_margin=.03;self.vertical_com_weight=10000.;self.horizontal_com_weight=1000.
        self.joint_preview_horizon=.04;self.joint_preview_margin=.02
        self.hard_contact_translation=True
        self.policy_torque_weight=1.
        self.centroidal_moment_weight=1000.;self.upright_weight=144.
        self.reference_model=native.RigidModel(str(ROOT/"assets/generated/g1_cad_dynamics.xml"))
        self.dynamic_mpc=native.CentroidalMpc(12,.06);self.centroidal=None;self.last_centroidal=-1.
        self.centroidal_contact=np.zeros(2,np.int32);self.touchdown_times=np.full(2,np.nan)
        self.contact_history=np.zeros(2,bool);self.period_samples=deque(maxlen=12);self.period=.55
        from .gait_timing import MeasuredGaitClock
        self.gait_clock=MeasuredGaitClock(self.period);self.period_samples=self.gait_clock.period_samples
        self.touchdown_times=self.gait_clock.last_touchdown
        # Warm the force QP during initialization using only the own CAD and
        # neutral joint reference. The first online contact solve is a hotstart.
        neutral=self.joint_target[self.model_to_actor].copy();zero=np.zeros(3)
        neutral[self.model.names.index("left_shoulder_roll_joint")]=.45;neutral[self.model.names.index("right_shoulder_roll_joint")]=-.45
        self.reference_model.update(zero,np.array([1.,0,0,0]),zero,zero,neutral,np.zeros(29))
        warm=self.reference_model.state();self.nominal_com_height=float(warm.com[2]-warm.feet[:,2].mean());feet=np.tile(warm.feet.reshape(-1),(12,1))
        result=self.dynamic_mpc.solve(warm.com,zero,zero,warm.mass,zero,float(warm.feet[:,2].mean()),feet,np.ones((12,2),np.int32))
        if not result.qp.valid:raise RuntimeError("Own-model MPC initialization failed: "+result.qp.status)
        self.initial_mpc_warmup_ms=float(result.qp.wall_ms)
        from .terrain_reference import TerrainPolicyReference
        self.terrain_reference=TerrainPolicyReference(self.dt,self.reference_joint_margin)

    def planned_contacts(self,position,q,dq,state,contacts,loads,now):
        from scipy.spatial.transform import Rotation
        estimate=self.estimator.state();self.reference_model.update(estimate.position,estimate.quaternion_wxyz,
            np.zeros(3),np.zeros(3),position,np.zeros(29))
        desired=self.reference_model.state().feet
        bearing=contacts*(loads>.08*state.mass*9.81)
        self.gait_clock.update(bearing,now);self.period=self.gait_clock.period
        planned=bearing.copy()
        for side in range(2):
            # Joint reference FK is an intended swing, never a terrain sensor.
            # Release only when the other foot supplies actual measured load.
            if bearing[side] and bearing[1-side] and loads[1-side]>.4*state.mass*9.81:
                if desired[side,2]>state.feet[side,2]+.012:planned[side]=0
        self.contact_history=contacts.astype(bool)
        if self.period_samples:self.period=float(np.median(self.period_samples))
        if not planned.any() and bearing.any():planned=bearing.copy()
        return planned

    def centroidal_reference(self,state,contacts,now):
        if getattr(self,'centroidal_model','point_contacts')!='point_contacts':self.centroidal=None
        self.centroidal_model='point_contacts'

        if not contacts.any():
            self.centroidal=None
            return np.array([0.,0.,-9.81]),{"mpc_status":"NO_MEASURED_SUPPORT_BALLISTIC","mpc_active":False,
                "mpc_wall_ms":None,"mpc_constraint_violation":None}
        n=12;dt=.06;horizon=np.arange(n)*dt;feet=np.tile(self.support_points_world.reshape(-1),(n,1))
        schedule=np.tile(contacts,(n,1));forward=self.model.rotation(self.model.torso())[:,0].copy()
        forward[2]=0.;forward/=np.linalg.norm(forward);velocity=self.command*forward
        # The support may change between 50 Hz visual-guard updates. Use the
        # current measured CAD patches, not the previous foot's cached level.
        ground=float(np.mean(self.support_points_world[contacts.astype(bool),2]))
        support_heights=np.tile(self.support_points_world[:,2],(n,1))
        lateral=np.array([-forward[1],forward[0],0.])
        landing_estimates=[]
        moving_while_braking=self.command<=.05 and np.linalg.norm(state.velocity[:2])>.1
        landing_velocity=velocity.copy()
        estimated_forward_speed=float(state.velocity[:2]@forward[:2])
        landing_from_estimate=abs(estimated_forward_speed)>.1
        if landing_from_estimate:landing_velocity[:2]=estimated_forward_speed*forward[:2]
        if self.command>.05 or moving_while_braking:
            for side in range(2):
                # Persist an actually measured support in this receding plan.
                # Its real release triggers an immediate re-solve. An airborne
                # foot is unavailable until a future observed landing patch.
                if contacts[side]:continue
                landing=self.gait_clock.landing_delay(side,now,dt)
                schedule[:,side]=0
                if landing<=horizon[-1]:
                    point=state.com+landing_velocity*(landing+.31*self.period)+lateral*(.115 if side==0 else -.115);point[2]=ground
                    patch=self.navigation_map.foothold(point,now,.14,.17,.085,0.,np.empty((0,3)),.18,.5) if self.navigation_map is not None else None
                    source='estimated_motion_while_braking' if moving_while_braking else 'motion_command'
                    # Preserve the learned nominal uphill placement. Measured
                    # forward motion is needed to discover a lower landing,
                    # not to predict a premature higher support during ascent.
                    if not moving_while_braking and landing_from_estimate:
                        if patch is not None and patch.valid and patch.position[2]<ground-.035:
                            source='estimated_forward_motion_on_descent'
                        else:
                            point=state.com+velocity*(landing+.31*self.period)+lateral*(.115 if side==0 else -.115);point[2]=ground
                            patch=self.navigation_map.foothold(point,now,.14,.17,.085,0.,np.empty((0,3)),.18,.5) if self.navigation_map is not None else None
                    if patch is not None and patch.valid and abs(patch.position[2]-ground)<=.18:
                        schedule[horizon>=landing,side]=1
                        feet[horizon>=landing,3*side:3*side+3]=patch.position
                        support_heights[horizon>=landing,side]=patch.position[2]
                        landing_estimates.append({'side':side,'delay_s':float(landing),
                            'measured_swing_duration_s':self.gait_clock.swing_duration,'observed_patch':patch.position.tolist(),
                            'landing_velocity_source':source})
                    else:
                        # Do not predict contact on unknown terrain. Keep the
                        # measured support model and let the visual guard brake.
                        schedule[:,side]=contacts[side]
            for k in range(n):
                if not schedule[k].any():schedule[k]=contacts
        schedule[0]=contacts
        ground_plan=np.column_stack((np.min(np.where(schedule.astype(bool),support_heights,np.inf),axis=1),
            np.max(np.where(schedule.astype(bool),support_heights,-np.inf),axis=1)))
        if not np.isfinite(ground_plan).all():raise RuntimeError("No observed support for MPC ground plan")
        # A descending swing needs the lower landing plane before touchdown.
        # The mean of current+future supports keeps the body half a step too
        # high; waiting until k=2 also misses earlier observed long swings.
        target_ground=float(ground_plan[min(2,n-1)].mean())
        if landing_estimates:
            next_landing=min(landing_estimates,key=lambda x:x['delay_s'])
            if next_landing['observed_patch'][2]<ground-.035:target_ground=float(next_landing['observed_patch'][2])
        target_com_height=target_ground+self.nominal_com_height
        velocity[2]=float(np.clip(3*(target_com_height-state.com[2]),-.4,.4))
        patch_changed=self.centroidal is not None and np.any(np.linalg.norm(self.support_points_world[contacts.astype(bool)]-
            self.centroidal_contact_points[contacts.astype(bool)],axis=1)>.01)
        if self.centroidal is None or now-self.last_centroidal>=.04-1e-9 or not np.array_equal(contacts,self.centroidal_contact) or patch_changed:
            momentum=self.model.angular_momentum()/state.mass
            result,attempts=solve_centroidal_with_retry(self.dynamic_mpc,state.com,state.velocity,momentum,state.mass,velocity,float(ground),feet,schedule,ground_plan)
            if not result.qp.valid:
                self.failure={"timestamp":now,"status":result.qp.status,"component":"hiking_centroidal_mpc",
                    "com":state.com.tolist(),"velocity":state.velocity.tolist(),"ground":ground,
                    "mass":state.mass,"angular_momentum_per_mass":momentum.tolist(),"target_velocity":velocity.tolist(),
                    "foot_plan":feet.tolist(),"contact_plan":schedule.tolist(),"ground_height_plan":ground_plan.tolist(),"solver_attempts":attempts}
                raise RuntimeError("Hiking centroidal MPC failed: "+result.qp.status)
            self.centroidal=result;self.last_centroidal=now;self.centroidal_contact=contacts.copy()
            self.centroidal_foot_positions=feet[0].reshape(2,3).copy()
            self.centroidal_contact_points=self.support_points_world.copy()
            self.mpc_solver_attempts=attempts
            self.plan_trace.append({"timestamp":now,"component":"centroidal_mpc","solver_status":result.qp.status,
                "contact_plan":schedule.tolist(),"foot_plan":feet.tolist(),"ground_height_plan":ground_plan.tolist(),"measured_period_s":self.period,
                "landing_timing_estimates":landing_estimates,"target_velocity":velocity.tolist(),
                "observed_target_ground_m":target_ground,"target_com_height_m":target_com_height,
                "solver_attempts":attempts,
                "force_reference":result.forces[0].tolist()})
        result=self.centroidal
        momentum_rate=np.cross(self.centroidal_foot_positions-state.com,result.forces[0].reshape(2,3)).sum(0)/state.mass
        return result.next_acceleration.copy(),{"mpc_status":result.qp.status,"mpc_active":True,
            "mpc_angular_momentum_rate_reference":momentum_rate.tolist(),
            "mpc_wall_ms":sum(a['wall_ms'] for a in self.mpc_solver_attempts),"mpc_solver_attempts":self.mpc_solver_attempts,
            "mpc_constraint_violation":result.qp.violation,"mpc_objective":result.qp.objective,
            "mpc_reference_timestamp":self.last_centroidal,"mpc_horizon_steps":n,"mpc_prediction_dt":dt,
            "com_reference":result.position[1].tolist(),"mpc_contact_forces":result.forces[0].tolist()}

    def filter_reference(self,position,torque,q,dq,state,contacts,loads,now):
        # Keep the actor's reference away from physical stops; the native QP
        # still retains the exact physical position and actuator bounds.
        safe=np.clip(position,self.position_limits[:,0]+self.reference_joint_margin,
            self.position_limits[:,1]-self.reference_joint_margin)
        if getattr(self,"disable_terrain_reference",False):terrain_plan=[]
        else:safe,terrain_plan=self.terrain_reference.update(safe,self.model,state,contacts,loads,self.navigation_map,now)
        if terrain_plan and self.tick%4==0:self.plan_trace.append({"timestamp":now,"component":"observed_swing_clearance","feet":terrain_plan})
        if not hasattr(self,"reference_governor"):
            # Govern the final absolute reference. Limiting only an additive
            # terrain residual does not bound jumps in the underlying actor.
            self.reference_governor=native.JointReferenceGovernor(self.position_limits[:,0],self.position_limits[:,1],np.full(29,6.),self.dt)
            self.reference_governor.reset(q)
        requested=safe.copy();safe=self.reference_governor.step(requested)
        command,extra=FastWbcAdapter.filter_reference(self,safe,torque,q,dq,state,contacts,loads,now)
        extra["joint_reference_rate_limit_radps"]=6.
        extra["joint_reference_limited"]=bool(np.any(abs(safe-requested)>1e-8))
        extra["joint_reference_governor_error_rad"]=float(np.max(abs(safe-requested)))
        extra["terrain_swing_reference"]=terrain_plan
        extra["actor_joint_margin_rad"]=self.reference_joint_margin
        extra["joint_velocity_damper_gain"]=self.joint_velocity_damper_gain
        extra["joint_preview_horizon_s"]=self.joint_preview_horizon
        extra["joint_preview_margin_rad"]=self.joint_preview_margin
        extra["horizontal_com_weight"]=self.horizontal_com_weight;extra["vertical_com_weight"]=self.vertical_com_weight
        extra["policy_torque_weight"]=self.policy_torque_weight
        extra["centroidal_moment_weight"]=self.centroidal_moment_weight;extra["upright_weight"]=self.upright_weight
        return command,extra
