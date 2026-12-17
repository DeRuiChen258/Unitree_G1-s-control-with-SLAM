"""Online model/estimator/MPC/WBC controller. No simulator object is accepted."""
from pathlib import Path
import numpy as np
import visual_control as native
from .project_paths import original_robot_model

ROOT=Path(__file__).resolve().parents[2]
MODEL=ROOT/"assets/generated/g1_cad_dynamics.xml"


def known_robot_model_path(path=None):
    selected=MODEL.resolve() if path is None else Path(path).resolve()
    source=original_robot_model().resolve()
    if selected not in {MODEL.resolve(),source,MODEL.with_name('g1_ftp_frames.xml').resolve()}:raise ValueError('Only pinned own-robot CAD models are accepted')
    return selected


class StandingController:
    def __init__(self, joint_names, effort_limits, dt, model_path=None):
        self.model=native.RigidModel(str(known_robot_model_path(model_path)))
        if set(joint_names)!=set(self.model.names):raise ValueError("G1 named joint set mismatch")
        self.from_sensor=np.array([joint_names.index(n) for n in self.model.names])
        self.to_sensor=np.argsort(self.from_sensor)
        cap=np.asarray(effort_limits,dtype=float)[self.from_sensor]
        model_limits=self.model.motor_limits()
        self.limits=np.column_stack((np.maximum(model_limits[:,0],-cap),np.minimum(model_limits[:,1],cap)))
        self.dt=dt;self.estimator=native.StateEstimator();self.mpc=native.LipmMpc(25,.04)
        self.gate=native.CommandGate(self.limits[:,0],self.limits[:,1])
        self.gate.arm(1,0.);self.initialized=False;self.tick=0;self.last_mpc=None;self.contact_seen=False
        self.foot_reference=None;self.foot_rotation=None;self.qp_failures=0
        self.mode="INITIALIZE";self.command_count=0;self.limits_clipped=0
        self.vision_timestamp=-1.;self.vision_updates=0;self.tracking_valid=False;self.vision=None
        self.navigation_map=None;self.free_space=None;self.walk_enabled=False;self.gait=None;self.swing_side=0;self.last_plan=-1.
        self.last_gait_phase="READY";self.plan_trace=[]
        self.last_touch=np.full(2,-1.)
        self.last_observation_timestamp=-1.
        self.contact_modes=np.full(2,-1,dtype=np.int32)
        self.contact_patch_masks=np.zeros(2,np.int32);self.contact_support_diagnostic=[]
        self.previous_local_support=None
        self.contact_hold_seconds=.04

    def camera_transform(self, body, offset, pitch=0.):
        from scipy.spatial.transform import Rotation
        estimate=self.estimator.state()
        base=np.eye(4);base[:3,:3]=Rotation.from_quat(estimate.quaternion_wxyz[[1,2,3,0]]).as_matrix();base[:3,3]=estimate.position
        link=np.eye(4);link[:3,:3]=self.model.rotation(self.model.body_id(body));link[:3,3]=self.model.body_position(self.model.body_id(body))
        optical=np.eye(4);optical[:3,3]=offset
        rotation=Rotation.from_euler("y",pitch).as_matrix() if np.isscalar(pitch) else np.asarray(pitch)
        optical[:3,:3]=rotation@np.array([[0,0,1],[-1,0,0],[0,-1,0.]])
        camera=link@optical
        return base,np.linalg.inv(base)@camera,camera

    def consume_vision(self, result, now):
        if result is None or result["timestamp"]<=self.vision_timestamp:return
        self.vision_timestamp=result["timestamp"];self.vision=result
        self.tracking_valid=bool(result["valid"] and 0<=now-result["timestamp"]<=.5)
        if not self.tracking_valid:return
        from scipy.spatial.transform import Rotation
        measured=result["T_odom_base_vision"];predicted=result["T_odom_base_predicted"]
        state=self.estimator.state()
        # Delayed update in error coordinates; do not overwrite current state
        # with a stale absolute camera pose or a map loop-closure jump.
        innovation=measured[:3,3]-predicted[:3,3]
        relative=predicted[:3,:3].T@measured[:3,:3]
        current=Rotation.from_quat(state.quaternion_wxyz[[1,2,3,0]]).as_matrix()
        q=Rotation.from_matrix(current@relative).as_quat()
        updated=self.estimator.vision_update(state.position+innovation,q[[3,0,1,2]],1e-4)
        # Proprioceptive contact anchors are estimated landmarks. Keep cached
        # stance/trajectory references in the same gravity-aligned odom gauge
        # when fusion corrects its heading/origin; do not chase an old frame.
        new_rotation=Rotation.from_quat(updated.quaternion_wxyz[[1,2,3,0]]).as_matrix()
        delta=new_rotation@current.T;yaw=float(np.arctan2(delta[1,0],delta[0,0]))
        correction=Rotation.from_euler("z",yaw).as_matrix()
        translation=updated.position-correction@state.position
        if self.foot_reference is not None:
            self.foot_reference=self.foot_reference@correction.T+translation
            self.foot_rotation=[correction@r for r in self.foot_rotation]
            self.com_reference=correction@self.com_reference+translation
        if self.gait is not None:self.gait.shift_odom(correction,translation)
        if hasattr(self,"terrain_reference"):self.terrain_reference.shift_odom(correction,translation)
        if hasattr(self,"capture_reference"):self.capture_reference.shift_odom(correction,translation)
        if hasattr(self,"terrain_task"):self.terrain_task.shift_odom(correction,translation)
        if hasattr(self,"swing_reference"):self.swing_reference.shift_odom(correction)
        for name in ["torso_reference","pelvis_reference","torso_target"]:
            if hasattr(self,name):setattr(self,name,correction@getattr(self,name))
        for name in ["wbc","policy_wbc"]:
            if hasattr(self,name):getattr(self,name).reset_derivatives()
        self.last_mpc=None
        if hasattr(self,"centroidal"):self.centroidal=None
        self.vision_updates+=1

    def _observe(self, packet):
        if set(packet)!={"timestamp","joint_pos","joint_vel","imu_acc","imu_gyro","foot_contact","foot_load"}:
            raise ValueError("Proprioception whitelist mismatch")
        now=float(packet["timestamp"]);q=np.asarray(packet["joint_pos"],dtype=float)[self.from_sensor]
        dq=np.asarray(packet["joint_vel"],dtype=float)[self.from_sensor]
        acc=np.asarray(packet["imu_acc"],dtype=float);gyro=np.asarray(packet["imu_gyro"],dtype=float)
        contacts=np.asarray(packet["foot_contact"],dtype=np.int32)
        loads=np.asarray(packet["foot_load"],dtype=float)
        if not all(np.isfinite(x).all() for x in [now,q,dq,acc,gyro,loads]) or loads.shape!=(2,) or (loads<0).any():
            raise ValueError("Nonfinite proprioception/load")
        if now<=self.last_observation_timestamp or now<0:raise ValueError("Replayed/nonmonotonic proprioception")
        self.last_observation_timestamp=now
        measured_contacts=contacts.copy()
        self.last_touch[measured_contacts.astype(bool)]=now
        contacts=np.logical_or(measured_contacts,(self.last_touch>=0)&(now-self.last_touch<self.contact_hold_seconds)).astype(np.int32)
        if q.shape!=(29,) or dq.shape!=(29,) or acc.shape!=(3,) or gyro.shape!=(3,) or contacts.shape!=(2,):
            raise ValueError("Invalid G1 proprioception dimensions")
        self.model.update(np.zeros(3),np.array([1.,0,0,0]),np.zeros(3),np.zeros(3),q,dq)
        body=self.model.state()
        foot_body=body.feet
        if not self.initialized:
            self.nominal=q.copy()
            height=-float(foot_body[:,2].min()) # Own leg FK and contact-plane gauge, not simulation base pose.
            self.estimator.initialize(np.array([0.,0.,height]),np.array([1.,0,0,0]),now)
            self.initialized=True
        elif now>self.estimator.state().timestamp:
            self.estimator.propagate(acc,gyro,now)
        from scipy.spatial.transform import Rotation
        orientation=Rotation.from_quat(self.estimator.state().quaternion_wxyz[[1,2,3,0]]).as_matrix()
        masks=np.zeros(2,np.int32);self.contact_support_diagnostic=[]
        if getattr(self,"use_mapped_contact_support",False) and self.navigation_map is not None and now-self.vision_timestamp<.3:
            from .contact_support import observed_support_mask
            origin=self.estimator.state().position
            for side in np.flatnonzero(contacts):
                candidates=self.model.sole_candidates(int(side),orientation.T@np.array([0.,0.,1.]))
                world=candidates@orientation.T+origin
                masks[side],diagnostic=observed_support_mask(world,self.navigation_map,now,int(self.contact_patch_masks[side]))
                self.contact_support_diagnostic.append({"side":int(side),**diagnostic})
        self.contact_patch_masks=masks
        support=self.model.contact_kinematics(orientation,masks)
        for side in range(2):
            if contacts[side] and self.previous_local_support is not None:
                change=support.local_points[side]-self.previous_local_support[side]
                world_change=orientation@self.model.rotation(self.model.foot(side))@change
                self.estimator.shift_contact(side,world_change)
        self.previous_local_support=support.local_points.copy()
        self.contact_modes=support.modes.copy()
        estimate=self.estimator.contact_update(support.points,support.velocity,contacts,gyro)
        corrected_rotation=Rotation.from_quat(estimate.quaternion_wxyz[[1,2,3,0]]).as_matrix()
        self.support_points_world=support.points@corrected_rotation.T+estimate.position
        self.measured_support=measured_contacts.copy()
        self.model.update(estimate.position,estimate.quaternion_wxyz,estimate.velocity,gyro,q,dq)
        state=self.model.state()
        return now,q,dq,contacts,loads,measured_contacts,estimate,state

    def _plan_step(self,state,now):
        self.last_plan=now
        start=state.com.copy();start[2]=state.feet[:,2].mean()
        heading=self.model.rotation(self.model.body_id("pelvis"))[:,0]
        goal=self.navigation_map.frontier(start,now,heading)
        path=self.navigation_map.plan(start,goal,now)
        decision={"timestamp":now,"goal":goal.tolist(),"path_valid":path.valid,"foothold_valid":False,"step_accepted":False}
        if path.valid and np.linalg.norm(goal[:2]-start[:2])>.25:
            points=np.array(path.points)
            distance=np.linalg.norm(points[:,:2]-start[:2],axis=1)
            point=points[np.argmax(distance>.3)] if np.any(distance>.3) else points[-1]
            direction=point[:2]-start[:2];direction/=np.linalg.norm(direction)
            # Short adaptive step; its position/height comes from observed support.
            desired=state.feet[1-self.swing_side].copy()
            lateral=np.array([-direction[1],direction[0]])
            desired[:2]+=direction*.16+lateral*(.23 if self.swing_side==0 else -.23)
            candidate=self.navigation_map.foothold(desired,now,.12,.19,.11)
            decision["foothold_valid"]=candidate.valid
            separation=float((candidate.position[:2]-state.feet[1-self.swing_side,:2])@lateral) if candidate.valid else 0.
            reachable=(.19<=separation<=.29) if self.swing_side==0 else (-.29<=separation<=-.19)
            decision["support_separation"]=separation
            decision["reachable"]=bool(reachable)
            if candidate.valid and reachable:
                decision["foothold"]=candidate.position.tolist()
                if self.gait.begin_step(self.swing_side,candidate.position,np.eye(3),now,state):
                    decision["step_accepted"]=True
                    self.swing_side=1-self.swing_side;self.last_mpc=None
        self.plan_trace.append(decision)

    def update(self, packet):
        now,q,dq,contacts,loads,measured_contacts,estimate,state=self._observe(packet)
        if not hasattr(self,"wbc"):self.wbc=native.WholeBodyController(self.model,self.nominal,self.dt,self.limits)
        if self.foot_reference is None:
            self.foot_reference=state.feet.copy();self.foot_rotation=state.foot_rotation
            self.com_reference=state.com.copy()
            self.nominal_com_height=state.com[2]-state.feet[:,2].mean()
        if contacts.any() and not self.contact_seen:
            self.contact_seen=True
            self.foot_reference=state.feet.copy();self.foot_rotation=state.foot_rotation
            self.com_reference=state.com.copy()
            self.gait=native.ContactGait(state,now)
        self.mode="MPC_WBC_STAND" if self.contact_seen else "CONTACT_ACQUISITION"
        desired_com=self.com_reference.copy();desired_vel=np.zeros(3);desired_acc=np.zeros(3)
        foot_reference=self.foot_reference;foot_velocity=np.zeros((2,3));foot_acceleration=np.zeros((2,3))
        foot_rotation=self.foot_rotation;planned_contacts=contacts
        gait_reference=None
        if self.gait is not None:
            gait_reference=self.gait.update(now,state,contacts,loads)
            if self.navigation_map is not None:self.navigation_map.contact_support(state.feet,contacts,now)
            if self.walk_enabled and gait_reference.ready and self.tracking_valid and now-self.vision_timestamp<.5 and now-self.last_plan>.3:
                self._plan_step(state,now)
            foot_reference=gait_reference.feet;foot_velocity=gait_reference.foot_velocity
            foot_acceleration=gait_reference.foot_acceleration;foot_rotation=gait_reference.rotation
            planned_contacts=gait_reference.contacts
            desired_com=gait_reference.com.copy();desired_vel=gait_reference.com_velocity.copy();desired_acc=gait_reference.com_acceleration.copy()
            self.mode=gait_reference.phase
            if gait_reference.failed:raise RuntimeError(f"Contact gait entered {gait_reference.phase}")
            if hasattr(self,"adapt_swing_orientation"):
                foot_rotation=self.adapt_swing_orientation(gait_reference,state,foot_rotation,now)
        gait_phase=gait_reference.phase if gait_reference is not None else "WAIT_CONTACT"
        if getattr(self,"pick",None) is not None:
            self.pelvis_reference,self.torso_reference,desired_com=self.pick.stance(
                now,foot_reference,foot_rotation,desired_com)
            self.torso_target=self.torso_reference.copy()
        if planned_contacts.any() and (self.tick%8==0 or self.last_mpc is None or gait_phase!=self.last_gait_phase):
            active=state.feet[planned_contacts.astype(bool)]
            lower=active[:,:2].min(axis=0)-.09
            upper=active[:,:2].max(axis=0)+.09
            support=native.support_polygon(state.feet,state.foot_rotation,planned_contacts)
            reference=np.tile(desired_com,(25,1))
            height=np.full(25,max(.3,float(state.com[2]-active[:,2].mean())))
            self.last_mpc=self.mpc.solve(state.com,state.velocity,reference,np.tile(lower,(25,1)),np.tile(upper,(25,1)),height,support)
            if not self.last_mpc.qp.valid:
                self.qp_failures+=1
                self.failure={"timestamp":now,"phase":self.mode,"status":self.last_mpc.qp.status,
                    "com":state.com.tolist(),"com_velocity":state.velocity.tolist(),"feet":state.feet.tolist(),
                    "q":q.tolist(),"dq":dq.tolist(),"contacts":planned_contacts.tolist(),"support_lower":lower.tolist(),"support_upper":upper.tolist()}
                raise RuntimeError(f"MPC failed: {self.last_mpc.qp.status}")
        if self.last_mpc is not None:
            z,vz,az=desired_com[2],desired_vel[2],desired_acc[2]
            desired_com=self.last_mpc.next_position.copy();desired_com[2]=z
            desired_vel=self.last_mpc.next_velocity.copy();desired_vel[2]=vz
            desired_acc=self.last_mpc.next_acceleration.copy();desired_acc[2]=az
        self.last_gait_phase=gait_phase
        hand_tasks={}
        if getattr(self,"pick",None) is not None:
            from .pick_reference import WRISTS
            if gait_phase!="READY" or not measured_contacts.all() or not self.tracking_valid:
                raise RuntimeError("Bilateral pick lost stable localized double support")
            wrists=self.pick.update(self.model,now)
            points=self.pick.squeeze_reference(self.model,wrists,now)
            bodies=WRISTS
            if hasattr(self.pick,'frame_targets'):
                points,bodies=self.pick.frame_targets(points)
            hand_tasks=dict(hand_targets=points,hand_bodies=bodies,
                            posture_reference=self.pick.arm_posture(self.model,self.nominal,wrists,self.dt))
        out=self.wbc.solve(desired_com,desired_vel,desired_acc,getattr(self,"torso_reference",np.eye(3)),foot_reference,
            foot_velocity,foot_acceleration,foot_rotation,planned_contacts,np.tile([0.,0,1.],(2,1)),.5,
            pelvis_reference=getattr(self,"pelvis_reference",np.empty((0,0))),**hand_tasks)
        if not out.qp.valid or out.qp.violation>.08:
            self.qp_failures+=1
            self.failure={"timestamp":now,"phase":self.mode,"status":out.qp.status,"primal":out.qp.primal,"dual":out.qp.dual,
                "violation":out.qp.violation,"iterations":out.qp.iterations,"x":out.qp.x.tolist(),
                "com":state.com.tolist(),"com_reference":desired_com.tolist(),"feet":state.feet.tolist(),
                "foot_reference":foot_reference.tolist(),"q":q.tolist(),"dq":dq.tolist(),"contacts":planned_contacts.tolist()}
            raise RuntimeError(f"WBC failed: {out.qp.status}, constraint {out.qp.violation}, primal {out.qp.primal}, dual {out.qp.dual}")
        torque=np.clip(out.torque,self.limits[:,0],self.limits[:,1])
        self.limits_clipped+=int(np.count_nonzero(np.abs(torque-out.torque)>1e-5))
        gate=self.gate.check(torque,now,now,2.5*self.dt)
        if gate:raise RuntimeError(f"Command gate stopped: {gate}")
        self.tick+=1;self.command_count+=1
        result={"timestamp":now,"source":"WBC","mode":self.mode,"sequence":self.command_count,
            "estimate_position":estimate.position.tolist(),"estimate_quaternion_wxyz":estimate.quaternion_wxyz.tolist(),
            "estimate_velocity":estimate.velocity.tolist(),"com":state.com.tolist(),"com_reference":desired_com.tolist(),
            "joint_position":q.tolist(),"joint_velocity":dq.tolist(),"estimated_torso_rotation":state.torso.tolist(),
            "foot_contact":contacts.tolist(),"wbc_status":out.qp.status,"wbc_wall_ms":out.qp.wall_ms,
            "measured_foot_contact":measured_contacts.tolist(),"foot_load":loads.tolist(),
            "wbc_constraint_violation":out.qp.violation,"floating_dynamics_residual":out.dynamics_residual,
            "wbc_objective":out.qp.objective,"wbc_iterations":out.qp.iterations,"wbc_dual_residual":out.qp.dual,
            "mpc_status":self.last_mpc.qp.status if self.last_mpc is not None else "WAIT_CONTACT",
            "mpc_wall_ms":self.last_mpc.qp.wall_ms if self.last_mpc is not None else None,
            "mpc_constraint_violation":self.last_mpc.qp.violation if self.last_mpc is not None else None,
            "mpc_objective":self.last_mpc.qp.objective if self.last_mpc is not None else None,
            "mpc_horizon_steps":25,"mpc_prediction_dt":.04,"command_valid_until":now+2.5*self.dt,
            "torque":torque.tolist(),"force_reference":out.forces.tolist(),"gate_status":gate}
        result["vision_updates"]=self.vision_updates;result["tracking_valid"]=self.tracking_valid
        result["feet"]=state.feet.tolist();result["foot_reference"]=foot_reference.tolist()
        result["planned_contact"]=planned_contacts.tolist()
        result["gait_completed_steps"]=gait_reference.completed_steps if gait_reference is not None else 0
        return torque[self.to_sensor],result
