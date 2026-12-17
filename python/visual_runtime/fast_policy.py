"""Read-only existing FastWalk actor baseline using only the estimated whitelist.

This baseline deliberately reports MPC/WBC as NOT_USED. It establishes export,
joint order and actuator compatibility before constrained whole-body integration.
"""
from collections import deque
import hashlib
import json
import numpy as np
import onnxruntime as ort
import visual_control as native
from scipy.spatial.transform import Rotation
from .controller import StandingController,ROOT


def solve_centroidal_with_retry(mpc,*args):
    """One identical-problem cold retry after native invalid-solve reset."""
    attempts=[]
    for _ in range(2):
        result=mpc.solve(*args)
        attempts.append({'status':result.qp.status,'valid':bool(result.qp.valid),
            'wall_ms':float(result.qp.wall_ms),'violation':float(result.qp.violation)})
        if result.qp.valid:break
    return result,attempts


class FastPolicyBaseline(StandingController):
    def filter_reference(self,position,torque,q,dq,state,contacts,loads,now):
        return position,{}

    def __init__(self,joint_names,effort_limits,dt,target_speed=1.2):
        super().__init__(joint_names,effort_limits,dt)
        self.contact_hold_seconds=0.
        cfg=json.loads((ROOT/"configs/fastwalk_actor.json").read_text())
        # This policy was trained in Lab3/Newton's SDK joint ordering. The
        # older MuJoCo G1_run export uses a DIFFERENT breadth-first order.
        self.actor_names=list(cfg["actor_joint_names"])
        if self.actor_names!=list(joint_names):raise ValueError("FastWalk training/runtime SDK joint order differs")
        self.actor_to_model=np.array([self.model.names.index(n) for n in self.actor_names])
        self.model_to_actor=np.argsort(self.actor_to_model)
        self.actor_nominal=np.array(cfg["nominal_joint_position"],dtype=float)
        self.kp=np.array(cfg["kp"],dtype=float);self.kd=np.array(cfg["kd"],dtype=float)
        self.action_scale=float(cfg["action_scale"]);self.period=float(cfg["phase_period_s"]);self.policy_dt=float(cfg["policy_dt_s"])
        policy=(ROOT/cfg["policy_relative_path"]).resolve()
        if hashlib.sha256(policy.read_bytes()).hexdigest()!=cfg["policy_sha256"]:raise ValueError("Actor weight checksum changed")
        options=ort.SessionOptions();options.intra_op_num_threads=1;options.inter_op_num_threads=1
        self.actor=ort.InferenceSession(str(policy),sess_options=options,providers=["CPUExecutionProvider"])
        if self.actor.get_inputs()[0].shape!=[1,490]:raise ValueError("FastWalk exported observation ABI")
        self.history=deque(maxlen=5);self.action=np.zeros(29);self.joint_target=self.actor_nominal.copy()
        self.command=0.;self.target_speed=float(target_speed);self.last_policy=-1.;self.touchdowns=0;self.previous_contact=np.zeros(2,bool)
        self.last_ground_height=None;self.last_ground_time=-1.
        self.position_limits=self.model.limits()
        self.gate=native.CommandGate(self.position_limits[:,0],self.position_limits[:,1]);self.gate.arm(1,0.)

    def clear_corridor(self,state,now):
        self.corridor_diagnostic={"reason":"tracking_or_map_unavailable"}
        if self.navigation_map is None or not self.tracking_valid or now-self.vision_timestamp>.3:return False
        forward=self.model.rotation(self.model.body_id("pelvis"))[:2,0];forward/=np.linalg.norm(forward)
        lateral=np.array([-forward[1],forward[0]])
        support=self.measured_support.astype(bool)
        if not support.any():
            if self.last_ground_height is None or now-self.last_ground_time>.12:
                self.corridor_diagnostic={"reason":"no_recent_measured_support"};return False
            height=self.last_ground_height
        else:
            height=self.support_points_world[support,2].mean()
            self.last_ground_height=height;self.last_ground_time=now
        for distance in [.4,.6,.8,1.,1.2,1.4,1.6]:
            for side in [-.32,0.,.32]:
                xy=state.com[:2]+distance*forward+side*lateral
                sample=self.navigation_map.surface(float(xy[0]),float(xy[1]),now)
                if not sample.valid or sample.roughness>.04 or abs(sample.height-height)>.035:
                    self.corridor_diagnostic={"reason":"unknown_or_nonflat_support","position":xy.tolist(),"valid":sample.valid,
                        "roughness":sample.roughness,"height_error":float(sample.height-height)}
                    return False
        self.corridor_diagnostic={"reason":"observed_flat_corridor"}
        return True

    def update(self,packet):
        now,q,dq,contacts,loads,raw,estimate,state=self._observe(packet)
        clear=self.clear_corridor(state,now)
        if self.last_policy<0 or now-self.last_policy>=self.policy_dt-1e-9:
            duration=self.policy_dt if self.last_policy<0 else now-self.last_policy;self.last_policy=now
            target=self.target_speed if clear else 0.
            self.command+=np.clip(target-self.command,-1.8*duration,1.2*duration)
            rotation=Rotation.from_quat(estimate.quaternion_wxyz[[1,2,3,0]])
            phase=2*np.pi*(now%self.period)/self.period
            frame=np.concatenate((np.asarray(packet["imu_gyro"])*.2,rotation.inv().apply([0.,0,-1.]),
                [self.command,0.,0.],q[self.actor_to_model]-self.actor_nominal,dq[self.actor_to_model]*.05,
                self.action,[np.sin(phase),np.cos(phase)])).astype(np.float32)
            if not self.history:
                for _ in range(5):self.history.append(frame.copy())
            else:self.history.append(frame)
            history=np.stack(self.history)
            groups=[(0,3),(3,6),(6,9),(9,38),(38,67),(67,96),(96,98)]
            obs=np.concatenate([history[:,a:b].ravel() for a,b in groups])[None,:].astype(np.float32)
            self.action=self.actor.run(None,{"obs":obs})[0][0].astype(float)
            if not np.isfinite(self.action).all():raise ValueError("Nonfinite actor output")
            self.joint_target=self.actor_nominal+self.action_scale*self.action
            left=self.actor_names.index("left_shoulder_roll_joint");right=self.actor_names.index("right_shoulder_roll_joint")
            self.joint_target[left]=max(.45,self.joint_target[left]);self.joint_target[right]=min(-.45,self.joint_target[right])
            self.plan_trace.append({"timestamp":now,"clear_observed_corridor":bool(clear),"velocity_command_mps":self.command,"diagnostic":self.corridor_diagnostic.copy()})
        actor_q=q[self.actor_to_model];actor_dq=dq[self.actor_to_model]
        torque_actor=self.kp*(self.joint_target-actor_q)-self.kd*actor_dq
        torque=np.clip(torque_actor[self.model_to_actor],self.limits[:,0],self.limits[:,1])
        position=np.clip(self.joint_target[self.model_to_actor],self.position_limits[:,0],self.position_limits[:,1])
        position,extra=self.filter_reference(position,torque,q,dq,state,raw,loads,now)
        status=self.gate.check(position,now,now,2.5*self.dt)
        if status:raise RuntimeError(f"Actor baseline command gate stopped: {status}")
        self.touchdowns+=int(np.count_nonzero(raw.astype(bool)&~self.previous_contact)) if now>1 else 0
        self.previous_contact=raw.astype(bool);self.command_count+=1;self.tick+=1
        row={"timestamp":now,"source":"RL_BASELINE","mode":"FAST_WALK" if clear else "OBSERVE_BRAKE",
            "sequence":self.command_count,"estimate_position":estimate.position.tolist(),"estimate_quaternion_wxyz":estimate.quaternion_wxyz.tolist(),
            "estimate_velocity":estimate.velocity.tolist(),"com":state.com.tolist(),"com_reference":None,
            "joint_position":q.tolist(),"joint_velocity":dq.tolist(),"foot_contact":contacts.tolist(),"measured_foot_contact":raw.tolist(),
            "foot_load":loads.tolist(),"wbc_status":"NOT_USED_RL_BASELINE","wbc_wall_ms":0.,"wbc_constraint_violation":None,
            "floating_dynamics_residual":None,"mpc_status":"NOT_USED_RL_BASELINE","mpc_wall_ms":None,"mpc_constraint_violation":None,
            "torque":None,"predicted_pd_torque":torque.tolist(),"actuator_mode":"position_with_implicit_pd", "command_position":position.tolist(),
            "gate_status":status,"vision_updates":self.vision_updates,"tracking_valid":self.tracking_valid,
            "feet":state.feet.tolist(),"foot_reference":state.feet.tolist(),"foot_reference_valid":False,
            "planned_contact":contacts.tolist(),"gait_completed_steps":self.touchdowns,"velocity_command_mps":self.command,
            "joint_target":self.joint_target[self.model_to_actor].tolist()}
        row.update(extra)
        return position[self.to_sensor],row


class FastWbcAdapter(FastPolicyBaseline):
    """Policy references, actual centroidal MPC and native floating-base WBC."""
    def centroidal_reference(self,state,contacts,now):
        if getattr(self,'centroidal_model','point_contacts')!='point_contacts':self.centroidal=None
        self.centroidal_model='point_contacts'

        n=12;dt=.06;period=self.period
        forward=self.model.rotation(self.model.body_id("pelvis"))[:,0].copy();forward[2]=0.;forward/=np.linalg.norm(forward)
        lateral=np.array([-forward[1],forward[0],0.]);velocity=forward*self.command
        ground=self.last_ground_height if self.last_ground_height is not None else float(state.feet[:,2].min())
        feet=np.tile(state.feet.reshape(-1),(n,1));schedule=np.zeros((n,2),np.int32)
        horizon=np.arange(n)*dt
        for side in range(2):
            phase=(now/period+side*.5)%1.;landing=(1.-phase)*period
            if not contacts[side] and phase<.12:landing=0.
            schedule[:,side]=((now/period+horizon/period+side*.5)%1.<.56)
            if landing<=horizon[-1]:
                desired=state.com+velocity*(landing+.5*.56*period)+lateral*(.115 if side==0 else -.115);desired[2]=ground
                if getattr(self,'braking_capture_steps',False):
                    # Capture-point feedback follows the existing MPC
                    # balance/footstep law, with estimated CoM and an observed
                    # patch replacing the sibling module's simulator inputs.
                    omega=np.sqrt(9.81/max(.3,state.com[2]-ground))
                    desired[:2]+=state.velocity[:2]/omega+.5*landing*state.velocity[:2]
                candidate=self.navigation_map.foothold(desired,now,.12,.17,.085) if self.navigation_map is not None else None
                if candidate is None or not candidate.valid:
                    if self.command>.1 and state.velocity[:2].dot(state.velocity[:2])>.01:
                        raise RuntimeError("No observed support for a future fast step")
                    return np.zeros(3),{"mpc_status":"WAIT_FOR_VISUAL_SUPPORT","mpc_constraint_violation":None,"mpc_wall_ms":None}
                feet[horizon>=landing,3*side:3*side+3]=candidate.position
        schedule[0]=contacts
        if self.centroidal is None or now-self.last_centroidal>=.04-1e-9 or not np.array_equal(contacts,self.centroidal_contact):
            momentum=self.model.angular_momentum()/state.mass
            result,attempts=solve_centroidal_with_retry(self.dynamic_mpc,state.com,state.velocity,momentum,state.mass,velocity,float(ground),feet,schedule)
            if not result.qp.valid:
                self.failure={"timestamp":now,"status":result.qp.status,"centroidal":True,"com":state.com.tolist(),
                    "velocity":state.velocity.tolist(),"angular_momentum_per_mass":momentum.tolist(),"mass":state.mass,
                    "ground":float(ground),"target_velocity":velocity.tolist(),"foot_plan":feet.tolist(),"contact_plan":schedule.tolist(),"solver_attempts":attempts}
                raise RuntimeError(f"Centroidal MPC failed: {result.qp.status}")
            self.centroidal=result;self.last_centroidal=now;self.centroidal_contact=contacts.copy()
            self.centroidal_foot_positions=feet[0].reshape(2,3).copy()
            self.mpc_solver_attempts=attempts
            self.plan_trace.append({"timestamp":now,"component":"centroidal_mpc","contact_plan":schedule.tolist(),"foot_plan":feet.tolist(),
                "solver_status":result.qp.status,"solver_attempts":attempts,"objective":result.qp.objective,"force_reference":result.forces[0].tolist()})
        result=self.centroidal
        acceleration=result.next_acceleration.copy();acceleration[:2]=np.clip(acceleration[:2],-2.,2.)
        return acceleration,{"mpc_status":result.qp.status,"mpc_active":True,"mpc_wall_ms":sum(a['wall_ms'] for a in self.mpc_solver_attempts),
            "mpc_solver_attempts":self.mpc_solver_attempts,
            "mpc_constraint_violation":result.qp.violation,"mpc_objective":result.qp.objective,"mpc_reference_timestamp":self.last_centroidal,
            "mpc_horizon_steps":n,"mpc_prediction_dt":dt,"com_reference":result.position[1].tolist(),"mpc_contact_forces":result.forces[0].tolist()}

    def planned_contacts(self,position,q,dq,state,contacts,loads,now):
        phase=(now%self.period)/self.period
        schedule=np.array([phase<.56,(phase+.5)%1.<.56],dtype=np.int32)
        planned=contacts*schedule
        # Late touchdowns retain measured support. Airborne contact is never invented.
        if not planned.any() and contacts.any():planned=contacts.copy()
        return planned

    def filter_reference(self,position,torque,q,dq,state,contacts,loads,now):
        if not hasattr(self,"policy_wbc"):
            self.policy_wbc=native.WholeBodyController(self.model,self.nominal,self.dt,self.limits)
        kp=self.kp[self.model_to_actor];kd=self.kd[self.model_to_actor]
        desired=kp*(position-q-self.dt*dq)-kd*dq
        feedforward=np.asarray(getattr(self,'reference_torque_feedforward',np.zeros(29)),dtype=float)
        if feedforward.shape!=(29,) or not np.isfinite(feedforward).all():raise ValueError('Reference torque feedforward schema')
        desired+=feedforward
        planned=self.planned_contacts(position,q,dq,state,contacts,loads,now)
        acceleration,mpc_info=self.centroidal_reference(state,planned,now)
        momentum_rate=np.asarray(mpc_info.get('mpc_angular_momentum_rate_reference',[0.,0.,0.]))
        output=self.policy_wbc.project_policy(desired,acceleration,planned,loads,kp*self.dt**2+kd*self.dt,getattr(self,"joint_velocity_damper_gain",0.),getattr(self,"vertical_com_weight",25.),self.contact_patch_masks,getattr(self,"joint_preview_horizon",0.),getattr(self,"joint_preview_margin",.02),getattr(self,"horizontal_com_weight",25.),getattr(self,"hard_contact_translation",False),getattr(self,"policy_torque_weight",100.),momentum_rate,getattr(self,"centroidal_moment_weight",0.),getattr(self,"upright_weight",0.),getattr(self,"joint_policy_weights",np.empty(0)))
        if not output.qp.valid:
            self.failure={"timestamp":now,"status":output.qp.status,"violation":output.qp.violation,
                "q":q.tolist(),"dq":dq.tolist(),"contacts":contacts.tolist(),"planned_contacts":planned.tolist(),
                "contact_patch_masks":self.contact_patch_masks.tolist(),
                "joint_preview_horizon":getattr(self,"joint_preview_horizon",0.),"joint_preview_margin":getattr(self,"joint_preview_margin",.02),
                "horizontal_com_weight":getattr(self,"horizontal_com_weight",25.),"vertical_com_weight":getattr(self,"vertical_com_weight",25.),
                "joint_velocity_damper_gain":getattr(self,"joint_velocity_damper_gain",0.),"control_dt_s":self.dt,
                "joint_reference":position.tolist(),"generalized_velocity":self.model.generalized_velocity().tolist(),
                "hard_contact_translation":getattr(self,"hard_contact_translation",False),
                "policy_torque_weight":getattr(self,"policy_torque_weight",100.),
                "angular_momentum_rate_reference":momentum_rate.tolist(),"centroidal_moment_weight":getattr(self,"centroidal_moment_weight",0.),"upright_weight":getattr(self,"upright_weight",0.),
                "desired_torque":desired.tolist(),"measured_load":loads.tolist(),"com_acceleration":acceleration.tolist(),
                "joint_policy_weights":getattr(self,"joint_policy_weights",np.ones(29)).tolist(),
                "reference_torque_feedforward":feedforward.tolist(),
                "estimate_position":self.estimator.state().position.tolist(),"estimate_quaternion_wxyz":self.estimator.state().quaternion_wxyz.tolist(),
                "estimate_velocity":self.estimator.state().velocity.tolist(),"implicit_gain":(kp*self.dt**2+kd*self.dt).tolist()}
            raise RuntimeError(f"Fast WBC projection failed: {output.qp.status}; residual={output.qp.violation}")
        violation=float(np.maximum(self.limits[:,0]-output.torque,output.torque-self.limits[:,1]).max())
        if violation>1e-5:raise RuntimeError("WBC actuator constraint exceeds numerical roundoff")
        safe=np.clip(output.torque,self.limits[:,0],self.limits[:,1])
        extra={"source":"RL_REFERENCE_WBC","wbc_status":output.qp.status,"wbc_wall_ms":output.qp.wall_ms,
            "wbc_constraint_violation":output.qp.violation,"floating_dynamics_residual":output.dynamics_residual,
            "wbc_objective":output.qp.objective,"wbc_iterations":output.qp.iterations,"force_reference":output.forces.tolist(),
            "force_contact_points_world":output.force_positions.tolist(),
            "contact_patch_masks":self.contact_patch_masks.tolist(),"contact_support_selection":self.contact_support_diagnostic,
            "soft_velocity_damper_slack_radps":output.velocity_damper_slack.tolist(),
            "hard_contact_translation":getattr(self,"hard_contact_translation",False),
            "joint_reference":position.tolist(),"model_acceleration":output.acceleration.tolist(),
            "predicted_qp_torque":output.torque.tolist(),"policy_torque_projection_norm":float(np.linalg.norm(output.torque-desired)),
            "mpc_status":"NOT_USED_DEVELOPMENT_STAGE","actuator_mode":"torque", "command_position":None,"torque":safe.tolist(),
            "planned_contact":planned.tolist(),"gate_roundoff_clip_max":max(0.,violation)}
        extra['reference_torque_feedforward']=feedforward.tolist()
        extra.update(mpc_info)
        if mpc_info.get("mpc_active"):extra["source"]="RL_REFERENCE_CENTROIDAL_MPC_WBC"
        return safe,extra
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.gate=native.CommandGate(self.limits[:,0],self.limits[:,1]);self.gate.arm(1,0.)
        self.dynamic_mpc=native.CentroidalMpc(12,.06);self.centroidal=None;self.last_centroidal=-1.;self.centroidal_contact=np.zeros(2,np.int32)

