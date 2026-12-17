"""Original depth MoE -> original named PD references on the physical G1 asset.

The sole owner is this controller. The original network remains unmodified;
plant/backend, IMU estimation and optional vendor reference clipping are logged.
"""
import numpy as np
import visual_control as native
from .controller import StandingController
from .instinct_moe import OfficialMoePolicy


class OfficialMoeController(StandingController):
    def __init__(self,joint_names,effort_limits,dt,speed=.6,seed=702,joint_limits=False):
        super().__init__(joint_names,effort_limits,dt)
        self.policy=OfficialMoePolicy(self.model.names,seed=seed)
        self.position_limits=self.model.limits()
        self.gate=native.CommandGate(self.position_limits[:,0],self.position_limits[:,1]);self.gate.arm(1,0.)
        self.joint_target=self.policy.initial_joint_position.copy();self.last_policy=-1.
        self.speed=float(speed);self.reference_limits=bool(joint_limits)
        self.previous_contact=np.zeros(2,bool);self.touchdowns=0;self.contact_hold_seconds=0.

    def consume_depth(self,depth,timestamp,sequence):self.policy.consume_depth(depth,timestamp,sequence)

    def update(self,packet):
        now,q,dq,contacts,loads,raw,estimate,state=self._observe(packet)
        if self.last_policy<0 or now-self.last_policy>=.02-1e-9:
            self.last_policy=now
            torso=self.model.torso();rotation=self.model.rotation(torso)
            gyro=rotation.T@(self.model.jacobian(torso,self.model.body_position(torso),True)@self.model.generalized_velocity())
            target,policy_row=self.policy.infer(now,q,dq,gyro,rotation.T@np.array([0.,0.,-1.]),[self.speed,0.,0.])
            self.raw_target=target.copy()
            if self.reference_limits:
                middle=self.position_limits.mean(axis=1);half=.45*np.diff(self.position_limits,axis=1)[:,0]
                target=np.clip(target,middle-half,middle+half)
            self.joint_target=target
            policy_row['sent_joint_target']=target.tolist();policy_row['reference_limit_profile']='original_asset_0.9_soft_limits' if self.reference_limits else 'unmodified_reference'
            self.plan_trace.append(policy_row)
        status=self.gate.check(self.joint_target,now,now,2.5*self.dt)
        if status:raise RuntimeError('Original MoE physical joint-reference gate: '+str(status))
        self.touchdowns+=int(np.count_nonzero(raw.astype(bool)&~self.previous_contact)) if now>1. else 0
        self.previous_contact=raw.astype(bool);self.tick+=1;self.command_count+=1
        row={'timestamp':now,'source':'OFFICIAL_INSTINCT_MJ_MOE','mode':'VISUAL_MOE','sequence':self.command_count,
            'estimate_position':estimate.position.tolist(),'estimate_quaternion_wxyz':estimate.quaternion_wxyz.tolist(),
            'estimate_velocity':estimate.velocity.tolist(),'joint_position':q.tolist(),'joint_velocity':dq.tolist(),
            'com':state.com.tolist(),'com_reference':None,'feet':state.feet.tolist(),'foot_reference':state.feet.tolist(),
            'foot_reference_valid':False,'foot_contact':contacts.tolist(),'measured_foot_contact':raw.tolist(),
            'foot_load':loads.tolist(),'gait_completed_steps':self.touchdowns,'planned_contact':contacts.tolist(),
            'velocity_command_mps':self.speed,'joint_target':self.joint_target.tolist(),'command_position':self.joint_target.tolist(),
            'actuator_mode':'position_with_original_named_implicit_pd','torque':None,'gate_status':status,
            'wbc_status':'NOT_USED_OFFICIAL_MOE','wbc_wall_ms':0.,'wbc_constraint_violation':None,
            'mpc_status':'NOT_USED_OFFICIAL_MOE','mpc_wall_ms':None,'mpc_constraint_violation':None,
            'floating_dynamics_residual':None,'vision_updates':self.vision_updates,'tracking_valid':self.tracking_valid}
        return self.joint_target[self.to_sensor],row
