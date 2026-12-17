"""One visual estimator/map and the user's unmodified G1_run reference -> PD."""
import numpy as np
from .controller import StandingController
from .fast_policy import FastPolicyBaseline
from .g1_run_policy import G1RunReference


class G1RunController(StandingController):
    clear_corridor = FastPolicyBaseline.clear_corridor

    def __init__(self,joint_names,effort_limits,dt,target_speed=1.2):
        super().__init__(joint_names,effort_limits,dt)
        self.reference = G1RunReference(self.model.names)
        if abs(dt-self.reference.physics_dt)>1e-9:raise ValueError('G1_run original explicit-PD period is 5ms')
        if not 0 <= target_speed <= self.reference.config.command_range['lin_vel_x'][1]:
            raise ValueError('Requested speed outside original G1_run command range')
        from simulation.imu_attitude_adapter import ImuAttitudeAdapter
        self.attitude = ImuAttitudeAdapter()
        self.contact_hold_seconds=0.
        self.joint_target=self.reference.nominal_position_model.copy()
        self.target_speed=float(target_speed);self.command=0.;self.policy_lateral=0.;self.policy_yaw=0.;self.last_policy=-1.
        self.last_ground_height=None;self.last_ground_time=-1.
        self.previous_contact=np.zeros(2,bool);self.touchdowns=0

    def update(self,packet):
        now,q,dq,contacts,loads,raw,estimate,state=self._observe(packet)
        self.attitude.update(now,packet['imu_gyro'],packet['imu_acc'])
        clear=bool(self.walk_enabled and self.clear_corridor(state,now))
        # Preserve the source loop's ordering: previous target PD, then policy,
        # then the physical step. The new target starts on the following tick.
        raw_torque=self.reference.kp_model*(self.joint_target-q)-self.reference.kd_model*dq
        torque=np.clip(raw_torque,self.limits[:,0],self.limits[:,1])
        applied_target=self.joint_target.copy()
        if self.last_policy<0 or now-self.last_policy>=self.reference.policy_dt-1e-9:
            duration=self.reference.policy_dt if self.last_policy<0 else now-self.last_policy
            self.last_policy=now
            target=self.target_speed if clear else 0.
            target_lateral=getattr(self,'lateral_command',0.) if clear else 0.
            target_yaw=getattr(self,'yaw_command',0.)
            tau=getattr(self,'command_time_constant_s',0.)
            alpha=1.-np.exp(-duration/tau) if tau>0 else 1.
            slew=float(self.reference.config.gamepad_slew_rate[0])*duration
            self.command+=float(np.clip(alpha*(target-self.command),-slew,slew))
            lateral_slew=float(self.reference.config.gamepad_slew_rate[1])*duration
            self.policy_lateral+=float(np.clip(alpha*(target_lateral-self.policy_lateral),-lateral_slew,lateral_slew))
            yaw_slew=float(self.reference.config.gamepad_slew_rate[2])*duration
            self.policy_yaw+=float(np.clip(alpha*(target_yaw-self.policy_yaw),-yaw_slew,yaw_slew))
            frame=self.reference.sample(now,q,dq,self.attitude.rotation.as_matrix(),packet['imu_gyro'],[self.command,self.policy_lateral,self.policy_yaw])
            self.joint_target=frame.position.copy()
            self.plan_trace.append({'timestamp':now,'source':frame.source,'clear_observed_corridor':clear,
                'velocity_command_mps':self.command,'diagnostic':getattr(self,'corridor_diagnostic',{}).copy(),
                'actor_input':frame.observation.tolist(),'raw_action':self.reference.action.tolist(),
                'next_joint_target':self.joint_target.tolist()})
        status=self.gate.check(torque,now,now,2.5*self.dt)
        if status:raise RuntimeError('G1_run torque gate stopped: '+str(status))
        self.touchdowns+=int(np.count_nonzero(raw.astype(bool)&~self.previous_contact)) if now>1. else 0
        self.previous_contact=raw.astype(bool);self.tick+=1;self.command_count+=1
        row={'timestamp':now,'source':self.reference.source+'_ORIGINAL_PD','mode':'G1_RUN' if clear else 'OBSERVE_BRAKE',
            'sequence':self.command_count,'estimate_position':estimate.position.tolist(),
            'estimate_quaternion_wxyz':estimate.quaternion_wxyz.tolist(),'estimate_velocity':estimate.velocity.tolist(),
            'com':state.com.tolist(),'com_reference':None,'joint_position':q.tolist(),'joint_velocity':dq.tolist(),
            'foot_contact':contacts.tolist(),'measured_foot_contact':raw.tolist(),'foot_load':loads.tolist(),
            'mpc_status':'NOT_USED_G1_RUN_ORIGINAL','mpc_wall_ms':None,'mpc_constraint_violation':None,
            'wbc_status':'NOT_USED_G1_RUN_ORIGINAL','wbc_wall_ms':0.,'wbc_constraint_violation':None,
            'floating_dynamics_residual':None,'actuator_mode':'torque','torque':torque.tolist(),
            'unclipped_pd_torque':raw_torque.tolist(),'applied_joint_target':applied_target.tolist(),
            'joint_target':self.joint_target.tolist(),'gate_status':status,'vision_updates':self.vision_updates,
            'tracking_valid':self.tracking_valid,'feet':state.feet.tolist(),'foot_reference':state.feet.tolist(),
            'foot_reference_valid':False,'planned_contact':contacts.tolist(),'gait_completed_steps':self.touchdowns,
            'velocity_command_mps':self.command,'lateral_command_mps':self.policy_lateral,'yaw_command_radps':self.policy_yaw,'clear_observed_corridor':clear}
        return torque[self.to_sensor],row
