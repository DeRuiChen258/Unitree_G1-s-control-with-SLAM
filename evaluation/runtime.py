"""Independent evaluator; outputs are written to evidence only, never to the controller."""
import numpy as np


def tensor(value):return value.torch if hasattr(value,"torch") else value


class GroundTruthEvaluator:
    def __init__(self,robot,output=None,mirror_json=True):
        from visual_runtime.evidence import RecordStream
        self.robot=robot;self.trace=RecordStream(output,mirror_json=mirror_json) if output is not None else []
        self.samples=0;self.max_tilt=0.;self.min_height=float("inf")
        self.masses=tensor(robot.data.body_mass)[0].cpu().numpy()
        self.foot_ids=[robot.body_names.index(n) for n in ["left_ankle_roll_link","right_ankle_roll_link"]]
        # Read the forces used by the integrator, independently of Lab's
        # approximate implicit-PD telemetry. Explicit motor effort is applied
        # through qfrc_applied; implicit drives contribute qfrc_actuator.
        from isaaclab_newton.physics.newton_manager import NewtonManager
        self.solver=NewtonManager._solver;model=NewtonManager.get_model()
        starts=model.joint_qd_start.numpy();mapping=self.solver.mjc_dof_to_newton_dof.numpy()[0]
        inverse={int(dof):i for i,dof in enumerate(mapping) if dof>=0}
        self.torque_columns=[]
        for name in robot.joint_names:
            matches=[i for i,label in enumerate(model.joint_label) if label.rsplit("/",1)[-1]==name]
            if len(matches)!=1 or int(starts[matches[0]]) not in inverse:raise ValueError("Independent actuator mapping: "+name)
            self.torque_columns.append(inverse[int(starts[matches[0]])])
        from .joints import JointLimitAudit
        from pathlib import Path
        import yaml
        acceptance=yaml.safe_load((Path(__file__).resolve().parents[1]/"configs/acceptance.yaml").read_text())
        self.joint_audit=JointLimitAudit(robot.joint_names,
            tensor(robot.data.joint_pos_limits)[0].cpu().numpy(),
            tensor(robot.data.joint_vel_limits)[0].cpu().numpy(),
            tensor(robot.data.joint_effort_limits)[0].cpu().numpy(),
            acceptance["physics_thresholds"]["joint_position_tolerance_rad"])
        if output is not None:
            from pathlib import Path
            import json
            Path(output).with_suffix(".torque_schema.json").write_text(json.dumps({
                "source":"Actual MJWarp qfrc_actuator + qfrc_applied at the completed physics step",
                "joint_order":list(robot.joint_names),"mujoco_dof_columns":self.torque_columns,
                "position_limits_rad":self.joint_audit.position.tolist(),
                "velocity_limits_radps":self.joint_audit.velocity.tolist(),
                "effort_limits_Nm":self.joint_audit.effort.tolist(),
                "limit_numeric_tolerances_position_velocity_effort":self.joint_audit.tolerances.tolist(),
                "scope":"Only actuator generalized forces; excludes passive and constraint forces. No external joint-force writer is installed.",
                "lab_reported_pd_torque":"Approximate Lab telemetry; not used as actual torque"},indent=2))

    def sample(self, timestamp):
        robot=self.robot
        p=tensor(robot.data.root_pos_w)[0].cpu().numpy()
        q=tensor(robot.data.root_quat_w)[0].cpu().numpy() # Isaac Lab3 XYZW
        # Rotation vertical projection from the evaluator's quaternion only.
        tilt=float(np.arccos(np.clip(1-2*(q[0]**2+q[1]**2),-1,1)))
        self.samples+=1;self.max_tilt=max(self.max_tilt,tilt);self.min_height=min(self.min_height,float(p[2]))
        links=tensor(robot.data.body_link_pos_w)[0,self.foot_ids].cpu().numpy()
        # Independent, signed pelvis-lateral separation: a crossing cannot be
        # hidden by taking the unsigned distance between the two feet.
        yaw=np.arctan2(2*(q[3]*q[2]+q[0]*q[1]),1-2*(q[1]**2+q[2]**2))
        separation=float((links[0]-links[1])@np.array([-np.sin(yaw),np.cos(yaw),0.]))
        rotation=tensor(robot.data.body_link_quat_w)[0,self.foot_ids].cpu().numpy()
        offset=np.tile([.035,0.,-.035],(2,1));v=rotation[:,:3]
        feet=links+offset+2*(rotation[:,3,None]*np.cross(v,offset)+np.cross(v,np.cross(v,offset)))
        joint_position=tensor(robot.data.joint_pos)[0].cpu().numpy()
        joint_velocity=tensor(robot.data.joint_vel)[0].cpu().numpy()
        torque=(self.solver.mjw_data.qfrc_actuator.numpy()[0,self.torque_columns]
                +self.solver.mjw_data.qfrc_applied.numpy()[0,self.torque_columns])
        self.joint_audit.sample(timestamp,joint_position,joint_velocity,torque)
        self.trace.append({"timestamp":float(timestamp),"base_position":p.tolist(),"base_quaternion_xyzw":q.tolist(),"tilt_rad":tilt,
            "body_com_position_world":tensor(robot.data.body_com_pos_w)[0].cpu().numpy().tolist(),
            "robot_com_world":np.average(tensor(robot.data.body_com_pos_w)[0].cpu().numpy(),axis=0,weights=self.masses).tolist(),
            "foot_position_world":feet.tolist(),"joint_position":joint_position.tolist(),
            "ankle_position_world":links.tolist(),"signed_lateral_ankle_separation_m":separation,
            "joint_velocity":joint_velocity.tolist(),"actual_actuator_torque":torque.tolist(),
            "lab_reported_pd_torque":tensor(robot.data.applied_torque)[0].cpu().numpy().tolist()})

    def summary(self):
        return {"samples":self.samples,"max_tilt_rad":self.max_tilt if self.samples else None,
                "minimum_base_height":self.min_height if self.samples else None,"joint_limits":self.joint_audit.summary()}
