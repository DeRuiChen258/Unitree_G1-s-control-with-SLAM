"""Original case execution with observed positions; no replacement gait/control."""
import numpy as np
from collections import deque
import visual_navigation as navigation
from scipy.spatial.transform import Rotation
from .controller import StandingController
from .original_case_executor import OriginalCaseExecutor
from .original_case_sequence import OriginalCaseStairSequence
from .wbc_source_reference import source_posture
from .mpc_project_control import MpcProjectControl
from .terrain_geometry import DepthEdge


class OriginalCaseVisionController(StandingController):
    def __init__(self,names,limits,dt,model_path=None,landing_forward_offset_m=0.,dynamic_landing_compensation=False,landing_offset_priors_m=None,landing_context_offsets_m=None,lateral_terrain_alignment=False,lateral_reference_offsets_by_side_m=None,geometric_support_preview=False,same_foot_alignment=False,touchdown_height_bias_m=0.,lane_transfer=None,entry_only=False,second_trim_m=None):
        super().__init__(names,limits,dt,model_path)
        self.contact_hold_seconds=0.;self.nominal_case=source_posture(self.model.names)
        self.case_executor=OriginalCaseExecutor(self.model.names,self.limits,dt,model_path)
        self.terrain_task=OriginalCaseStairSequence(dt,self.model.names,self.case_executor,landing_forward_offset_m,dynamic_landing_compensation,landing_offset_priors_m,landing_context_offsets_m,lateral_terrain_alignment,lateral_reference_offsets_by_side_m,geometric_support_preview,same_foot_alignment,touchdown_height_bias_m,lane_transfer,entry_only,second_trim_m)
        self.camera_proprio_history=deque(maxlen=201)
        self.mpc_project=MpcProjectControl(self.model.names)
        self.task_complete=False;self.arrival_since=None;self.goal_distance=None

    def consume_vision(self,result,now):
        if result is None:return
        timestamp=float(result['timestamp'])
        if timestamp<=self.vision_timestamp:return
        if not np.isfinite(timestamp) or timestamp>now:raise ValueError('Future/nonfinite terrain observation')
        snapshot=result.get('terrain_map_snapshot')
        if snapshot is not None:
            if not isinstance(snapshot,navigation.NavigationMap):raise ValueError('Terrain snapshot type')
            self.navigation_map=snapshot
        if result.get('precise_terrain_edges',False):
            self.terrain_task.depth_edges=tuple(DepthEdge.from_record(edge) for edge in result['terrain_depth_edges'])
            self.terrain_task.lateral_depth_edges=tuple(DepthEdge.from_record(edge) for edge in result.get('terrain_lateral_edges',()))
            self.terrain_task.require_depth_edges=True
            if self.camera_proprio_history:
                sample=min(self.camera_proprio_history,key=lambda s:abs(s['timestamp']-timestamp))
                if abs(sample['timestamp']-timestamp)<self.dt*.25:
                    update=self.terrain_task.observe_landing_geometry(sample,now)
                    if update is not None:self.plan_trace.append(update)
        # Source motion uses its own proprioceptive state. SLAM remains an
        # independently recorded perception result, not a second pose writer.
        self.vision_timestamp=timestamp;self.vision_updates+=1
        self.tracking_valid=bool(result['valid'] and 0<=now-timestamp<=.5)
        self.vision={'timestamp':timestamp,'valid':bool(result['valid'])}

    def update(self,packet):
        now,q,dq,contacts,loads,raw,estimate,state=self._observe(packet)
        self.camera_proprio_history.append({'timestamp':now,'feet':state.feet.copy(),
            'up':np.array([r[2,2] for r in state.foot_rotation]),'loads':loads.copy(),'contacts':raw.copy()})
        self.case_executor.set_observation(estimate.position,estimate.quaternion_wxyz,estimate.velocity,packet['imu_gyro'],q,dq)
        yaw=Rotation.from_quat(np.asarray(estimate.quaternion_wxyz)[[1,2,3,0]]).as_matrix()
        if yaw[2,2]<np.cos(.7):raise RuntimeError('Original case estimated tilt stop')
        fresh=bool(0<=now-self.vision_timestamp<=.5)
        selected=self.mpc_project.request_walk(now,estimate,q,dq,packet['imu_gyro'],raw,state)
        if selected.skill!='walk' and self.terrain_task.started:
            raise RuntimeError('Original MPC scheduler stopped stair execution: '+selected.skill)
        direction=self.model.rotation(self.model.body_id('pelvis'))[:2,0]
        before=len(self.terrain_task.decisions);position_before=len(self.terrain_task.position_updates)
        ref,diagnostic=self.terrain_task.update(state,self.model,raw,loads,self.navigation_map,now,
            fresh and selected.skill=='walk',direction,self.goal_distance,state.feet)
        diagnostic.pop('planned_contacts',None)
        if ref is None:self.case_executor.standing(state,self.nominal_case,raw,loads,now)
        for decision in self.terrain_task.decisions[before:]:self.plan_trace.append({'component':'original_case_visual_goal',**decision})
        for decision in self.terrain_task.position_updates[position_before:]:
            self.plan_trace.append({'component':'original_case_visual_position_update',**decision})
        command=self.case_executor.command();qp=self.case_executor.qp
        status=self.gate.check(command,now,now,2.5*self.dt)
        if status:raise RuntimeError(f'Original case command gate stopped: {status}')
        self.command_count+=1;self.tick+=1
        # Original StairCourse stair-stage exit: clock >= end_time + .4,
        # measured double support and velocity norm < .08. Vision supplies
        # terrain only; a green pixel/goal distance cannot end an action.
        self.task_complete=bool(self.terrain_task.floor_tail_queued and self.terrain_task.gait is not None
            and self.terrain_task.gait.engine.clock>=self.terrain_task.gait.engine.end_time+.4
            and raw.all() and np.linalg.norm(state.velocity)<.08)
        local_error=None
        if self.terrain_task.gait is not None:
            expected=self.terrain_task.gait._local(state.feet)
            actual=np.array([self.case_executor.robot.sole(body) for body in self.case_executor.robot.feet])
            local_error=float(np.max(abs(expected-actual)))
            if local_error>1e-5:raise RuntimeError('Original case own-FK/visual frame mismatch')
        row={'timestamp':now,'sequence':self.command_count,'mode':'ORIGINAL_CASE_VISUAL','source':'UNCHANGED_WHOLE_BODY_CONTROL_CASE',
            'estimate_position':estimate.position.tolist(),'estimate_quaternion_wxyz':estimate.quaternion_wxyz.tolist(),
            'estimate_velocity':estimate.velocity.tolist(),'com':state.com.tolist(),'joint_position':q.tolist(),'joint_velocity':dq.tolist(),
            'measured_foot_contact':raw.tolist(),'foot_contact':raw.tolist(),'foot_load':loads.tolist(),'feet':state.feet.tolist(),
            'foot_reference':ref.feet.tolist() if ref is not None else state.feet.tolist(),'foot_reference_valid':ref is not None,
            'foot_rotation_reference':[r.tolist() for r in ref.rotation] if ref is not None else None,
            'gait_completed_steps':ref.completed_steps if ref is not None else 0,'terrain_task':diagnostic,
            'vision_updates':self.vision_updates,'tracking_valid':self.tracking_valid,'goal_distance_m':self.goal_distance,
            'gate_status':status,'torque':command.tolist(),'actuator_mode':'torque','command_position':None,
            'wbc_status':'Successful return' if qp.get('status_val') in [1,2] else qp.get('status','NO_SOURCE_QP'),
            'source_wbc_status':qp.get('status'),'wbc_constraint_violation':qp.get('constraint_violation'),
            'floating_dynamics_residual':qp.get('floating_dynamics_residual'),'wbc_wall_ms':qp.get('wall_ms'),
            'mpc_active':False,'mpc_status':'ORIGINAL_CASE_PREVIEW_ONLY','source_preview_optimization':ref is not None,
            'original_case_execution':True,'native_mpc_wbc_replacement':False,'own_case_fk_error_m':local_error,
            'mpc_project_scheduler_active':True,'mpc_project_skill':selected.skill,
            'mpc_project_source':str(self.mpc_project.source),'vision_role':'TERRAIN_GEOMETRY_ONLY',
            'visual_pose_control_feedback':False,
            'task_complete':self.task_complete,'full_system_acceptance':False}
        return command[self.to_sensor],row
