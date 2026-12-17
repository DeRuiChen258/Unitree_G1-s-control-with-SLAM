"""Semantic mission orchestration; receives no simulator, layout or seed."""
import numpy as np
from scipy.spatial.transform import Rotation
import visual_behavior as behavior
import visual_control as native
from .controller import StandingController
from .swing_orientation import SwingOrientationReference


def angle(value):return float(np.arctan2(np.sin(value),np.cos(value)))


class MissionController(StandingController):
    def __init__(self,joint_names,effort_limits,dt,instruction="reach_green",model_path=None):
        super().__init__(joint_names,effort_limits,dt,model_path)
        self.behavior=behavior.Planner();self.behavior.start(instruction)
        self.instruction=instruction;self.decision=None;self.task_complete=False
        self.torso_reference=np.eye(3);self.last_path_valid=False;self.heading_error=0.;self.support_delta=0.
        self.torso_target=np.eye(3);self.pelvis_reference=np.eye(3)
        self.goal_memory=None;self.target_memory=None;self.behavior_transitions=[];self.previous_behavior=None
        self.pick=None
        self.cup_memory=None
        self.swing_reference=SwingOrientationReference(self.dt,.01)

    def adapt_swing_orientation(self,reference,state,rotations,now):
        return self.swing_reference.update(self.model,state,reference,rotations,now,self.plan_trace)

    def reachable_shift(self,state,stance,pelvis_rotation):
        foot=state.feet[stance];R=state.foot_rotation[stance]
        relative=R.T@(state.com-foot)
        offsets=list(dict.fromkeys([float(np.clip(relative[0],-.05,.05)),-.05,-.02,0.,.02]))
        heights=[0.,-.02,.02,-.04,.04,-.06,.06,-.08,-.10]
        laterals=list(dict.fromkeys([float(np.clip(relative[1],-.0135,.0135)),0.,-.0135,.0135]))
        support=np.zeros(2,np.int32);support[stance]=1
        faces=native.support_polygon(state.feet,state.foot_rotation,support)
        best=None;cost=float("inf")
        for offset in offsets:
            for lateral in laterals:
                for height in heights:
                    goal=foot+R@np.array([offset,lateral,0.]);goal[2]=state.com[2]+height
                    if np.max(faces[:,:2]@goal[:2]-faces[:,2])>=-.006:continue
                    result=self.model.stance_ik(goal,state.feet,state.foot_rotation,pelvis_rotation)
                    if result.valid:
                        torso_tilt=np.arccos(np.clip(result.torso[2,2],-1,1));pelvis_tilt=np.arccos(np.clip(result.pelvis[2,2],-1,1))
                        # Prefer enough lateral reserve for measured tracking
                        # error. A marginally more upright pelvis is not worth
                        # putting the CoM beside the single-support boundary.
                        candidate=5*(torso_tilt**2+pelvis_tilt**2)+2*height**2+.2*offset**2+.02*(lateral/.014)**2
                        if candidate<cost:cost=candidate;best=(goal.copy(),result)
        return best if best is not None else (None,None)

    def feedback(self,state,now,ready):
        f=behavior.Feedback();f.now=now;f.position=state.com;f.speed=float(np.linalg.norm(state.velocity))
        f.vision_age=max(0.,now-self.vision_timestamp);f.tracking=self.tracking_valid
        f.stance=bool(self.measured_support.all());f.gait_ready=ready
        f.heading_error=self.heading_error;f.support_delta=self.support_delta;f.path_valid=self.last_path_valid
        rotation=self.model.rotation(self.model.body_id("pelvis"));f.tilt=float(np.arccos(np.clip(rotation[2,2],-1,1)))
        if self.vision:
            if self.vision.get("goal_visible"):self.goal_memory=(self.vision_timestamp,np.array(self.vision["goal_position"]))
            if self.vision.get("map_changed") or not f.tracking:
                self.cup_memory=None
                self.rim_history=[]
            elif self.vision.get("cup_center") is not None:
                self.cup_memory=(self.vision_timestamp,np.array(self.vision["cup_center"]))
                if self.vision.get("cup_diameter") is not None:
                    history=getattr(self,"rim_history",[])
                    if not history or history[-1][0]!=self.vision_timestamp:
                        history.append((*self.cup_memory,self.vision["cup_diameter"]))
                    self.rim_history=history[-75:]
            if self.vision.get("detected"):self.target_memory=(self.vision_timestamp,np.array(self.vision["target_position"]))
        if self.goal_memory and now-self.goal_memory[0]<4.:
            f.goal_visible=True;f.goal=self.goal_memory[1]
        if self.target_memory and now-self.target_memory[0]<.4:
            f.target_visible=True;f.target=self.target_memory[1]
        return f

    def decide(self,f):
        decision=self.behavior.update(f);self.decision=decision;self.task_complete=decision.complete
        if decision.state!=self.previous_behavior:
            self.behavior_transitions.append({"timestamp":f.now,"from":self.previous_behavior,"to":decision.state,"reason":decision.reason})
            self.previous_behavior=decision.state
        if decision.safe_stop:raise RuntimeError("Mission supervisor: "+decision.reason)
        return decision

    def _plan_step(self,state,now):
        if self.pick is not None:return
        self.last_plan=now;f=self.feedback(state,now,True);decision=self.decide(f)
        if decision.state=="GRASP" and self.instruction=="pick_red" and f.target_visible:
            from .cup_support import CupSupport
            center=None
            if self.cup_memory and 0<=now-self.cup_memory[0]<=5. and np.linalg.norm(self.cup_memory[1]-f.target)<.095:
                center=self.cup_memory[1]
            if hasattr(self,'ftp_table'):
                from .ftp_pick import FtpPick
                rims=[r for r in getattr(self,'rim_history',[]) if 0<=now-r[0]<=5.
                      and np.linalg.norm(r[1]-f.target)<.095]
                if len(rims)>=2:
                    self.pick=FtpPick(self.model,np.median([r[1] for r in rims],axis=0),now,
                                      np.median([r[2] for r in rims]),self.ftp_table)
                return
            self.pick=CupSupport(self.model,f.target if center is None else center,now,rate=1.3,centered=center is not None)
            return
        if decision.complete or decision.state in ["GRASP","VERIFY_GRASP","PLACE","LOCALIZE","RECOVERY"]:return
        start=state.com.copy();start[2]=state.feet[:,2].mean()
        heading=self.model.rotation(self.model.body_id("pelvis"))[:,0].copy()
        # Keep the final approach inside the planner's 0.505 m grasp gate.
        # Keep the full map clearance, including the last normal stride.
        pick_approach=self.instruction=="pick_red" and f.target_visible and not f.target_held
        if decision.has_goal:
            delta=decision.goal[:2]-start[:2];distance=np.linalg.norm(delta)
            if distance>.01:
                heading[:2]=delta/distance
                goal=decision.goal.copy();goal[:2]-=(.46 if pick_approach else .65)*heading[:2]
                sample=self.navigation_map.surface(float(goal[0]),float(goal[1]),now)
                goal[2]=sample.height if sample.valid else start[2]
            else:goal=start.copy()
            path=self.navigation_map.plan(start,goal,now)
            if pick_approach and not path.valid:
                # Try neighbouring endpoints with the same obstacle inflation.
                for stand_off in (.475,.49,.50):
                    candidate=decision.goal.copy()
                    candidate[:2]-=stand_off*heading[:2]
                    surface=self.navigation_map.surface(*map(float,candidate[:2]),now)
                    if not surface.valid:continue
                    candidate[2]=surface.height
                    route=self.navigation_map.plan(start,candidate,now)
                    if route.valid:
                        goal,path=candidate,route
                        break
        else:path=None
        if pick_approach and decision.has_goal and (path is None or not path.valid):
            self.last_path_valid=False
            self.plan_trace.append(dict(timestamp=now,behavior=decision.state,goal=goal.tolist(),
                                        path_valid=False,step_accepted=False,reason="pick_approach_blocked"))
            return
        if path is None or not path.valid:
            goal=self.navigation_map.frontier(start,now,heading);path=self.navigation_map.plan(start,goal,now)
        self.last_path_valid=bool(path.valid);f.path_valid=self.last_path_valid
        plan={"timestamp":now,"behavior":decision.state,"goal":goal.tolist(),"path_valid":path.valid,
              "foothold_valid":False,"step_accepted":False}
        ftp_approach=pick_approach and hasattr(self,'ftp_table')
        if ftp_approach:
            plan.update(target_distance_m=float(np.linalg.norm(f.target[:2]-start[:2])),
                        stance=bool(f.stance),speed_mps=float(f.speed),
                        approach_goal_distance_m=float(np.linalg.norm(goal[:2]-start[:2])))
        # A valid offset goal may be closer than the grid resolution even
        # while the red object remains beyond the planner's grasp distance.
        min_goal_delta=.002 if ftp_approach and plan["target_distance_m"]>=.505 else (.02 if pick_approach else .2)
        if path.valid and np.linalg.norm(goal[:2]-start[:2])>min_goal_delta:
            points=np.array(path.points);distance=np.linalg.norm(points[:,:2]-start[:2],axis=1)
            point=points[np.argmax(distance>.3)] if np.any(distance>.3) else points[-1]
            tangent=point[:2]-start[:2]
            if pick_approach and np.linalg.norm(goal[:2]-start[:2])<.14:
                tangent=heading[:2].copy()
            if np.linalg.norm(tangent)<1e-8:return
            tangent/=np.linalg.norm(tangent)
            R=self.model.rotation(self.model.body_id("pelvis"));yaw=float(np.arctan2(R[1,0],R[0,0]))
            self.heading_error=angle(np.arctan2(tangent[1],tangent[0])-yaw)
            target_yaw=yaw+float(np.clip(self.heading_error,-.12,.12))
            forward=np.array([np.cos(target_yaw),np.sin(target_yaw)]);lateral=np.array([-forward[1],forward[0]])
            desired=state.feet[1-self.swing_side].copy()
            # Keep both feet reachable during a measured unequal-level
            # transfer; a large lead foot step can strand the trailing leg.
            stride=.10 if abs(self.heading_error)<.35 else .025
            if pick_approach and abs(self.heading_error)<.20:
                stride=min(.16,max(.10,float(np.linalg.norm(f.target[:2]-start[:2]))-.44))
            plan["requested_stride_m"]=stride
            desired[:2]+=forward*stride+lateral*(.215 if self.swing_side==0 else -.215)
            signed=lateral*(1 if self.swing_side==0 else -1);stance=state.feet[1-self.swing_side,:2]
            faces=np.array([[*signed,float(signed@stance+.25)],[*(-signed),float(-signed@stance-.20)]])
            if pick_approach and hasattr(self,'ftp_table'):
                # Reserve knee clearance at the table. A final trailing foot
                # can come level with the lead foot instead of stepping past it.
                rim=self.cup_memory
                if rim is not None and 0<=now-rim[0]<=5. and np.linalg.norm(rim[1]-f.target)<.095:
                    boundary=float(forward@rim[1][:2]-.41)
                    faces=np.vstack([faces,[*forward,boundary]])
                    desired[:2]-=max(0.,float(forward@desired[:2])-boundary)*forward
                    plan["knee_clearance_plane"]=[*forward,boundary]
                    # Place the cup slightly left of the stance midpoint.
                    # Keep the original 20–25 cm corridor and map checks.
                    if boundary-forward@desired[:2]<.32:
                        side_offset=.10 if self.swing_side==0 else -.14
                        width=float(np.clip(signed@(rim[1][:2]+side_offset*lateral-stance),.20,.25))
                        desired[:2]+=signed*(width-signed@(desired[:2]-stance))
                        plan["approach_width_m"]=width
            candidate=self.navigation_map.foothold(desired,now,.14,.21,.085,target_yaw,faces,maximum_age=8.)
            if not candidate.valid and "knee_clearance_plane" in plan:
                # Reuse previously observed floor under near-field occlusion.
                # Keep support area, roughness, clearance and height tests intact.
                candidate=self.navigation_map.foothold(desired,now,.14,.21,.085,target_yaw,faces,maximum_age=15.)
                plan["retried_floor_memory_s"]=15.
                if not candidate.valid:
                    # Grid centres may miss a continuous reachable interval.
                    # Test exact sole footprints including the boundary cells.
                    for back in (0.,.02,.04,.06,.08):
                        for width in (.215,.225,.205,.24):
                            test=desired.copy()
                            test[:2]+=signed*(width-signed@(desired[:2]-stance))-forward*back
                            candidate=self.navigation_map.foothold(test,now,0.,.21,.085,target_yaw,faces,maximum_age=15.)
                            if candidate.valid:
                                plan["exact_sole_target"]=test.tolist()
                                break
                        if candidate.valid:
                            break
            plan["foothold_valid"]=candidate.valid;plan["heading_error"]=self.heading_error
            separation=float((candidate.position[:2]-state.feet[1-self.swing_side,:2])@lateral) if candidate.valid else 0.
            reachable=(.20-1e-9<=separation<=.25+1e-9) if self.swing_side==0 else (-.25-1e-9<=separation<=-.20+1e-9)
            plan["support_separation"]=separation;plan["reachable"]=bool(reachable)
            if candidate.valid and reachable:
                self.support_delta=float(candidate.position[2]-state.feet[1-self.swing_side,2])
                f.heading_error=self.heading_error;f.support_delta=self.support_delta
                decision=self.decide(f);plan["behavior"]=decision.state
                if decision.allow_step:
                    rotation=Rotation.from_euler("z",target_yaw).as_matrix()
                    stance=state.foot_rotation[1-self.swing_side];stance_yaw=np.arctan2(stance[1,0],stance[0,0])
                    pelvis_yaw=stance_yaw+.5*angle(target_yaw-stance_yaw)
                    pelvis_rotation=Rotation.from_euler("z",pelvis_yaw).as_matrix()
                    shift,posture=self.reachable_shift(state,1-self.swing_side,pelvis_rotation)
                    plan["double_support_reachable"]=posture is not None
                    if posture is not None and self.gait.begin_step(self.swing_side,candidate.position,rotation,now,state,shift):
                        self.pelvis_reference=posture.pelvis.copy();self.torso_target=posture.torso.copy()
                        plan["shift_com"]=shift.tolist();plan["shift_ik_position_error"]=posture.position_error
                        plan["shift_ik_minimum_joint_margin_rad"]=posture.minimum_margin
                        plan["torso_reference"]=posture.torso.tolist()
                        plan["pelvis_reference"]=posture.pelvis.tolist()
                        plan["step_accepted"]=True;plan["foothold"]=candidate.position.tolist();plan["foot_yaw"]=target_yaw
                        self.swing_side=1-self.swing_side;self.last_mpc=None
        self.plan_trace.append(plan)

    def update(self,packet):
        if self.pick is not None:
            center=self.vision.get("cup_center") if self.vision is not None else None
            if center is not None:
                self.pick.current_cup=np.asarray(center,float).copy()
                self.pick.current_cup_timestamp=self.vision_timestamp
            elif self.cup_memory is not None:
                self.pick.current_cup=np.asarray(self.cup_memory[1],float).copy()
                self.pick.current_cup_timestamp=self.cup_memory[0]
        delta=Rotation.from_matrix(self.torso_reference.T@self.torso_target).as_rotvec();norm=np.linalg.norm(delta)
        if norm>0:self.torso_reference=self.torso_reference@Rotation.from_rotvec(delta*min(1.,.4*self.dt/norm)).as_matrix()
        torque,row=super().update(packet)
        state=self.model.state();f=self.feedback(state,row["timestamp"],row["mode"]=="READY")
        if self.pick is not None:
            self.pick.observe_load(self.model,row["timestamp"],np.asarray(row["torque"]))
            view=self.vision or {}
            centers=self.pick.centers(self.model)
            observed=self.pick.observe_cup(row["timestamp"],self.vision_timestamp,view.get("cup_center"),
                                           self.tracking_valid and not view.get("map_changed"),centers)
            row.update(left_support_N=float(self.pick.support_load),cup_hold_observed=bool(observed),cup_hold_duration_s=self.pick.observed_hold_s,
                       current_cup_xyz=None if view.get("cup_center") is None else np.asarray(view["cup_center"]).tolist(),
                       pick_phase=self.pick.phase,cup_rim_used=self.pick.centered,
                       estimated_side_load_N=None if self.pick.side_force is None else self.pick.side_force.tolist(),
                       squeeze_correction_m=self.pick.force_bias,detected_pick_position=self.pick.object.tolist(),
                       measured_hand_centers=centers.tolist())
            # Only the behavior planner declares completion. The independent
            # evaluator still checks every contact and the actual cup clearance.
            if self.instruction=="pick_red":
                f.target_held=bool(observed)
                f.grasp_verified=bool(observed and self.pick.observed_hold_s>=1.4 and self.pick.phase=="BASE_SUPPORT" and
                                      f.stance and f.gait_ready and f.speed<.08)
        decision=self.decide(f)
        row.update({"behavior_state":decision.state,"behavior_reason":decision.reason,"task_complete":decision.complete})
        return torque,row
