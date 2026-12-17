"""Observed-map navigation over the confirmed G1_run gait; no scene metadata."""
import numpy as np
from .g1_run_controller import G1RunController
from .hiking_policy import HikingBaseline
from .g1_run_policy import G1RunReference,ROOT


def body_velocity(speed,error,lateral_limit=.15):
    velocity=float(speed)*np.array([max(0.,np.cos(error)),np.sin(error)])
    if abs(velocity[1])>lateral_limit:velocity*=lateral_limit/abs(velocity[1])
    return velocity


class G1RunNavigation(G1RunController):
    navigate=HikingBaseline.navigate

    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        # Same original ABI, nominal and PD; the user's dedicated walk export
        # handles low-speed turns. No turning_demo trajectories are imported.
        self.reference=G1RunReference(self.model.names,ROOT/'configs/g1_turning_walk_source.json')
        self.joint_target=self.reference.nominal_position_model.copy()
        self.cruise_speed=min(1.,self.target_speed)
        self.command_time_constant_s=.4 # Original G1_Turning exponential command filter.
        self.lateral_command=0.
        self.last_navigation=-1.;self.navigation_direction=None;self.navigation_valid=False
        self.goal_memory=None;self.goal_distance=None;self.last_goal_heading=None
        self.goal_memory_max_age=20. # Static Task02 landmark; completion still requires a fresh sighting.
        self.search_heading=None
        self.yaw_command=0.;self.arrival_since=None;self.task_complete=False
        self.corridor_diagnostic={}

    def body_half_width(self,state,direction):
        lateral=np.r_[-direction[1],direction[0],0.]
        width=0.
        for box in self.model.self_geometry_boxes():
            R=box[3:12].reshape(3,3)
            width=max(width,abs(lateral@(box[:3]-state.com))+abs(R.T@lateral)@box[12:15])
        return float(width+.04)

    def support_corridor(self,state,now,direction):
        support=self.measured_support.astype(bool)
        if support.any():
            self.last_ground_height=float(self.support_points_world[support,2].mean());self.last_ground_time=now
        if self.last_ground_height is None or now-self.last_ground_time>.12:return False
        speed=float(np.linalg.norm(state.velocity[:2]))
        horizon=float(np.clip(.35+.12*speed+speed*speed/(2*.8),.5,1.6))
        if self.goal_distance is not None:horizon=min(horizon,max(.5,self.goal_distance-.55))
        lateral=np.r_[-direction[1],direction[0],0.]
        sole=np.vstack([self.model.sole_candidates(side,np.array([0.,0.,1.])) for side in [0,1]])
        width=float(np.max(abs((sole-state.com)@lateral)))+.02
        check=self.navigation_map.flat_corridor(state.com,direction,now,self.last_ground_height,width,.3,horizon,.5)
        self.corridor_diagnostic={'reason':check.reason,'support_half_width_m':width,'body_obstacle_radius_m':getattr(self,'navigation_radius',None),'lookahead_m':horizon,
            'checked_cells':check.checked_cells,'blocked_point':check.blocked_point.tolist()}
        return bool(check.valid)

    def clear_corridor(self,state,now):
        forward=self.model.rotation(self.model.body_id('pelvis'))[:2,0].copy();forward/=np.linalg.norm(forward)
        if self.search_heading is None:
            self.search_heading=forward.copy();self.last_goal_heading=forward.copy()
        self.navigation_radius=self.body_half_width(state,forward)
        self.navigate(state,now)
        if self.goal_memory is None:
            # Preserve an estimated exploration frame while translating around
            # an occluder; do not let each detour redefine the search direction.
            self.yaw_command=float(np.clip(1.2*np.arctan2(forward[0]*self.search_heading[1]-forward[1]*self.search_heading[0],forward@self.search_heading),-.6,.6))
        self.target_speed=self.cruise_speed
        if not self.navigation_valid or self.navigation_direction is None:
            self.target_speed=0.;self.lateral_command=0.;return False
        # Steering and arrival use only estimated state and a detected marker.
        direction=self.navigation_direction
        error=float(np.arctan2(forward[0]*direction[1]-forward[1]*direction[0],forward@direction))
        if abs(self.yaw_command)>.05:self.target_speed*=.7
        if self.goal_distance is not None:
            self.target_speed=min(self.target_speed,float(np.sqrt(2*.6*max(0.,self.goal_distance-.7))))
            fresh_goal=self.goal_memory is not None and now-self.goal_memory[0]<.5
            if fresh_goal and self.goal_distance<=.75 and np.linalg.norm(state.velocity[:2])<.1 and abs(self.command)<.05:
                if self.arrival_since is None:self.arrival_since=now
                self.task_complete=now-self.arrival_since>=.5
            else:self.arrival_since=None
        speed=self.target_speed
        velocity=body_velocity(speed,error)
        self.target_speed=float(velocity[0]);self.lateral_command=float(velocity[1])
        # Check the immediate velocity/yaw preview, rather than teleporting the
        # support corridor into the final waypoint's bearing on this tick.
        alpha=1.-np.exp(-self.reference.policy_dt/self.command_time_constant_s)
        vx=self.command+alpha*(self.target_speed-self.command)
        vy=self.policy_lateral+alpha*(self.lateral_command-self.policy_lateral)
        motion=vx*forward+vy*np.array([-forward[1],forward[0]])
        preview=motion/np.linalg.norm(motion) if np.linalg.norm(motion)>1e-8 else forward
        angle=.2*self.policy_yaw
        preview=np.array([[np.cos(angle),-np.sin(angle)],[np.sin(angle),np.cos(angle)]])@preview
        clear=self.support_corridor(state,now,preview)
        self.plan_trace.append({'timestamp':now,'component':'g1_run_navigation_guard','valid':clear,
            'goal_distance_m':self.goal_distance,'target_speed_mps':self.target_speed,
            'yaw_command_radps':self.yaw_command,'diagnostic':self.corridor_diagnostic.copy()})
        return clear
