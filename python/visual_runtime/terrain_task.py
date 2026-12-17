"""Observed footholds and measured-contact task references; no actuator owner."""
import numpy as np
from types import SimpleNamespace
from scipy.spatial.transform import Rotation
import visual_control as native
from .swing_orientation import SwingOrientationReference
from .observed_treads import next_tread_centre


def step_reachability(feet,side,forward):
    """XY halfspaces for the same measured-foot checks used before launch."""
    forward=np.asarray(forward,float);lateral=np.array([-forward[1],forward[0]])
    outward=(1. if side==0 else -1.)*lateral;stance=1-side
    offset=float(outward@feet[stance,:2]);progress=float(forward@feet[side,:2])
    return np.array([[*outward,offset+.29],[*(-outward),-offset-.19],
                     [*(-forward),-progress-.04]])


def source_footprint(model,state,side,rotation):
    local=(model.sole_candidates(side)-state.feet[side])@state.foot_rotation[side]
    centre=np.r_[.5*(local[:,:2].min(axis=0)+local[:,:2].max(axis=0)),0.]
    # One half-cell per side for the existing 4cm observed navigation grid.
    return rotation@centre,float(np.ptp(local[:,0])+.04),max(.11,float(np.ptp(local[:,1])+.04))


class TerrainTaskReference:
    def __init__(self,dt=.005,whole_body_source=False,joint_names=None,case_executor=None):
        self.gait=None;self.side=0;self.last_plan=-1.;self.phase='INITIALIZE';self.decisions=[];self.completed_steps=0
        self.swing_reference=SwingOrientationReference(dt,.04,.25)
        self.whole_body_source=bool(whole_body_source);self.joint_names=joint_names
        self.case_executor=case_executor

    def shift_odom(self,R,t):
        if self.gait is not None:self.gait.shift_odom(R,t)
        self.swing_reference.shift_odom(R)

    def update(self,state,model,raw,loads,terrain,now,can_step,direction,goal_distance,policy_feet):
        if self.gait is None:
            if not raw.all() or min(R[2,2] for R in state.foot_rotation)<.995:
                return None,{'phase':'WAIT_MEASURED_FLAT_DOUBLE_SUPPORT'}
            if self.whole_body_source:
                from .wbc_source_reference import SourceStairGait
                # Calibrate the case's base XY and zero ground once, using
                # estimated own pose and the actually loaded flat CAD soles.
                floor=np.mean([model.sole_force_points(side)[:,2].mean() for side in range(2)])
                case_origin=np.r_[model.body_position(model.body_id('pelvis'))[:2],floor]
                self.gait=SourceStairGait(state,now,self.joint_names,case_origin,self.case_executor)
            else:self.gait=native.ContactGait(state,now)
        ref=self.gait.update(now,state,raw,loads);self.phase=ref.phase;self.completed_steps=ref.completed_steps
        if ref.failed:raise RuntimeError('Measured terrain task entered '+ref.phase)
        # A completed observed step is finished even if later observations
        # block the next one. Unknown terrain never initiates a new swing.
        if ref.ready and can_step and terrain is not None and direction is not None and now-self.last_plan>=.3:
            self.last_plan=now;forward=np.array(direction,float,copy=True);forward/=np.linalg.norm(forward)
            if self.whole_body_source:forward=self.gait.frame[:2,0].copy()
            lateral=np.array([-forward[1],forward[0]]);side=self.side;stance=1-side
            proposal=float((policy_feet[side,:2]-state.feet[stance,:2])@forward)
            stride=self.gait.forward_stride if self.whole_body_source else float(np.clip(proposal,.12,.20))
            desired=state.feet[stance].copy();desired[:2]+=stride*forward+(.23 if side==0 else -.23)*lateral
            tread_evidence=None;position_observed=True
            if self.whole_body_source:
                case=self.gait._local(desired)
                if self.gait.completed<len(self.gait.initial_forward_targets):case[0]=self.gait.initial_forward_targets[self.gait.completed]
                case[1]=self.gait.cfg['half_width_m']*(1. if side==0 else -1.)
                desired=self.gait._world(case)
                if self.gait.completed>=len(self.gait.initial_forward_targets):
                    candidate,tread_evidence=next_tread_centre(terrain,self.gait.frame,self.gait.origin,
                        case[1],self.gait._local(state.feet[stance])[0],now)
                    position_observed=candidate is not None
                    if position_observed:desired=candidate
            yaw=float(np.arctan2(forward[1],forward[0]));rotation=Rotation.from_euler('z',yaw).as_matrix()
            # Search only reachable candidates. Selecting the unconstrained
            # nearest patch then rejecting it can hide another valid patch.
            faces=step_reachability(state.feet,side,forward)
            if self.whole_body_source:
                lane=float(lateral@desired[:2]);progress=float(forward@state.feet[side,:2])
                # Only the visual grid's half-cell uncertainty around the
                # original case lane; no new gait width or yaw parameters.
                faces=np.array([[*lateral,lane+.02],[*(-lateral),-lane+.02],[*(-forward),-progress-.04]])
            offset=np.zeros(3);length=.19;width=.11;query_faces=faces.copy()
            if self.whole_body_source:
                offset,length,width=source_footprint(model,state,side,rotation)
                query_faces[:,2]+=query_faces[:,:2]@offset[:2]
            patch=(terrain.foothold(desired+offset,now,0. if self.whole_body_source else .12,length,width,yaw,query_faces,.18,.5)
                if position_observed else SimpleNamespace(valid=False))
            if self.whole_body_source and patch.valid:
                case=self.gait._local(patch.position-offset)
                case[1]=self.gait.cfg['half_width_m']*(1. if side==0 else -1.)
                if self.gait.completed<len(self.gait.initial_forward_targets):case[0]=self.gait.initial_forward_targets[self.gait.completed]
                # Validate the actual case coordinates instead of sending a
                # cell-centre-quantized variant to the unchanged gait function.
                patch=terrain.foothold(self.gait._world(case)+offset,now,0.,length,width,yaw,query_faces,.18,.5)
            decision={'timestamp':now,'side':side,'source':'WHOLE_BODY_CONTROL_STRIDE_OBSERVED_FOOTHOLD' if self.whole_body_source else 'HIKING_PROPOSAL_OBSERVED_FOOTHOLD',
                'policy_proposal_used':not self.whole_body_source,
                'visual_goal_frame':'fixed_original_case' if self.whole_body_source else 'navigation_heading',
                'case_to_odom_rotation':self.gait.frame.tolist() if self.whole_body_source else None,
                'case_to_odom_origin':self.gait.origin.tolist() if self.whole_body_source else None,
                'observed_tread':tread_evidence,
                'footprint_center_offset_m':offset.tolist(),'footprint_length_m':length,'footprint_width_m':width,
                'policy_forward_proposal_m':proposal,'bounded_forward_proposal_m':stride,
                'reachable_xy_halfspaces':faces.tolist(),'observed_patch_valid':bool(patch.valid),'accepted':False}
            if patch.valid:
                placement=patch.position-offset
                separation=float((placement[:2]-state.feet[stance,:2])@lateral)
                progress=float((placement[:2]-state.feet[side,:2])@forward)
                reachable=(.19<=separation<=.29) if side==0 else (-.29<=separation<=-.19)
                if self.whole_body_source:
                    reachable=bool(np.all(faces[:,:2]@placement[:2]<=faces[:,2]+1e-9)
                        and (1. if side==0 else -1.)*self.gait._local(placement)[1]>0.)
                sole=model.sole_candidates(side);local=(sole-state.feet[side])@state.foot_rotation[side]
                target=placement.copy();target[2]-=float((local@rotation.T)[:,2].min())
                if self.whole_body_source:target[2]+=self.gait.landing_surface_offset
                decision.update(support_separation_m=separation,forward_progress_m=progress,
                    observed_ground=patch.position.tolist(),own_cad_foot_reference=target.tolist())
                if reachable and progress>=.04 and (goal_distance is None or goal_distance>.64):
                    decision['accepted']=bool(self.gait.begin_step(side,target,rotation,now,state))
                    if decision['accepted']:self.side=1-side
            self.decisions.append(decision)
        # ContactGait's historic kinematic retention is never a force prior.
        # Actual load/encoders are the only current support source here.
        contacts=np.asarray(ref.contacts,np.int32)*np.asarray(raw,np.int32)*(loads>5.)
        light_contact=np.zeros(2,bool)
        if ref.phase in ['LOAD_SUPPORT','SETTLE','READY','SHIFT']:
            # The bridge's raw flag is itself a >5N force threshold. During
            # transfer an actual positive normal-force reading is contact evidence;
            # ignoring it prevents the WBC from ever loading the new sole.
            # The ideal virtual sensor has no added measurement noise. A
            # positive reading is evidence even below the load flag threshold.
            # Point/edge contacts retain their actual CAD geometry; sufficient
            # flat loaded support is checked separately before releasing a foot.
            # Zero load and kinematic retention never supply force evidence.
            for side in range(2):
                light_contact[side]=bool(not raw[side] and loads[side]>0.)
            measured=np.asarray(np.asarray(raw,bool)*(loads>5.)|light_contact,np.int32)
            contacts=measured if ref.phase=='LOAD_SUPPORT' else measured*np.asarray(ref.contacts,np.int32)
        return ref,{'phase':ref.phase,'completed_steps':ref.completed_steps,'planned_contacts':contacts,
                    'measured_light_contact_acquisition':light_contact.tolist(),
                    'last_decision':self.decisions[-1] if self.decisions else None}


def stationary_transfer_ready(model,state,raw,loads):
    """Require a measured, recoverable full sole before changing gait model."""
    if not np.asarray(raw).all() or np.min(loads)<=.15*state.mass*9.81:return False
    if np.linalg.norm(state.velocity)>=.05 or min(R[2,2] for R in state.foot_rotation)<=.9995:return False
    for side in range(2):
        points=model.sole_candidates(side);patch=points[points[:,2]<points[:,2].min()+.00075]
        if len(patch)<3 or np.ptp(patch[:,:2],axis=0).min()<=.04:return False
    faces=native.support_polygon(state.feet,state.foot_rotation,np.asarray(raw,np.int32))
    height=max(.3,float(state.com[2]-state.feet[:,2].mean()))
    capture=state.com[:2]+np.sqrt(height/9.81)*state.velocity[:2]
    margin=(faces[:,2]-faces[:,:2]@capture)/np.linalg.norm(faces[:,:2],axis=1)
    return bool(margin.min()>=.015)


def measured_observation_margin(model,state,raw,loads,candidate_com):
    """Current loaded support for a stationary scan, never a future foothold."""
    if not stationary_transfer_ready(model,state,raw,loads):return -np.inf
    points=np.vstack([model.sole_force_points(side) for side in range(2)])
    points[:,2]=0.  # Gravity projection, not a fabricated terrain plane.
    faces=native.support_polygon_from_points(points)
    return float(np.min((faces[:,2]-faces[:,:2]@np.asarray(candidate_com)[:2])/np.linalg.norm(faces[:,:2],axis=1)))
