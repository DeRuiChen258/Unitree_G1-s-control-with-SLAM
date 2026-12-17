"""Per-point observed-terrain clearance for policy references; no simulator access."""
import numpy as np
from scipy.spatial.transform import Rotation
import visual_control as native
from .controller import MODEL


class TerrainPolicyReference:
    def __init__(self,dt,joint_margin=.03):
        self.model=native.RigidModel(str(MODEL));self.candidate=native.RigidModel(str(MODEL));self.dt=float(dt);self.margin=joint_margin
        self.limits=self.model.limits();self.correction=np.zeros(29);self.target_correction=np.zeros(29)
        self.support_heights=np.full(2,np.nan);self.last_plan=-1.;self.waiting=False;self.diagnostic=[]
        self.leg_indices=[np.array([i for i,n in enumerate(self.model.names) if n.startswith(side+'_') and any(s in n for s in ['hip_','knee_','ankle_'])]) for side in ['left','right']]

    def shift_odom(self,R,t):
        if not np.isfinite(R).all() or not np.isfinite(t).all() or np.linalg.norm(R[2]-[0,0,1])>1e-6:raise ValueError('Terrain reference gravity frame')
        self.support_heights[np.isfinite(self.support_heights)]+=t[2]

    @staticmethod
    def point_clearance(terrain,points,now,margin,horizontal_margin=0.):
        errors=[];levels=[]
        for point in points:
            sample=terrain.surface(float(point[0]),float(point[1]),now)
            if sample.valid and sample.roughness<.24:
                heights=[float(sample.height+sample.roughness)]
                if horizontal_margin>0:
                    # The online map has 4cm cells. A 3cm footprint reserve
                    # covers its half diagonal instead of treating a cell's
                    # centre classification as an exact measured edge.
                    for dx in [-horizontal_margin,0.,horizontal_margin]:
                        for dy in [-horizontal_margin,0.,horizontal_margin]:
                            if dx==dy==0.:continue
                            neighbor=terrain.surface(float(point[0]+dx),float(point[1]+dy),now)
                            if neighbor.valid and neighbor.roughness<.24:heights.append(float(neighbor.height+neighbor.roughness))
                # One entry per observed central sole point preserves the
                # spatial coverage test; neighboring samples do not inflate it.
                levels.append([min(heights),max(heights)])
                errors.append(max(heights)+margin-float(point[2]))
        return max(errors,default=0.),np.asarray(levels)

    def update(self,position,live,state,contacts,loads,terrain,now):
        if terrain is None:return position.copy(),[]
        if self.last_plan<0 or now-self.last_plan>=.02-1e-9:
            self.last_plan=now;self.waiting=False;diagnostic=[];desired=np.zeros(29)
            pelvis=live.body_id('pelvis');base=live.body_position(pelvis);quat=Rotation.from_matrix(live.rotation(pelvis)).as_quat()[[3,0,1,2]]
            self.model.update(base,quat,np.zeros(3),np.zeros(3),position,np.zeros(29));reference=self.model.state()
            clouds=[live.sole_candidates(side) for side in range(2)]
            stable=np.array([bool(contacts[i] and loads[i]>.2*state.mass*9.81 and state.foot_rotation[i][2,2]>.97) for i in range(2)])
            if not np.isfinite(self.support_heights).any() and stable.any():
                self.support_heights[:]=np.median([clouds[i][:,2].min() for i in np.flatnonzero(stable)])
            for side in range(2):
                if stable[side]:self.support_heights[side]=float(clouds[side][:,2].min())
                other_bearing=bool(contacts[1-side] and loads[1-side]>.4*state.mass*9.81)
                unloading=not contacts[side] or loads[side]<.15*state.mass*9.81
                if not other_bearing or not unloading or not np.isfinite(self.support_heights[side]):continue
                points=clouds[side];velocity=live.jacobian(live.foot(side),state.feet[side])@live.generalized_velocity()
                forecast=points.copy();forecast[:,:2]+=np.clip(velocity[:2]*.20,-.20,.20)
                # Use the ACTUAL estimated footprint and short measured-velocity
                # forecast. A distant policy joint target is not a foot position.
                query=np.r_[points,forecast];lift,levels=self.point_clearance(terrain,query,now,.030,.030)
                if len(levels)<8:continue
                changed=levels.max()-levels.min()>.045 or abs(np.median(levels)-self.support_heights[side])>.045
                if not changed:continue
                R=state.foot_rotation[side];yaw=float(np.arctan2(R[1,0],R[0,0]));flat=Rotation.from_euler('z',yaw).as_matrix()
                desired_patch=state.feet[side].copy();desired_patch[2]=float(np.median(levels))
                patch=terrain.foothold(desired_patch,now,.025,.21,.085,yaw,np.empty((0,3)),.025)
                landing=bool(patch.valid and reference.feet[side,2]<state.feet[side,2]+.005)
                if landing:lift,_=self.point_clearance(terrain,query,now,0.,.030)
                if lift<=.003:continue
                target=reference.feet[side].copy()
                # A retracting policy reference can already be half a stride
                # behind the moving foot. Clearance must follow the actual
                # estimated swing rather than solve IK around that old phase.
                predicted=state.feet[side,:2]+np.clip(velocity[:2]*.06,-.08,.08)
                placement_source='policy_near_estimated_swing'
                if np.linalg.norm(target[:2]-predicted)>.12:
                    target[:2]=predicted;placement_source='estimated_swing'
                target[2]=max(target[2]+min(lift,.04),state.feet[side,2]+lift)
                seed=position.copy();seed[self.leg_indices[side]]=live.joint_positions()[self.leg_indices[side]]
                self.model.update(base,quat,np.zeros(3),np.zeros(3),seed,np.zeros(29))
                chosen=None;chosen_clearance=None;chosen_tilt=None
                for orientation in [flat]:
                    candidate_target=target.copy()
                    for attempt in range(3):
                        result=self.model.foot_ik(side,candidate_target,orientation)
                        if not result.valid or result.minimum_margin<=.01:break
                        self.candidate.update(base,quat,np.zeros(3),np.zeros(3),result.joints,np.zeros(29))
                        candidate_points=self.candidate.sole_candidates(side)
                        deficit,observed=self.point_clearance(terrain,candidate_points,now,0. if landing else .030,.030)
                        if len(observed)<8:break
                        if deficit<=.003:
                            chosen=result;chosen_clearance=float(deficit)
                            chosen_tilt=float(np.arccos(np.clip(orientation[2,2],-1,1)));break
                        candidate_target[2]+=min(deficit+.002,.06)
                    if chosen is not None:break
                self.waiting=self.waiting or chosen is None
                if chosen is not None:
                    indices=self.leg_indices[side];desired[indices]=chosen.joints[indices]-position[indices]
                diagnostic.append({'side':side,'phase':'CLEAR_OBSERVED_EDGE','required_lift_m':float(lift),
                    'horizontal_map_footprint_margin_m':.030,'horizontal_placement_source':placement_source,
                    'actual_foot_velocity_world':velocity.tolist(),'requested_orientation':'yaw_flat',
                    'observed_height_min':float(levels.min()),'observed_height_max':float(levels.max()),
                    'last_support_height':float(self.support_heights[side]),'requested_foot_position':target.tolist(),
                    'landing_patch_valid':landing,'ik_valid':chosen is not None,
                    'candidate_sole_deficit_m':chosen_clearance,'candidate_sole_tilt_rad':chosen_tilt})
            self.target_correction=desired;self.diagnostic=diagnostic
        # The caller governs the absolute joint reference once. Filtering a
        # residual separately delays cancellation of a rapidly retracting actor.
        self.correction=self.target_correction.copy()
        # Do not carry a preceding swing's residual into a loaded stance.
        for side,indices in enumerate(self.leg_indices):
            if loads[side]>=.15*state.mass*9.81:self.correction[indices]=0.
        safe=np.clip(position+self.correction,self.limits[:,0]+self.margin,self.limits[:,1]-self.margin)
        return safe,self.diagnostic
