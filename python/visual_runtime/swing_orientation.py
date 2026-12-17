"""Own-CAD swing orientation references, shared with the original mission path.

This component has no estimator, scene, contact-force or actuator interface.
"""
import numpy as np
from scipy.spatial.transform import Rotation


class SwingOrientationReference:
    candidates=tuple(sorted(((pitch,roll) for pitch in [0.,.1,.2,.3,.4,.5]
        for roll in [0.,-.1,.1,-.2,.2,-.3,.3]),key=lambda p:p[0]**2+p[1]**2))

    def __init__(self,dt,minimum_joint_margin=.01,knee_position_reserve=0.):
        if not np.isfinite(dt) or not 0<dt<=.02 or not 0<=minimum_joint_margin<=.15 or not 0<=knee_position_reserve<=.5:
            raise ValueError('Swing reference period/joint margin')
        self.dt=float(dt);self.minimum_joint_margin=float(minimum_joint_margin)
        self.knee_position_reserve=float(knee_position_reserve)
        self.orientation=None;self.target=None;self.phase=None;self.side=-1;self.last_ik=-1.;self.diagnostic={}

    def shift_odom(self,R):
        R=np.asarray(R,float)
        if R.shape!=(3,3) or not np.isfinite(R).all() or np.linalg.norm(R.T@R-np.eye(3))>1e-6 or np.linalg.norm(R[:,2]-[0.,0.,1.])>1e-6:
            raise ValueError('Swing reference gravity-preserving rotation')
        if self.orientation is not None:self.orientation=R@self.orientation
        if self.target is not None:self.target=R@self.target

    def update(self,model,state,reference,rotations,now,trace=None):
        side=reference.swing_side;phase=reference.phase
        if side<0 or phase not in ['LIFT','ADVANCE','LAND']:
            self.orientation=None;self.target=None;self.phase=None;self.side=-1;self.diagnostic={}
            return rotations
        planned=rotations[side]
        if self.orientation is None or side!=self.side:
            self.orientation=state.foot_rotation[side].copy();self.side=side;self.target=None
        if phase=='LAND':self.target=planned
        elif phase!=self.phase or now-self.last_ik>=.08-1e-9:
            point=reference.swing_peak if phase=='LIFT' else reference.feet[side]
            chosen=None;tested=0;witness=None
            knee=model.names.index(('left_' if side==0 else 'right_')+'knee_joint')
            knee_floor=float(model.limits()[knee,0]+self.knee_position_reserve)
            # Stable sorting preserves the old grid's tie order. The first
            # valid candidate is its minimum-tilt solution, avoiding larger
            # candidates the original mission implementation later discarded.
            for pitch,roll in self.candidates:
                candidate=planned@Rotation.from_euler('y',pitch).as_matrix()@Rotation.from_euler('x',roll).as_matrix()
                result=model.foot_ik(side,point,candidate);tested+=1
                if result.valid and result.minimum_margin>self.minimum_joint_margin and result.joints[knee]>=knee_floor:
                    chosen=(pitch,roll);witness=result;self.target=candidate;break
            if self.target is None:self.target=planned
            self.last_ik=now;self.phase=phase
            self.diagnostic={'timestamp':now,'component':'swing_reachability','side':side,'phase':phase,
                'reachable_attitude':chosen is not None,'attitude_cost':sum(v*v for v in chosen) if chosen else None,
                'candidate_pitch_roll_rad':list(chosen) if chosen else None,'candidates_tested':tested,
                'minimum_required_joint_margin_rad':self.minimum_joint_margin,
                'minimum_joint_margin_rad':witness.minimum_margin if witness else None,
                'minimum_knee_angle_rad':knee_floor,'candidate_knee_angle_rad':float(witness.joints[knee]) if witness else None,
                'position_error_m':witness.position_error if witness else None,'target_position':np.asarray(point).tolist()}
            if trace is not None:trace.append(self.diagnostic.copy())
        relative=Rotation.from_matrix(self.orientation.T@self.target).as_rotvec();magnitude=np.linalg.norm(relative)
        if magnitude>0:self.orientation=self.orientation@Rotation.from_rotvec(relative*min(1.,1.2*self.dt/magnitude)).as_matrix()
        result=list(rotations);result[side]=self.orientation.copy();return result
