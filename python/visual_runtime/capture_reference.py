"""Estimated capture-point swing references, constrained by observed footholds.

Adapts the sibling MPC's capture-point idea to own-CAD FK and real surface
observations. No simulator state or layout/route parameter is accepted.
"""
import numpy as np
from scipy.spatial.transform import Rotation
import visual_control as native
from .controller import MODEL


class CaptureStepReference:
    def __init__(self,dt):
        self.model=native.RigidModel(str(MODEL));self.dt=float(dt)
        self.correction=np.zeros(29);self.target=np.zeros(29);self.last_plan=-1.
        self.anchors=[None,None];self.rotations=[None,None];self.diagnostic=[]
        self.legs=[np.array([i for i,n in enumerate(self.model.names) if n.startswith(side+'_') and any(x in n for x in ['hip_','knee_','ankle_'])]) for side in ['left','right']]

    def shift_odom(self,R,t):
        if not np.isfinite(R).all() or not np.isfinite(t).all() or np.linalg.norm(R[2]-[0,0,1])>1e-6:raise ValueError('Capture reference gravity frame')
        for i in range(2):
            if self.anchors[i] is not None:self.anchors[i]=R@self.anchors[i]+t;self.rotations[i]=R@self.rotations[i]

    def update(self,position,live,state,contacts,loads,terrain,now,active):
        if not active:
            self.target[:]=0.;self.anchors=[None,None];self.rotations=[None,None]
        elif self.last_plan<0 or now-self.last_plan>=.02-1e-9:
            self.last_plan=now;self.target[:]=0.;self.diagnostic=[]
            body=live.body_id('pelvis');base=live.body_position(body);R=live.rotation(body)
            quat=Rotation.from_matrix(R).as_quat()[[3,0,1,2]]
            self.model.update(base,quat,np.zeros(3),np.zeros(3),position,np.zeros(29));reference=self.model.state()
            forward=R[:2,0].copy();forward/=np.linalg.norm(forward);lateral=np.array([-forward[1],forward[0]])
            bearing=np.asarray(contacts,bool)&(loads>.15*state.mass*9.81)
            ground=float(np.min(state.feet[bearing,2])) if bearing.any() else float(np.min(state.feet[:,2]))
            omega=np.sqrt(9.81/max(.3,state.com[2]-ground));cp=state.com[:2]+state.velocity[:2]/omega
            speed=float(np.linalg.norm(state.velocity[:2]));away=state.velocity[:2]/max(1e-9,speed)
            for side,indices in enumerate(self.legs):
                target=None;orientation=None;kind='WAIT_FOR_MEASURED_SUPPORT'
                if bearing[side]:
                    if self.anchors[side] is None:
                        self.anchors[side]=state.feet[side].copy();self.rotations[side]=state.foot_rotation[side].copy()
                    # Loaded stance is constrained by the native contact task.
                    # Do not add a competing leg IK/PD posture task here.
                    self.diagnostic.append({'side':side,'kind':'MEASURED_SUPPORT',
                        'applied_joint_residual':False,'position':self.anchors[side].tolist()})
                    continue
                else:
                    self.anchors[side]=None;self.rotations[side]=None
                    if not bearing[1-side] or terrain is None:continue
                    desired=cp+.06*away+lateral*(.115 if side==0 else -.115)
                    # Preserve non-crossing feet in the current gravity frame.
                    signed=float(lateral@(desired-state.feet[1-side,:2]))*(1 if side==0 else -1)
                    desired+=lateral*(1 if side==0 else -1)*(np.clip(signed,.18,.38)-signed)
                    delta=desired-reference.feet[side,:2]
                    if np.linalg.norm(delta)>.24:desired=reference.feet[side,:2]+delta*.24/np.linalg.norm(delta)
                    query=np.r_[desired,ground];yaw=float(np.arctan2(forward[1],forward[0]))
                    patch=terrain.foothold(query,now,.10,.21,.085,yaw,np.empty((0,3)),.035)
                    if not patch.valid:
                        self.diagnostic.append({'side':side,'kind':'UNKNOWN_CAPTURE_PATCH','capture_point':cp.tolist()});continue
                    target=reference.feet[side].copy();target[:2]=patch.position[:2]
                    orientation=reference.foot_rotation[side];kind='OBSERVED_CAPTURE_SWING'
                result=self.model.foot_ik(side,target,orientation)
                valid=bool(result.valid and result.minimum_margin>.005)
                if valid and not bearing[side]:self.target[indices]=result.joints[indices]-position[indices]
                self.diagnostic.append({'side':side,'kind':kind,'capture_point':cp.tolist(),
                    'requested_foot_position':target.tolist(),'ik_valid':valid,'applied_joint_residual':valid})
        self.correction+=np.clip(self.target-self.correction,-6*self.dt,6*self.dt)
        return position+self.correction,self.diagnostic if active else []
