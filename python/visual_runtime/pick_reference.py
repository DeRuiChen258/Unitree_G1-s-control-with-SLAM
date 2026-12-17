"""Bilateral rubber-hand approach using the existing WBC wrist-position task."""
import numpy as np

WRISTS=['left_wrist_yaw_link','right_wrist_yaw_link']
# Mesh centroids in the two wrist frames, from the fixed G1 collision CAD.
CENTERS=np.array([[.111235,-.010040,.004395],[.111263,.009976,.004278]])


def smooth(t):
    u=float(np.clip(t,0.,1.))
    return u*u*(3.-2.*u)


class PickReference:
    def __init__(self,model,observed,now,rate=1.,centered=False):
        if not 1.<=rate<=1.4:raise ValueError("Unsupported pick rate")
        self.rate=rate
        self.centered=centered
        self.observed_since=None
        self.last_observation=None
        self.observed_hold_s=0.
        self.side_force=None
        self.force_bias=0.
        self.previous_arm_sample=None
        self.weak_since=None
        self.vertical_bias=0. if centered else .030
        self.ids=[model.body_id(name) for name in WRISTS]
        self.start=now
        self.object=np.asarray(observed,float).copy()
        if self.object.shape!=(3,) or not np.isfinite(self.object).all():
            raise ValueError('Invalid observed pick position')
        self.initial=self.centers(model)
        self.yaw=model.rotation(model.body_id('pelvis'))[:2,0].copy()
        self.yaw/=np.linalg.norm(self.yaw)
        self.axis=np.array([-self.yaw[1],self.yaw[0],0.])
        self.phase='OPEN'
        self.lift_start=None
        self.ready_since=None

    def offsets(self,model):
        return np.stack([model.rotation(i)@c for i,c in zip(self.ids,CENTERS)])

    def centers(self,model):
        return np.stack([model.body_position(i) for i in self.ids])+self.offsets(model)

    def alignment(self,model):
        # Distal pads on the two fixed rubber meshes. This only starts a
        # motion attempt. Object contact and hold are scored independently.
        tips=self.centers(model)+.05*np.stack([model.rotation(i)[:,0] for i in self.ids])
        relative=tips-self.object
        signed=(relative@self.axis)*np.array([1.,-1.])
        return bool(np.all((signed>.045)&(signed<.095))
                    and np.max(abs(relative[:,:2]@self.yaw))<.045
                    and np.max(abs(relative[:,2]))<.038)

    def update(self,model,now):
        elapsed=(now-self.start)*self.rate
        self.now=now
        if hasattr(self,'abort_time'):
            self.phase='RETRACT' if now-self.abort_time<3. else 'GRASP_FAILED'
            return self.retract(model,now)
        open_pads=self.object+np.array([[1.],[-1.]])*.15*self.axis
        open_pads[:,2]+=.11
        if elapsed>=2.5 and not hasattr(self,'aligned'):
            if np.max(np.linalg.norm(self.centers(model)-open_pads,axis=1))<.068:
                self.aligned=now
            else:
                self.phase='STAGE'
                return open_pads-self.offsets(model)
        if hasattr(self,'aligned'):
            elapsed=2.5+(now-self.aligned)*self.rate
        if elapsed<2.5:
            self.phase='OPEN'
            desired=self.initial+smooth(elapsed/2.5)*(open_pads-self.initial)
        elif elapsed<3.5:
            self.phase='ALIGN'
            desired=open_pads.copy()
            # The depth centroid is biased toward the visible upper face.
            # Offset the wrist task only, keeping the measured object intact.
            desired[:,2]-=(.11+self.vertical_bias)*smooth(elapsed-2.5)
        else:
            self.phase='CLOSE' if elapsed<5 else 'LIFT'
            gap=.15-.12*smooth((elapsed-3.5)/1.5)
            desired=self.object+np.array([[1.],[-1.]])*gap*self.axis
            desired[:,2]-=self.vertical_bias
            if elapsed>=5:
                if self.lift_start is None:
                    if not self.alignment(model):
                        self.ready_since=None
                    elif self.ready_since is None:
                        self.ready_since=now
                    elif now-self.ready_since>=.20:
                        self.lift_start=now
                if self.lift_start is None:
                    self.phase='REACH_LIMIT'
                else:
                    progress=smooth(((now-self.lift_start)*self.rate-.85)/2.5)
                    desired[:,2]+=(.12 if self.centered else .10)*progress
                    if (now-self.lift_start)*self.rate>=3.35:
                        self.phase='LIFT_POSE'
        return desired-self.offsets(model)

    def retract(self,model,now):
        # First open laterally, then return to the original standing reach.
        t=now-self.abort_time
        opened=self.abort_centers+np.array([[1.],[-1.]])*.065*self.axis
        desired=self.abort_centers+smooth(t/.8)*(opened-self.abort_centers)
        desired+=smooth((t-.8)/2.2)*(self.initial-opened)
        return desired-self.offsets(model)

    def observe_cup(self,now,stamp,center,tracking,centers):
        """Estimate co-motion from fresh observations, never from cached approach poses."""
        valid=(self.centered and self.lift_start is not None and
               self.phase=='LIFT_POSE' and tracking and
               self.lift_start+3.35/self.rate<=stamp<=now and now-stamp<=.16 and
               self.side_force is not None and np.all(self.side_force>=1.) and
               center is not None)
        if valid:
            point=np.asarray(center,dtype=float)
            valid=point.shape==(3,) and np.isfinite(point).all()
        if valid:
            relative=centers-point
            side=(relative@self.axis)*np.array([1.,-1.])
            valid=(point[2]-self.object[2]>=.05 and np.all((side>.045)&(side<.095))
                   and np.max(abs(relative[:,2]))<.05
                   and np.max(abs(relative[:,:2]@self.yaw))<.045)
        if not valid:
            self.observed_since=self.last_observation=None
            self.observed_hold_s=0.
            return False
        if self.last_observation is None or not 0<=stamp-self.last_observation<=.16:
            self.observed_since=stamp
        self.last_observation=stamp
        self.observed_hold_s=stamp-self.observed_since
        return self.observed_hold_s>=1.

    def observe_load(self,model,now,torque):
        """Estimate inward palm loads from encoder dynamics and the last command."""
        v=model.generalized_velocity().copy()
        previous=self.previous_arm_sample
        self.previous_arm_sample=(now,v,torque.copy())
        if previous is None or not self.centered or self.lift_start is None:
            return
        t,vel,command=previous
        dt=now-t
        if not .001<=dt<=.01 or hasattr(self,'abort_time'):
            self.side_force=None
            self.force_bias=0.
            return
        indices=np.asarray(model.velocity_indices())
        residual=command-(model.mass_matrix()@((v-vel)/dt)+model.bias())[indices]
        estimates=[]
        for i,(body,point) in enumerate(zip(self.ids,self.centers(model))):
            arm=slice(15+i*7,22+i*7)
            jac=model.jacobian(body,point)[:,indices[arm]]
            force=np.linalg.lstsq(jac.T,residual[arm],rcond=.01)[0]
            if i==0:self.observe_vertical_load(force[2],dt)
            estimates.append((2*i-1)*float(force@self.axis))
        self.update_load(np.array(estimates),dt,now)

    def update_load(self,loads,dt,now):
        if not np.isfinite(loads).all():
            self.side_force=None
            self.force_bias=0.
            return
        if self.side_force is None:
            self.side_force=np.zeros(2)
        self.side_force+=dt/(.08+dt)*(np.clip(loads,-5.,5.)-self.side_force)
        if (now-self.lift_start)*self.rate<.75:
            return
        # Common correction keeps the midpoint fixed. Never chase lost contact.
        if min(self.side_force)<.35:
            self.force_bias=max(0.,self.force_bias-.12*dt)
        else:
            change=np.clip(.16*(1.85-self.side_force.mean()),-.12,.12)
            self.force_bias=float(np.clip(self.force_bias+dt*change,0.,.14))

    def squeeze_reference(self,model,wrists,now):
        """Preload the wrist task only after bilateral approach, never the IK pose."""
        if self.lift_start is None or hasattr(self,"abort_time"):return wrists
        centers=self.centers(model)
        width=float((centers[0]-centers[1])@self.axis)
        # Release the bias as soon as the hands close through the expected
        # object width. Do not assume a held object from reference timing.
        if width<.108 or width>.20:
            self.phase='LOST_ALIGNMENT'
            self.abort_time=now
            self.abort_centers=centers.copy()
            return self.retract(model,now)
        elapsed=(now-self.lift_start)*self.rate
        # After closing and seating, stop pushing through a lost grasp.
        if self.centered and elapsed>=1.35 and self.side_force is not None and min(self.side_force)<1.:
            if self.weak_since is None:
                self.weak_since=now
            elif now-self.weak_since>=.16:
                self.phase='LOST_LOAD'
                self.abort_time=now
                self.abort_centers=centers.copy()
                return self.retract(model,now)
        else:
            self.weak_since=None
        ramp=smooth(elapsed/.75)
        preload=(.22+self.force_bias)*ramp*smooth((width-.108)/.03)
        targets=wrists+np.array([[-1.],[1.]])*preload*self.axis
        if self.centered:
            # Opposite vertical offsets level the measured palms without
            # changing their mean lift height or the posture IK targets.
            skew=float(np.clip(centers[0,2]-centers[1,2],-.025,.025))
            targets[:,2]+=np.array([-1.,1.])*skew*ramp
        return targets

    def observe_vertical_load(self,force,dt):
        pass

    def palm_roll(self,side,now):
        return 0.

    def palm_yaw(self,side,now):
        """Mirror the wrist orientation reference as the loaded palms turn out."""
        if not self.centered or self.lift_start is None or hasattr(self,"abort_time"):
            return 0.
        return (2*side-1)*.35*smooth((now-self.lift_start)*self.rate/.75)

    def arm_posture(self,model,nominal,wrist_targets,dt):
        """Bounded nonlinear IK of both palm centroids, arm joints only."""
        from scipy.optimize import least_squares
        from scipy.spatial.transform import Rotation
        from .controller import MODEL
        import visual_control as native
        q=model.joint_positions()
        if not hasattr(self,'posture'):
            self.posture=nominal.copy()
            self.posture[15:]=q[15:]
            self.ik=native.RigidModel(str(getattr(self,"ik_model",MODEL)))
            self.next_solve=-1.
            self.goal=self.posture.copy()
        if self.now>=self.next_solve:
            self.next_solve=self.now+.08
            bounds=model.limits()
            root=model.body_id('pelvis')
            pos=model.body_position(root)
            quat=np.roll(Rotation.from_matrix(model.rotation(root)).as_quat(),1)
            horizontal=Rotation.from_euler('z',np.arctan2(self.yaw[1],self.yaw[0])).as_matrix()
            desired=wrist_targets+self.offsets(model)
            for side,body in enumerate(self.ids):
                arm=slice(15+7*side,22+7*side)
                lo,hi=bounds[arm,0]+.04,bounds[arm,1]-.04
                previous=np.clip(self.goal[arm],lo,hi)
                aim=horizontal@Rotation.from_euler("z",self.palm_yaw(side,self.now)).as_matrix()
                aim=aim@Rotation.from_euler("x",self.palm_roll(side,self.now)).as_matrix()
                if hasattr(self,'wrist_rotation'):
                    aim=self.wrist_rotation(side)
                local_center=getattr(self,'local_centers',CENTERS)[side]
                joints=q.copy()
                def residual(x):
                    joints[arm]=x
                    self.ik.update(pos,quat,np.zeros(3),np.zeros(3),joints,np.zeros(len(q)))
                    rot=self.ik.rotation(body)
                    center=self.ik.body_position(body)+rot@local_center
                    angle=Rotation.from_matrix(aim@rot.T).as_rotvec()
                    return np.concatenate((center-desired[side],getattr(self,"orientation_scale",.045)*angle,.012*(x-previous)))
                self.goal[arm]=least_squares(residual,previous,bounds=(lo,hi),max_nfev=10).x
        self.posture[15:]+=np.clip(self.goal[15:]-self.posture[15:],-1.5*dt,1.5*dt)
        return self.posture.copy()

    def stance(self,now,feet,rotations,com):
        """Move the upper body towards the grasp while retaining double support."""
        import visual_control as native
        from scipy.spatial.transform import Rotation
        if not hasattr(self,'shift'):
            faces=native.support_polygon(feet,rotations,np.ones(2,np.int32))
            slack=faces[:,2]-faces[:,:2]@com[:2]-.025
            rate=faces[:,:2]@self.yaw
            self.shift=float(np.clip(np.min(slack[rate>1e-6]/rate[rate>1e-6]),0.,.066))
            self.base=Rotation.from_euler('z',np.arctan2(self.yaw[1],self.yaw[0])).as_matrix()
        u=smooth(((now-self.start)*self.rate-.7)/2.5)
        shift=self.shift
        # Return part of the approach lean while raising the cup. Freeze the
        # lift fraction on withdrawal so the torso never lunges forward again.
        if self.centered and self.lift_start is not None:
            t=getattr(self,'abort_time',now)
            lifted=smooth(((t-self.lift_start)*self.rate-.85)/2.5)
            u*=1.-.22*lifted
            # Restore sagittal support margin for the loaded stance.
            shift=max(0.,shift-.020*lifted)
        if hasattr(self,'abort_time'):
            u*=1.-smooth((now-self.abort_time-.8)/2.2)
        pelvis=self.base@Rotation.from_euler('y',.18*u).as_matrix()
        torso=self.base@Rotation.from_euler('y',.40*u).as_matrix()
        return pelvis,torso,com+u*np.r_[shift*self.yaw,-.052]
