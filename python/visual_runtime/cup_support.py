"""Right-hand wall stabilization and left-hand undercup support for G1."""
import numpy as np
from .pick_reference import PickReference, smooth


class CupSupport(PickReference):
    transfer_start=None
    support_load=0.
    clearance_since=None
    last_clearance=None
    transfer_duration=2.2

    def progress(self,now):
        if self.transfer_start is None or hasattr(self,'abort_time'):
            return 0.
        return smooth((now-self.transfer_start)/self.transfer_duration)

    def observe_cup(self,now,stamp,center,tracking,centers):
        # Require a fresh measured gap for the 67 mm thick palm, with margin.
        if self.side_force is not None and np.all(self.side_force>=1.2):
            if getattr(self,'side_force_since',None) is None:
                self.side_force_since=now
        else:
            self.side_force_since=None
        fresh=(tracking and self.centered and self.lift_start is not None and
               self.lift_start<=stamp<=now and now-stamp<=.16 and center is not None
               and np.shape(center)==(3,) and np.isfinite(center).all()
               and not hasattr(self,'abort_time'))
        if self.transfer_start is None:
            side_ready=(getattr(self,'side_force_since',None) is not None and
                        now-self.side_force_since>=.12)
            safe=(fresh and self.phase in ('LIFT','LIFT_POSE') and
                  center[2]-self.object[2]>=.075 and side_ready and
                  np.linalg.norm(center[:2]-centers.mean(0)[:2])<.075)
            if not safe:
                self.clearance_since=self.last_clearance=None
            else:
                if self.last_clearance is None or not 0<=stamp-self.last_clearance<=.16:
                    self.clearance_since=stamp
                self.last_clearance=stamp
                if stamp-self.clearance_since>=.075:
                    self.transfer_start=now
                    self.seat=np.array(center,float)
                    self.left_start=np.array(centers[0],float)
                    self.transfer_anchor_hands=np.array(centers,float)
                    self.transfer_anchor_center=np.array(center,float)
            return False
        ready=getattr(self,'under_complete_time',np.inf)
        valid=(fresh and self.phase=='BASE_SUPPORT' and stamp>=ready
               and self.support_load>=1. and self.side_force is not None and self.side_force[1]>=.5)
        if valid:
            rel=centers-center
            valid=(center[2]-self.object[2]>=.05 and -.155<rel[0,2]<-.07
                   and np.linalg.norm(rel[0,:2])<.065 and -.105<rel[1]@self.axis<-.045
                   and abs(rel[1,2])<.065 and abs(rel[1,:2]@self.yaw)<.06)
        if not valid:
            self.observed_since=self.last_observation=None
            self.observed_hold_s=0.
            return False
        if self.last_observation is None or not 0<=stamp-self.last_observation<=.16:
            self.observed_since=stamp
        self.last_observation=stamp
        self.observed_hold_s=stamp-self.observed_since
        return self.observed_hold_s>=1.

    def update(self,model,now):
        wrists=super().update(model,now)
        if self.transfer_start is None or hasattr(self,'abort_time'):
            return wrists
        u=self.progress(now)
        self.phase='ROLL_UNDER'
        # Track fresh cup motion while moving the left palm below its base.
        stamp=getattr(self,'current_cup_timestamp',-1.)
        observed=getattr(self,'current_cup',None)
        fresh_center=(observed is not None and 0<=now-stamp<=.16)
        if fresh_center:
            cup=np.asarray(observed,float)
            if self.transfer_start is not None:
                self.transfer_anchor_hands=np.asarray(self.centers(model),float)
                self.transfer_anchor_center=cup.copy()
        elif self.transfer_start is not None and self.side_force is not None and self.side_force[1]>=.5:
            hands=self.centers(model)
            cup=self.transfer_anchor_center+(hands[1]-self.transfer_anchor_hands[1])
        else:
            cup=self.seat.copy()
        self.lift_clearance=float(cup[2]-self.object[2])
        if self.transfer_start is not None:
            wrists[1]+=cup-self.seat
        # First reach the rear exterior while the right hand continues lifting.
        # Wait for a measured base gap before lowering, so the palm cannot prop
        # the cup against the table and block the lift.
        rear_high=cup.copy()
        rear_high[:2]-=.11*self.yaw[:2]
        rear_high[:2]+=.07*self.axis[:2]
        rear_high[2]+=.04
        rear=cup.copy()
        rear[:2]-=.11*self.yaw[:2]
        rear[:2]+=.07*self.axis[:2]
        rear[2]-=.103
        under=cup.copy()
        under[:2]-=.045*self.yaw[:2]
        under[2]-=.103
        if u<.35:
            blend=smooth(u/.35)
            self.desired_left_center=(1.-blend)*self.left_start+blend*rear_high
        elif not hasattr(self,'lower_start') and (not fresh_center or self.lift_clearance<.075):
            self.desired_left_center=rear_high
        else:
            if not hasattr(self,'lower_start'):
                self.lower_start=now
            lower=smooth((now-self.lower_start)/.65)
            slide=smooth((now-self.lower_start-.65)/.55)
            if lower<1.:
                self.desired_left_center=(1.-lower)*rear_high+lower*rear
            else:
                self.desired_left_center=(1.-slide)*rear+slide*under
                if slide>=1.:
                    self.phase='BASE_SUPPORT'
                    if not hasattr(self,'under_complete_time'):
                        self.under_complete_time=now
        wrists[0]=self.desired_left_center-self.offsets(model)[0]
        return wrists

    def squeeze_reference(self,model,wrists,now):
        if hasattr(self,'abort_time'):
            return super().squeeze_reference(model,wrists,now)
        if self.transfer_start is None:
            # Build the stronger right-wall grasp during the lift itself.
            # Previously this preload began only after the left-hand transfer
            # was triggered, which could be too late once the cup occluded.
            targets=super().squeeze_reference(model,wrists,now)
            if self.lift_start is not None and not hasattr(self,'abort_time'):
                ramp=smooth((now-self.lift_start)*self.rate/.75)
                targets[1]+=.045*ramp*self.axis
            return targets
        # Pre-positioning the left palm behind the cup can take several
        # seconds. Until the cup has cleared the table, keep the established
        # bilateral force feedback on the right hand. Do not send that
        # feedback to the left wrist: its pose is already moving to the rear
        # approach waypoint and a stale squeeze target would pull it back into
        # the cup wall.
        if getattr(self,'lift_clearance',0.)<.075 and not hasattr(self,'under_complete_time'):
            targets=super().squeeze_reference(model,wrists,now)
            if hasattr(self,'abort_time'):
                return targets
            targets[0]=wrists[0]
            targets[1]+=.045*self.axis
            return targets
        u=self.progress(now)
        if hasattr(self,'under_complete_time') and (self.support_load<1. or self.side_force is None or self.side_force[1]<.5):
            if self.weak_since is None:
                self.weak_since=now
            elif now-self.weak_since>.16:
                self.phase='LOST_SUPPORT'
                self.abort_time=now
                self.abort_centers=self.centers(model)
                return self.retract(model,now)
        else:
            self.weak_since=None
        targets=wrists.copy()
        preload=.22+self.force_bias
        remaining=1.-smooth((u-.35)/.65)
        targets[0]-=preload*remaining*self.axis
        targets[1]+=(.025+(preload-.025)*remaining)*self.axis
        # Keep the right palm's inward wall preload while the left hand seats.
        targets[1]+=.045*self.axis
        targets[0,2]+=.025*(1.-remaining)
        return targets

    def palm_roll(self,side,now):
        if side!=0 or not hasattr(self,'lower_start'):
            return 0.
        return -np.pi/2*smooth((now-self.lower_start)/.75)

    def stance(self,now,feet,rotations,com):
        from scipy.spatial.transform import Rotation
        pelvis,torso,desired=super().stance(now,feet,rotations,com)
        if self.transfer_start is not None and not hasattr(self,'abort_time'):
            u=smooth((now-self.transfer_start)/.65)
            torso=torso@Rotation.from_euler('y',.15*u).as_matrix()
            desired=desired+np.r_[.009*u*self.yaw,0.]
        return pelvis,torso,desired

    def observe_vertical_load(self,force,dt):
        self.support_load+=dt/(.08+dt)*(np.clip(force,-5.,5.)-self.support_load)
