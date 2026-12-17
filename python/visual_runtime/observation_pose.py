"""Bounded, continuous torso observation reference; no control ownership."""
import numpy as np


def missing_support_requires_observation(diagnostic):
    """Observe missing/expired evidence, without reclassifying a known obstacle."""
    if diagnostic.get('reason') not in ['unknown_or_rough_support','unknown_or_obstructed_full_body_terrain']:
        return False
    return bool(not diagnostic.get('valid',True) or diagnostic.get('age_s',0)>.5)


def observation_pitch_offset(diagnostic,com_height):
    """Aim at missing ground, or up at a specifically unobserved body column."""
    edge=diagnostic.get('observed_edge_check') or {};lower=edge.get('blocked_lower')
    if edge.get('reason')=='body_column_unobserved' and lower is not None and len(lower)==3 and lower[2]>com_height:
        return -.35
    return .25


class ObservationPose:
    def __init__(self,neutral=0.,target=-.35):
        if not np.isfinite([neutral,target]).all() or abs(target-neutral)>.4:raise ValueError('Observation pose range')
        self.neutral=float(neutral);self.target=float(target);self.pitch=self.neutral
        self.active=False;self.state='IDLE';self.started=-1.;self.last_time=-1.;self.next_start=0.
        self.region=None;self.scan_region=None;self.attempts=0;self.abort_start=-1.;self.abort_pitch=self.neutral
        self.completed_successfully=False

    def set_target(self,target):
        if self.active:raise RuntimeError('Cannot change an active observation trajectory')
        if not np.isfinite(target) or abs(target-self.neutral)>.4:raise ValueError('Observation pose range')
        self.target=float(target)

    def update(self,now,needed,eligible,tracking,stable,region):
        if not np.isfinite(now) or now<0 or now<self.last_time:raise ValueError('Observation pose timestamp')
        self.last_time=float(now)
        if region is not None:
            region=np.asarray(region,float)
            if region.shape!=(2,) or not np.isfinite(region).all():raise ValueError('Observation pose region')
        if not self.active and needed and eligible and tracking and stable and region is not None and now>=self.next_start:
            if self.region is None or np.linalg.norm(region-self.region)>.2:self.region=region.copy();self.attempts=0
            if self.attempts<2:
                self.scan_region=region.copy()
                self.attempts+=1;self.active=True;self.started=now;self.abort_start=-1.;self.state='LOOK_DOWN' if self.target>self.neutral else 'LOOK_UP';self.completed_successfully=False
        if not self.active:return self.pitch
        if (not tracking or not stable) and self.abort_start<0:
            self.abort_start=now;self.abort_pitch=self.pitch
        if self.abort_start>=0:
            t=now-self.abort_start;self.state='RETURN_NEUTRAL'
            self.pitch=self.neutral+(self.abort_pitch-self.neutral)*.5*(1+np.cos(np.pi*min(t/.6,1.)))
            finished=t>=.85
        else:
            t=now-self.started;finished=t>=2.4
            if t<1.2:self.state='LOOK_DOWN' if self.target>self.neutral else 'LOOK_UP';fraction=.5*(1-np.cos(np.pi*t/1.2))
            elif t<1.55:self.state='OBSERVE';fraction=1.
            elif t<2.15:self.state='RETURN_NEUTRAL';fraction=.5*(1+np.cos(np.pi*(t-1.55)/.6))
            else:self.state='SETTLE';fraction=0.
            self.pitch=self.neutral+(self.target-self.neutral)*fraction
        if finished:
            self.completed_successfully=self.abort_start<0
            self.active=False;self.state='IDLE';self.pitch=self.neutral;self.next_start=now+1.
        return float(self.pitch)
