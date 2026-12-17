"""Timing estimates from measured load events; never a source of contact force."""
from collections import deque
import numpy as np


class MeasuredGaitClock:
    def __init__(self,nominal_period=.55,debounce=.02):
        self.nominal_period=float(nominal_period);self.debounce=float(debounce)
        self.stable=np.zeros(2,bool);self.pending=self.stable.copy();self.pending_since=np.zeros(2)
        self.last_touchdown=np.full(2,np.nan);self.liftoff=np.zeros(2)
        self.period_samples=deque(maxlen=12);self.swing_samples=deque(maxlen=12);self.last_time=-1.

    @property
    def period(self):return float(np.median(self.period_samples)) if self.period_samples else self.nominal_period

    @property
    def swing_duration(self):return float(np.median(self.swing_samples)) if self.swing_samples else .38*self.period

    def update(self,bearing,now):
        bearing=np.asarray(bearing,dtype=bool)
        if bearing.shape!=(2,) or not np.isfinite(now) or now<0 or now<self.last_time:raise ValueError('Measured gait clock schema/time')
        self.last_time=float(now)
        for side in range(2):
            if bearing[side]!=self.pending[side]:
                self.pending[side]=bearing[side];self.pending_since[side]=now
            if self.pending[side]==self.stable[side] or now-self.pending_since[side]<self.debounce-1e-9:continue
            event=self.pending_since[side];self.stable[side]=self.pending[side]
            if self.stable[side]:
                old=self.last_touchdown[side]
                if np.isfinite(old) and .35<event-old<1.2:self.period_samples.append(float(event-old))
                if np.isfinite(old) and .04<event-self.liftoff[side]<.7:self.swing_samples.append(float(event-self.liftoff[side]))
                self.last_touchdown[side]=event
            else:self.liftoff[side]=event

    def landing_delay(self,side,now,minimum=.06):
        if side not in [0,1] or not np.isfinite(now) or now<self.last_time or not np.isfinite(minimum) or minimum<=0:
            raise ValueError('Gait landing estimate schema/time')
        # A pending release can already explain an airborne WBC mode, while
        # a brief force dropout must not reset the learned touchdown clock.
        start=self.liftoff[side] if not self.stable[side] else (self.pending_since[side] if not self.pending[side] else now)
        age=max(0.,now-start)
        return max(float(minimum),self.swing_duration-age)
