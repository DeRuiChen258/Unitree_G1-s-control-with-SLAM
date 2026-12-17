"""Map a known float32 SensorBase accumulator to the physics scheduler clock."""
import numpy as np


class SensorClock:
    def __init__(self, dt):
        if not np.isfinite(dt) or dt<=0:raise ValueError("physics dt")
        self.dt=float(dt);self.device_dt=np.float32(dt);self.raw_expected=np.float32(0.);self.step=0

    def advance(self):
        self.raw_expected=np.float32(self.raw_expected+self.device_dt);self.step+=1

    def observe(self, raw, physics_time):
        if not np.isfinite(raw) or not np.isfinite(physics_time):raise ValueError("nonfinite sensor clock")
        if abs(physics_time-self.step*self.dt)>1e-8:raise ValueError("physics scheduler clock mismatch")
        # This is a verified model of the installed SensorBase float32 addition,
        # not a relaxed future-data TTL. Dropped/stale frames remain rejected by
        # sequence/freshness guards in the controller and vision worker.
        allowance=max(1e-6,2*float(np.spacing(self.raw_expected)))
        if abs(raw-float(self.raw_expected))>allowance:raise ValueError("sensor clock differs from its float32 accumulator model")
        return float(physics_time)
