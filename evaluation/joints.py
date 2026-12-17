"""Independent completed-physics-step joint limit checks; no actuator output."""
import numpy as np


class JointLimitAudit:
    def __init__(self, names, position, velocity, effort, position_tolerance=.001):
        self.names = list(names)
        count = len(self.names)
        self.position = np.asarray(position, dtype=float).copy()
        self.velocity = np.asarray(velocity, dtype=float).copy()
        self.effort = np.asarray(effort, dtype=float).copy()
        if (len(set(self.names)) != count or self.position.shape != (count, 2)
                or self.velocity.shape != (count,) or self.effort.shape != (count,)
                or not all(np.isfinite(x).all() for x in [self.position, self.velocity, self.effort])
                or np.any(self.position[:, 0] >= self.position[:, 1])
                or np.any(self.velocity <= 0) or np.any(self.effort <= 0)
                or not np.isfinite(position_tolerance) or position_tolerance < 0):
            raise ValueError("Independent joint limit schema")
        self.tolerances = np.array([position_tolerance, 1e-6, 1e-4])
        self.peak = np.zeros(3)
        self.violating_steps = np.zeros(3, dtype=int)
        self.first_violation = None
        self.samples = 0

    def sample(self, timestamp, q, dq, torque):
        arrays = [np.asarray(x, dtype=float) for x in [q, dq, torque]]
        if not np.isfinite(timestamp) or any(x.shape != self.velocity.shape or not np.isfinite(x).all() for x in arrays):
            raise ValueError("Independent joint sample schema")
        q, dq, torque = arrays
        excess = np.array([np.maximum(self.position[:, 0]-q, q-self.position[:, 1]),
                           abs(dq)-self.velocity, abs(torque)-self.effort])
        worst = np.maximum(excess.max(axis=1), 0.)
        violating = worst > self.tolerances
        self.samples += 1
        self.peak = np.maximum(self.peak, worst)
        self.violating_steps += violating
        if violating.any() and self.first_violation is None:
            self.first_violation = dict(timestamp=float(timestamp), violations=[
                dict(quantity=["position_rad", "velocity_radps", "actuator_torque_Nm"][i],
                     joint=self.names[int(excess[i].argmax())], excess=float(worst[i]))
                for i in np.flatnonzero(violating)])

    def summary(self):
        return dict(source="Every completed physics step; actual joint encoders and integrator actuator force",
                    samples=self.samples, pass_limits=bool(self.samples and not self.violating_steps.any()),
                    peak_excess=dict(zip(["position_rad", "velocity_radps", "actuator_torque_Nm"], self.peak.tolist())),
                    violating_steps=dict(zip(["position", "velocity", "torque"], self.violating_steps.tolist())),
                    first_violation=self.first_violation)
