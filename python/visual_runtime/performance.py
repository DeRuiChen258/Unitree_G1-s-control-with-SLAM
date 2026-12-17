"""Bounded, exact wall-time observations; never schedules or changes control."""
from array import array
import json
from pathlib import Path
import time
import numpy as np
from .evidence import RecordStream


class PerformanceRecorder:
    def __init__(self, output, maximum_steps, physics_dt, control_dt, mirror_json=True):
        self.output = Path(output)
        self.maximum_steps = int(maximum_steps)
        if self.maximum_steps < 1 or physics_dt <= 0 or control_dt < physics_dt:
            raise ValueError("Performance recording bounds")
        self.physics_dt = float(physics_dt);self.control_dt = float(control_dt)
        self.values = {};self.deadlines = {};self.current = {};self.completed_steps = 0
        self.stream = RecordStream(self.output, mirror_json=mirror_json)
        self.started = time.perf_counter();self.previous_control = None;self.closed = False

    def record(self, stage, seconds, deadline=None):
        if self.closed or not np.isfinite(seconds) or seconds < 0:
            raise ValueError("Performance wall interval")
        values = self.values.setdefault(stage, array("d"))
        if len(values) >= self.maximum_steps:
            raise RuntimeError("Performance sample capacity exhausted")
        values.append(float(seconds)*1000.)
        if stage in self.current:
            raise ValueError("Duplicate performance stage within a physics step")
        self.current[stage] = float(seconds)*1000.
        if deadline is not None:
            if not np.isfinite(deadline) or deadline <= 0:
                raise ValueError("Performance deadline")
            previous = self.deadlines.setdefault(stage, float(deadline)*1000.)
            if previous != float(deadline)*1000.:
                raise ValueError("Performance stage deadline changed")

    def control_started(self, wall_time):
        if self.previous_control is not None:
            self.record("control_start_interval", wall_time-self.previous_control, self.control_dt)
        self.previous_control = wall_time

    def finish_step(self, timestamp):
        if self.completed_steps >= self.maximum_steps:
            raise RuntimeError("Performance step capacity exhausted")
        self.stream.append(dict(physics_timestamp=float(timestamp), completed_physics_step=True, wall_ms=self.current))
        self.current = {};self.completed_steps += 1

    def close(self, stopped=None):
        if self.closed: return
        elapsed = (time.perf_counter() if stopped is None else stopped)-self.started
        self.closed = True
        if self.current:
            self.stream.append(dict(completed_physics_step=False, wall_ms=self.current))
        self.stream.close()
        stages = {}
        for stage, values in self.values.items():
            a = np.frombuffer(values, dtype=np.float64)
            p = np.percentile(a, [50, 95, 99])
            limit = self.deadlines.get(stage)
            stages[stage] = dict(samples=len(a), p50_ms=float(p[0]), p95_ms=float(p[1]), p99_ms=float(p[2]),
                                 maximum_ms=float(a.max()), total_ms=float(a.sum()), deadline_ms=limit,
                                 deadline_exceedances=int((a > limit).sum()) if limit is not None else None)
        duration = self.completed_steps*self.physics_dt
        report = dict(scope="Observed wall time in the instrumented simulation loop; no hard realtime claim. Includes audit/recording overhead; excludes startup and teardown.",
                      completed_physics_steps=self.completed_steps, simulated_seconds=duration,
                      loop_wall_seconds=elapsed, real_time_factor=duration/elapsed if elapsed > 0 else None,
                      configured_physics_hz=1./self.physics_dt, configured_control_hz=1./self.control_dt,
                      sample_capacity_per_stage=self.maximum_steps, stages=stages)
        self.output.with_suffix(".summary.json").write_text(json.dumps(report, indent=2, allow_nan=False))
        return report
