"""Strict online input boundary. Simulator objects and evaluator outputs cannot be packed."""
from dataclasses import dataclass, fields
import numpy as np


def snapshot(value, dtype, shape):
    if not isinstance(value, np.ndarray) or value.dtype != np.dtype(dtype) or value.shape != shape:
        raise ValueError(f"Expected explicit {dtype} array with shape {shape}")
    out = np.array(value, copy=True, order="C")
    out.flags.writeable = False
    return out


@dataclass(frozen=True)
class Observation:
    timestamp: float
    sequence: int
    rgb: np.ndarray
    depth_m: np.ndarray
    imu_acc_b: np.ndarray
    imu_gyro_b: np.ndarray
    joint_pos: np.ndarray
    joint_vel: np.ndarray
    foot_contact: np.ndarray

    @classmethod
    def from_packet(cls, packet):
        if type(packet) is not dict or set(packet) != {f.name for f in fields(cls)}:
            raise ValueError("Packet must contain exactly the online sensor whitelist")
        return cls(**packet)

    def __post_init__(self):
        # Direct dataclass construction must obey the same boundary as from_packet.
        packet = {f.name: getattr(self, f.name) for f in fields(self)}
        if type(packet["timestamp"]) not in (float, int) or not np.isfinite(packet["timestamp"]) or packet["timestamp"] < 0:
            raise ValueError("Invalid simulation timestamp")
        if type(packet["sequence"]) is not int or packet["sequence"] < 0:
            raise ValueError("Invalid sequence")
        rgb = packet["rgb"]
        if not isinstance(rgb, np.ndarray) or rgb.ndim != 3 or rgb.shape[2] != 3 or min(rgb.shape[:2]) <= 0:
            raise ValueError("RGB must be HxWx3")
        n = packet["joint_pos"].shape[0] if isinstance(packet["joint_pos"], np.ndarray) and packet["joint_pos"].ndim == 1 else 0
        if n != 29:
            raise ValueError("This audited model requires explicit 29-joint ordering")
        values = {
            "rgb": snapshot(rgb, "uint8", rgb.shape),
            "depth_m": snapshot(packet["depth_m"], "float32", rgb.shape[:2]),
            "imu_acc_b": snapshot(packet["imu_acc_b"], "float32", (3,)),
            "imu_gyro_b": snapshot(packet["imu_gyro_b"], "float32", (3,)),
            "joint_pos": snapshot(packet["joint_pos"], "float32", (29,)),
            "joint_vel": snapshot(packet["joint_vel"], "float32", (29,)),
            "foot_contact": snapshot(packet["foot_contact"], "bool", (2,)),
        }
        for name in ("imu_acc_b", "imu_gyro_b", "joint_pos", "joint_vel"):
            if not np.isfinite(values[name]).all():
                raise ValueError("Invalid proprioception")
        object.__setattr__(self, "timestamp", float(packet["timestamp"]))
        for name, value in values.items():
            object.__setattr__(self, name, value)


class ObservationClock:
    def __init__(self, max_age_s):
        if not np.isfinite(max_age_s) or max_age_s <= 0:
            raise ValueError("max_age_s must be explicit and positive")
        self.max_age_s = max_age_s
        self.last_sequence = -1
        self.last_timestamp = -1.

    def accept(self, observation, now):
        if not isinstance(observation, Observation) or not np.isfinite(now):
            raise ValueError("Expected an actual Observation and finite simulation time")
        if observation.sequence <= self.last_sequence or observation.timestamp <= self.last_timestamp:
            raise ValueError("Replayed or unordered sensor packet")
        if not 0 <= now - observation.timestamp <= self.max_age_s:
            raise ValueError("Future or stale sensor packet")
        self.last_sequence = observation.sequence
        self.last_timestamp = observation.timestamp
        return observation
