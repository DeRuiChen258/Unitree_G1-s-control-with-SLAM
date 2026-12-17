"""Sensor-only adapter for Newton's six-axis IMU, which has no orientation field.

Integrates body gyro from the stationary reset prior. No scene/robot state, external
localization, contact update or visual pose enters this adapter. Drift is evaluated
separately; this is a documented simulator difference from the onboard IMU AHRS.
"""
import numpy as np
from scipy.spatial.transform import Rotation


class ImuAttitudeAdapter:
    def __init__(self):
        self.rotation = Rotation.identity()
        self.timestamp = None
        self.previous_gyro = None

    def update(self, timestamp, gyro, acceleration):
        gyro = np.asarray(gyro, float); acceleration = np.asarray(acceleration, float)
        if gyro.shape != (3,) or acceleration.shape != (3,) or not np.isfinite(np.r_[timestamp,gyro,acceleration]).all():
            raise ValueError('Finite six-axis IMU schema')
        if self.timestamp is None:
            # At legal stationary reset, accelerometer measures upward gravity.
            norm = np.linalg.norm(acceleration)
            if 8. < norm < 12.:
                self.rotation = Rotation.align_vectors([[0.,0.,1.]], [acceleration/norm])[0]
        else:
            dt = timestamp-self.timestamp
            if not 0. < dt <= .02:
                raise ValueError('Nonmonotonic/gapped IMU')
            self.rotation = self.rotation*Rotation.from_rotvec(.5*(self.previous_gyro+gyro)*dt)
        self.timestamp = float(timestamp); self.previous_gyro = gyro.copy()
        return self.rotation.inv().apply([0.,0.,-1.]).astype(np.float32)
