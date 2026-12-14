"""Experimental ground-constrained chained stereo/IMU backend."""
from __future__ import annotations

import numpy as np

from aegis_vio.estimation.ekf import rotation_matrix
from aegis_vio.estimation.ground_constraints import stationary_biases, update_ground_velocity
from aegis_vio.estimation.stereo_inertial import StereoInertial


class GroundConstrainedInertial(StereoInertial):
    def __init__(self, vo, ekf, adaptive=True):
        super().__init__(vo, ekf, adaptive=adaptive)
        self.start_ns = self.previous_ns = None
        self.accels, self.gyros = [], []
        self.ready = False
        self.last_constraint_ns = None
        self.ground_updates = self.ground_rejected = 0

    def push_imu(self, timestamp_ns, accel, gyro):
        t = int(timestamp_ns)
        if not self.ready:
            if self.start_ns is None:
                self.start_ns = t
            if self.previous_ns is not None and not 0 < t-self.previous_ns <= 250_000_000:
                raise ValueError("Invalid stationary IMU timestamps")
            self.previous_ns = t
            self.accels.append(np.asarray(accel, float).reshape(3))
            self.gyros.append(np.asarray(gyro, float).reshape(3))
            if t-self.start_ns < 750_000_000:
                return
            s = self.ekf.state
            expected = rotation_matrix(s.q_wb).T @ (-self.ekf.gravity)
            s.b_a, s.b_g = stationary_biases(self.accels, self.gyros, expected)
            s.v_wb[:] = 0.
            self.ready = True
            self.last_constraint_ns = t
            self.accels.clear()
            self.gyros.clear()
            super().push_imu(t, accel, gyro)
            return
        super().push_imu(t, accel, gyro)
        if t-self.last_constraint_ns >= 100_000_000:
            result = update_ground_velocity(self.ekf)
            self.last_constraint_ns = t
            self.ground_updates += int(result["updated"])
            self.ground_rejected += int(not result["updated"])

    def push_stereo(self, timestamp_ns, left, right):
        if not self.ready:
            return False
        return super().push_stereo(timestamp_ns, left, right)
