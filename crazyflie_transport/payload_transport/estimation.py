"""Timestamp-aware filtered motion estimates for NOKOV rigid bodies."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .math3d import (
    align_quaternion_sign,
    angular_velocity_world,
    low_pass_alpha,
    normalize_quaternion_xyzw,
    quaternion_to_rotation_matrix,
)


@dataclass(frozen=True)
class MotionEstimate:
    timestamp_s: float
    position_m: np.ndarray
    quaternion_xyzw: np.ndarray
    rotation_body_to_world: np.ndarray
    linear_velocity_world_mps: np.ndarray
    angular_velocity_world_rad_s: np.ndarray
    derivative_valid: bool


class RigidBodyMotionEstimator:
    """Low-pass filtered finite differences using the real mocap timestamp."""

    def __init__(
        self,
        velocity_cutoff_hz: float = 4.0,
        angular_velocity_cutoff_hz: float = 6.0,
        minimum_dt_s: float = 0.001,
        maximum_dt_s: float = 0.15,
        maximum_position_jump_m: float = 0.40,
        maximum_angular_velocity_rad_s: float = 25.0,
    ) -> None:
        self.velocity_cutoff_hz = float(velocity_cutoff_hz)
        self.angular_velocity_cutoff_hz = float(angular_velocity_cutoff_hz)
        self.minimum_dt_s = float(minimum_dt_s)
        self.maximum_dt_s = float(maximum_dt_s)
        self.maximum_position_jump_m = float(maximum_position_jump_m)
        self.maximum_angular_velocity_rad_s = float(maximum_angular_velocity_rad_s)
        if self.minimum_dt_s <= 0.0 or self.maximum_dt_s <= self.minimum_dt_s:
            raise ValueError("invalid estimator dt bounds")
        self._previous = None
        self._linear_velocity = np.zeros(3)
        self._angular_velocity = np.zeros(3)

    def reset(self) -> None:
        self._previous = None
        self._linear_velocity.fill(0.0)
        self._angular_velocity.fill(0.0)

    def update(self, timestamp_s, position_m, quaternion_xyzw) -> MotionEstimate:
        timestamp = float(timestamp_s)
        position = np.asarray(position_m, dtype=float)
        if not np.isfinite(timestamp):
            raise ValueError("timestamp_s must be finite")
        if position.shape != (3,) or not np.all(np.isfinite(position)):
            raise ValueError("position_m must contain three finite values")
        quaternion = normalize_quaternion_xyzw(quaternion_xyzw)
        derivative_valid = False

        if self._previous is not None:
            previous_time, previous_position, previous_quaternion = self._previous
            quaternion = align_quaternion_sign(previous_quaternion, quaternion)
            dt = timestamp - previous_time
            position_jump = float(np.linalg.norm(position - previous_position))
            if (
                self.minimum_dt_s <= dt <= self.maximum_dt_s
                and position_jump <= self.maximum_position_jump_m
            ):
                raw_linear = (position - previous_position) / dt
                raw_angular = angular_velocity_world(
                    previous_quaternion, quaternion, dt
                )
                if float(np.linalg.norm(raw_angular)) <= self.maximum_angular_velocity_rad_s:
                    linear_alpha = low_pass_alpha(self.velocity_cutoff_hz, dt)
                    angular_alpha = low_pass_alpha(
                        self.angular_velocity_cutoff_hz, dt
                    )
                    self._linear_velocity += linear_alpha * (
                        raw_linear - self._linear_velocity
                    )
                    self._angular_velocity += angular_alpha * (
                        raw_angular - self._angular_velocity
                    )
                    derivative_valid = True

        if self._previous is None or timestamp > self._previous[0]:
            self._previous = (timestamp, position.copy(), quaternion.copy())

        return MotionEstimate(
            timestamp_s=timestamp,
            position_m=position.copy(),
            quaternion_xyzw=quaternion.copy(),
            rotation_body_to_world=quaternion_to_rotation_matrix(quaternion),
            linear_velocity_world_mps=self._linear_velocity.copy(),
            angular_velocity_world_rad_s=self._angular_velocity.copy(),
            derivative_valid=derivative_valid,
        )

