"""Bounded traditional PD outer loop for a three-point suspended payload."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .math3d import tilt_angle_from_normal


@dataclass(frozen=True)
class PayloadControllerOutput:
    target_positions_m: np.ndarray
    common_correction_m: np.ndarray
    differential_height_m: np.ndarray
    tilt_error_world: np.ndarray
    payload_normal_world: np.ndarray
    tilt_angle_rad: float
    payload_position_error_m: np.ndarray
    payload_velocity_error_mps: np.ndarray


class PayloadPDController:
    """Position PD plus payload-normal PD allocated to differential UAV heights.

    The support directions are inferred from the captured hover geometry.  They
    are normalized, so the tilt gains directly mean metres of virtual leveling
    action per radian and do not pretend that unmeasured cable tension is known.
    """

    def __init__(
        self,
        support_directions_xy,
        payload_up_body,
        center_kp=(0.030, 0.030, 0.10),
        center_kd_s=(0.015, 0.015, 0.04),
        tilt_kp_m_per_rad: float = 0.01125,
        tilt_kd_m_s_per_rad: float = 0.002,
        maximum_common_xy_m: float = 0.03,
        maximum_common_z_m: float = 0.02,
        maximum_common_xy_rate_mps: float = 0.12,
        maximum_common_z_rate_mps: float = 0.04,
        maximum_differential_z_m: float = 0.015,
        maximum_differential_z_rate_mps: float = 0.030,
        maximum_total_feedback_m: float = 0.045,
        allocation_regularization: float = 1.0e-6,
    ) -> None:
        directions = np.asarray(support_directions_xy, dtype=float)
        if directions.shape != (3, 2) or not np.all(np.isfinite(directions)):
            raise ValueError("support_directions_xy must be a finite 3x2 array")
        norms = np.linalg.norm(directions, axis=1)
        if np.any(norms < 1.0e-6):
            raise ValueError("support directions must be nonzero")
        self.support_directions_xy = directions / norms[:, None]
        self.payload_up_body = self._unit_vector(payload_up_body, "payload_up_body")
        self.center_kp = self._gain_vector(center_kp, "center_kp")
        self.center_kd_s = self._gain_vector(center_kd_s, "center_kd_s")
        self.tilt_kp_m_per_rad = float(tilt_kp_m_per_rad)
        self.tilt_kd_m_s_per_rad = float(tilt_kd_m_s_per_rad)
        self.maximum_common_xy_m = float(maximum_common_xy_m)
        self.maximum_common_z_m = float(maximum_common_z_m)
        self.maximum_common_xy_rate_mps = float(maximum_common_xy_rate_mps)
        self.maximum_common_z_rate_mps = float(maximum_common_z_rate_mps)
        self.maximum_differential_z_m = float(maximum_differential_z_m)
        self.maximum_differential_z_rate_mps = float(
            maximum_differential_z_rate_mps
        )
        self.maximum_total_feedback_m = float(maximum_total_feedback_m)
        self.allocation_regularization = float(allocation_regularization)
        positive = (
            self.tilt_kp_m_per_rad,
            self.tilt_kd_m_s_per_rad,
            self.maximum_common_xy_m,
            self.maximum_common_z_m,
            self.maximum_common_xy_rate_mps,
            self.maximum_common_z_rate_mps,
            self.maximum_differential_z_m,
            self.maximum_differential_z_rate_mps,
            self.maximum_total_feedback_m,
            self.allocation_regularization,
        )
        if any(not np.isfinite(value) or value <= 0.0 for value in positive):
            raise ValueError("controller gains and limits must be positive and finite")

        radial_x = self.support_directions_xy[:, 0]
        radial_y = self.support_directions_xy[:, 1]
        self._allocation = np.vstack([radial_y, -radial_x, np.ones(3)])
        if float(np.linalg.cond(self._allocation)) > 100.0:
            raise ValueError("captured UAV support geometry is nearly singular")
        self._previous_common = np.zeros(3)
        self._previous_differential = np.zeros(3)

    def reset(self) -> None:
        self._previous_common.fill(0.0)
        self._previous_differential.fill(0.0)

    def compute(
        self,
        nominal_uav_positions_m,
        desired_payload_position_m,
        desired_payload_velocity_mps,
        actual_payload_position_m,
        payload_rotation_body_to_world,
        payload_linear_velocity_world_mps,
        payload_angular_velocity_world_rad_s,
        dt_s: float,
        activation_scale: float = 1.0,
    ) -> PayloadControllerOutput:
        nominal = self._positions(nominal_uav_positions_m, "nominal_uav_positions_m")
        desired_position = self._vector(
            desired_payload_position_m, "desired_payload_position_m"
        )
        desired_velocity = self._vector(
            desired_payload_velocity_mps, "desired_payload_velocity_mps"
        )
        actual_position = self._vector(
            actual_payload_position_m, "actual_payload_position_m"
        )
        linear_velocity = self._vector(
            payload_linear_velocity_world_mps,
            "payload_linear_velocity_world_mps",
        )
        angular_velocity = self._vector(
            payload_angular_velocity_world_rad_s,
            "payload_angular_velocity_world_rad_s",
        )
        rotation = np.asarray(payload_rotation_body_to_world, dtype=float)
        if rotation.shape != (3, 3) or not np.all(np.isfinite(rotation)):
            raise ValueError("payload rotation must be a finite 3x3 matrix")
        dt = float(dt_s)
        scale = float(activation_scale)
        if not np.isfinite(dt) or dt <= 0.0:
            raise ValueError("dt_s must be positive and finite")
        if not np.isfinite(scale) or not 0.0 <= scale <= 1.0:
            raise ValueError("activation_scale must be in [0, 1]")

        position_error = desired_position - actual_position
        velocity_error = desired_velocity - linear_velocity
        raw_common = self.center_kp * position_error + self.center_kd_s * velocity_error
        raw_common[:2] = self._clip_norm(raw_common[:2], self.maximum_common_xy_m)
        raw_common[2] = float(
            np.clip(raw_common[2], -self.maximum_common_z_m, self.maximum_common_z_m)
        )
        raw_common *= scale
        common = self._rate_limit_common(raw_common, dt)

        payload_normal = rotation @ self.payload_up_body
        payload_normal = self._unit_vector(payload_normal, "payload_normal_world")
        world_up = np.asarray([0.0, 0.0, 1.0])
        tilt_error = np.cross(world_up, payload_normal)
        virtual_leveling = np.asarray(
            [
                -self.tilt_kp_m_per_rad * tilt_error[0]
                - self.tilt_kd_m_s_per_rad * angular_velocity[0],
                -self.tilt_kp_m_per_rad * tilt_error[1]
                - self.tilt_kd_m_s_per_rad * angular_velocity[1],
                0.0,
            ]
        )
        gram = self._allocation @ self._allocation.T
        differential = self._allocation.T @ np.linalg.solve(
            gram + self.allocation_regularization * np.eye(3),
            virtual_leveling,
        )
        differential -= np.mean(differential)
        maximum_abs = float(np.max(np.abs(differential)))
        if maximum_abs > self.maximum_differential_z_m:
            differential *= self.maximum_differential_z_m / maximum_abs
        differential *= scale
        differential = self._rate_limit_differential(differential, dt)

        feedback = np.broadcast_to(common, (3, 3)).copy()
        feedback[:, 2] += differential
        for index, norm in enumerate(np.linalg.norm(feedback, axis=1)):
            if norm > self.maximum_total_feedback_m:
                feedback[index] *= self.maximum_total_feedback_m / norm
        targets = nominal + feedback

        return PayloadControllerOutput(
            target_positions_m=targets,
            common_correction_m=common.copy(),
            differential_height_m=differential.copy(),
            tilt_error_world=tilt_error,
            payload_normal_world=payload_normal,
            tilt_angle_rad=tilt_angle_from_normal(payload_normal),
            payload_position_error_m=position_error,
            payload_velocity_error_mps=velocity_error,
        )

    def _rate_limit_common(self, target, dt: float) -> np.ndarray:
        delta = np.asarray(target, dtype=float) - self._previous_common
        delta[:2] = self._clip_norm(
            delta[:2], self.maximum_common_xy_rate_mps * dt
        )
        delta[2] = float(
            np.clip(
                delta[2],
                -self.maximum_common_z_rate_mps * dt,
                self.maximum_common_z_rate_mps * dt,
            )
        )
        self._previous_common += delta
        return self._previous_common.copy()

    def _rate_limit_differential(self, target, dt: float) -> np.ndarray:
        delta = np.asarray(target, dtype=float) - self._previous_differential
        maximum_step = self.maximum_differential_z_rate_mps * dt
        largest_step = float(np.max(np.abs(delta)))
        if largest_step > maximum_step:
            delta *= maximum_step / largest_step
        self._previous_differential += delta
        self._previous_differential -= np.mean(self._previous_differential)
        return self._previous_differential.copy()

    @staticmethod
    def _clip_norm(value, maximum_norm: float) -> np.ndarray:
        output = np.asarray(value, dtype=float).copy()
        norm = float(np.linalg.norm(output))
        if norm > maximum_norm:
            output *= maximum_norm / norm
        return output

    @staticmethod
    def _vector(value, label: str) -> np.ndarray:
        result = np.asarray(value, dtype=float)
        if result.shape != (3,) or not np.all(np.isfinite(result)):
            raise ValueError(f"{label} must contain three finite values")
        return result.copy()

    @classmethod
    def _unit_vector(cls, value, label: str) -> np.ndarray:
        result = cls._vector(value, label)
        norm = float(np.linalg.norm(result))
        if norm <= 1.0e-9:
            raise ValueError(f"{label} norm is zero")
        return result / norm

    @staticmethod
    def _gain_vector(value, label: str) -> np.ndarray:
        result = np.asarray(value, dtype=float)
        if result.shape != (3,) or not np.all(np.isfinite(result)) or np.any(result < 0.0):
            raise ValueError(f"{label} must contain three finite nonnegative values")
        return result.copy()

    @staticmethod
    def _positions(value, label: str) -> np.ndarray:
        result = np.asarray(value, dtype=float)
        if result.shape != (3, 3) or not np.all(np.isfinite(result)):
            raise ValueError(f"{label} must be a finite 3x3 array")
        return result.copy()


def support_directions_from_positions(uav_positions_m) -> np.ndarray:
    positions = np.asarray(uav_positions_m, dtype=float)
    if positions.shape != (3, 3) or not np.all(np.isfinite(positions)):
        raise ValueError("uav_positions_m must be a finite 3x3 array")
    centered = positions[:, :2] - np.mean(positions[:, :2], axis=0)
    norms = np.linalg.norm(centered, axis=1)
    if np.any(norms < 0.05):
        raise ValueError("a UAV is too close to the captured formation center")
    return centered / norms[:, None]
