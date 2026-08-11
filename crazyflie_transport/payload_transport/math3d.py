"""Small quaternion helpers with ROS ``xyzw`` values at module boundaries."""

from __future__ import annotations

from math import atan2, pi

import numpy as np


_EPSILON = 1.0e-12


def normalize_quaternion_xyzw(quaternion) -> np.ndarray:
    value = np.asarray(quaternion, dtype=float)
    if value.shape != (4,) or not np.all(np.isfinite(value)):
        raise ValueError("quaternion must contain four finite xyzw values")
    norm = float(np.linalg.norm(value))
    if norm <= _EPSILON:
        raise ValueError("quaternion norm is zero")
    return value / norm


def align_quaternion_sign(previous, current) -> np.ndarray:
    previous_value = normalize_quaternion_xyzw(previous)
    current_value = normalize_quaternion_xyzw(current)
    if float(np.dot(previous_value, current_value)) < 0.0:
        current_value = -current_value
    return current_value


def quaternion_conjugate_xyzw(quaternion) -> np.ndarray:
    x, y, z, w = normalize_quaternion_xyzw(quaternion)
    return np.asarray([-x, -y, -z, w])


def quaternion_multiply_xyzw(left, right) -> np.ndarray:
    lx, ly, lz, lw = normalize_quaternion_xyzw(left)
    rx, ry, rz, rw = normalize_quaternion_xyzw(right)
    value = np.asarray(
        [
            lw * rx + lx * rw + ly * rz - lz * ry,
            lw * ry - lx * rz + ly * rw + lz * rx,
            lw * rz + lx * ry - ly * rx + lz * rw,
            lw * rw - lx * rx - ly * ry - lz * rz,
        ]
    )
    return normalize_quaternion_xyzw(value)


def quaternion_to_rotation_matrix(quaternion) -> np.ndarray:
    x, y, z, w = normalize_quaternion_xyzw(quaternion)
    return np.asarray(
        [
            [
                1.0 - 2.0 * (y * y + z * z),
                2.0 * (x * y - z * w),
                2.0 * (x * z + y * w),
            ],
            [
                2.0 * (x * y + z * w),
                1.0 - 2.0 * (x * x + z * z),
                2.0 * (y * z - x * w),
            ],
            [
                2.0 * (x * z - y * w),
                2.0 * (y * z + x * w),
                1.0 - 2.0 * (x * x + y * y),
            ],
        ]
    )


def quaternion_yaw(quaternion) -> float:
    x, y, z, w = normalize_quaternion_xyzw(quaternion)
    return float(atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))


def average_quaternions_xyzw(quaternions) -> np.ndarray:
    values = [normalize_quaternion_xyzw(value) for value in quaternions]
    if not values:
        raise ValueError("at least one quaternion is required")
    reference = values[0]
    aligned = [
        (-value if float(np.dot(reference, value)) < 0.0 else value)
        for value in values
    ]
    return normalize_quaternion_xyzw(np.mean(aligned, axis=0))


def angular_velocity_world(previous, current, dt_s: float) -> np.ndarray:
    dt = float(dt_s)
    if not np.isfinite(dt) or dt <= 0.0:
        raise ValueError("dt_s must be positive and finite")
    previous_value = normalize_quaternion_xyzw(previous)
    current_value = align_quaternion_sign(previous_value, current)
    delta = quaternion_multiply_xyzw(
        current_value, quaternion_conjugate_xyzw(previous_value)
    )
    if delta[3] < 0.0:
        delta = -delta
    vector = delta[:3]
    vector_norm = float(np.linalg.norm(vector))
    if vector_norm <= _EPSILON:
        return np.zeros(3)
    angle = 2.0 * atan2(vector_norm, float(delta[3]))
    if angle > pi:
        angle -= 2.0 * pi
    return vector * (angle / (vector_norm * dt))


def low_pass_alpha(cutoff_hz: float, dt_s: float) -> float:
    cutoff = float(cutoff_hz)
    dt = float(dt_s)
    if dt <= 0.0:
        raise ValueError("dt_s must be positive")
    if cutoff <= 0.0:
        return 1.0
    return float(1.0 - np.exp(-2.0 * pi * cutoff * dt))


def tilt_angle_from_normal(normal_world) -> float:
    normal = np.asarray(normal_world, dtype=float)
    if normal.shape != (3,) or not np.all(np.isfinite(normal)):
        raise ValueError("normal_world must be a finite xyz vector")
    norm = float(np.linalg.norm(normal))
    if norm <= _EPSILON:
        raise ValueError("normal_world norm is zero")
    return float(np.arccos(np.clip(normal[2] / norm, -1.0, 1.0)))

