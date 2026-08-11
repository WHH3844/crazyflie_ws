"""Strict mapping from a reference sample to a ROS FullState-like object.

The module deliberately does not import ROS.  Tests can exercise the exact
field mapping with a small stand-in object, while a future flight node can pass
``crazyflie_interfaces.msg.FullState()``.  Validation mirrors the installed
host encoder: position, velocity, acceleration, and angular velocity are all
multiplied by 1000 and stored as signed 16-bit CRTP fields.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from numbers import Real
from typing import Any, Sequence, Tuple


Vector3 = Tuple[float, float, float]
Quaternion = Tuple[float, float, float, float]
_INT16_MIN = -32768
_INT16_MAX = 32767
_WIRE_SCALE = 1000.0


def _finite_tuple(name: str, values: Sequence[Real], length: int) -> tuple[float, ...]:
    if isinstance(values, (str, bytes)):
        raise TypeError(f"{name} must contain {length} real numbers")
    try:
        result = tuple(float(value) for value in values)
    except (TypeError, ValueError) as exc:
        raise TypeError(f"{name} must contain {length} real numbers") from exc
    if len(result) != length:
        raise ValueError(f"{name} must contain exactly {length} values")
    if not all(math.isfinite(value) for value in result):
        raise ValueError(f"{name} must contain only finite values")
    return result


def _validate_wire_vector(name: str, values: Sequence[Real]) -> Vector3:
    vector = _finite_tuple(name, values, 3)
    for axis, value in zip("xyz", vector):
        scaled = value * _WIRE_SCALE
        if scaled < _INT16_MIN or scaled > _INT16_MAX:
            raise ValueError(
                f"{name}.{axis}={value} exceeds FullState CRTP int16 range"
            )
    return vector  # type: ignore[return-value]


@dataclass(frozen=True)
class FullStateValues:
    """Validated values in ROS order and SI units."""

    position: Vector3
    orientation_xyzw: Quaternion
    velocity: Vector3
    angular_velocity: Vector3
    acceleration: Vector3


def validate_full_state_sample(
    sample: Any,
    *,
    quaternion_norm_tolerance: float = 1e-3,
) -> FullStateValues:
    """Validate one reference sample against the actual CRTP type-6 encoder."""

    tolerance = float(quaternion_norm_tolerance)
    if not math.isfinite(tolerance) or tolerance < 0.0:
        raise ValueError("quaternion_norm_tolerance must be finite and non-negative")

    position = _validate_wire_vector("position", sample.position)
    velocity = _validate_wire_vector("velocity", sample.velocity)
    acceleration = _validate_wire_vector("acceleration", sample.acceleration)
    angular_velocity = _validate_wire_vector(
        "angular_velocity", sample.angular_velocity
    )
    orientation = _finite_tuple("orientation", sample.orientation, 4)
    norm = math.sqrt(sum(value * value for value in orientation))
    if abs(norm - 1.0) > tolerance:
        raise ValueError(
            f"orientation quaternion must be unit length; norm={norm:.9g}"
        )

    return FullStateValues(
        position=position,
        orientation_xyzw=orientation,  # type: ignore[arg-type]
        velocity=velocity,
        angular_velocity=angular_velocity,
        acceleration=acceleration,
    )


def populate_full_state_message(
    message: Any,
    sample: Any,
    *,
    stamp: Any,
    frame_id: str = "/world",
    quaternion_norm_tolerance: float = 1e-3,
) -> Any:
    """Populate and return a ``FullState``-compatible message instance.

    ``sample.orientation`` is ROS ``(x, y, z, w)`` order.  The host C++
    callback forwards that same order to its quaternion compressor.
    """

    if not isinstance(frame_id, str) or not frame_id:
        raise ValueError("frame_id must be a non-empty string")
    values = validate_full_state_sample(
        sample, quaternion_norm_tolerance=quaternion_norm_tolerance
    )

    message.header.stamp = stamp
    message.header.frame_id = frame_id
    message.pose.position.x, message.pose.position.y, message.pose.position.z = (
        values.position
    )
    (
        message.pose.orientation.x,
        message.pose.orientation.y,
        message.pose.orientation.z,
        message.pose.orientation.w,
    ) = values.orientation_xyzw
    message.twist.linear.x, message.twist.linear.y, message.twist.linear.z = (
        values.velocity
    )
    (
        message.twist.angular.x,
        message.twist.angular.y,
        message.twist.angular.z,
    ) = values.angular_velocity
    message.acc.x, message.acc.y, message.acc.z = values.acceleration
    return message
