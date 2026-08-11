"""Resolve a configured static obstacle from fixed data or motion capture.

The motion-capture bridge publishes vendor rigid bodies in a
``NamedPoseArray`` on ``/poses``.  :class:`ObstacleSource` deliberately uses
the local receive time, rather than the message header stamp, for freshness
checks.  This avoids comparing clocks owned by different machines.

The public classes in this module do not require ROS merely to be imported.
That keeps configuration, calibration, and health rules unit-testable on a
development machine.  A ROS node is required only when automatic subscription
or :meth:`ObstacleSource.wait_until_resolved` is used.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from numbers import Integral
import statistics
import threading
import time
from typing import Any, Callable, Deque, Mapping, Optional, Sequence, Tuple

try:  # Keep the pure calibration logic importable without a ROS installation.
    import rclpy
    from motion_capture_tracking_interfaces.msg import NamedPoseArray
    from rclpy.qos import qos_profile_sensor_data
except ImportError:  # pragma: no cover - exercised on non-ROS developer hosts.
    rclpy = None
    NamedPoseArray = Any
    qos_profile_sensor_data = None


Vector3 = Tuple[float, float, float]


class ObstacleSourceError(RuntimeError):
    """Base error for unresolved, invalid, stale, or moving obstacles."""


class ObstacleNotReadyError(ObstacleSourceError):
    """Raised when motion capture has not supplied enough valid samples."""


class ObstacleHealthError(ObstacleSourceError):
    """Raise when a frozen mocap obstacle is no longer trustworthy."""


@dataclass(frozen=True)
class ResolvedObstacle:
    """Immutable obstacle pose and geometry used by planning and visualization.

    Attributes:
        name: Mission-local obstacle name.
        center_xyz: Geometric box center in ``world`` coordinates, in metres.
        size_xyz: Full box extents along its body axes, in metres.
        yaw: Calibrated geometric-box yaw in radians, wrapped to
            ``[-pi, pi)``.
        source: Either ``"fixed"`` or ``"mocap"``.
        rigid_body_name: Vendor rigid-body name for a mocap source, otherwise
            ``None``.
    """

    name: str
    center_xyz: Vector3
    size_xyz: Vector3
    yaw: float
    source: str
    rigid_body_name: Optional[str]


@dataclass(frozen=True)
class _PoseSample:
    rigid_origin_xyz: Vector3
    yaw: float
    receive_time_s: float


def _finite_float(value: Any, field: str) -> float:
    """Return *value* as a finite float or raise a configuration error."""

    try:
        result = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{field} must be a finite number") from exc
    if not math.isfinite(result):
        raise ValueError(f"{field} must be a finite number")
    return result


def _vector3(value: Any, field: str, *, positive: bool = False) -> Vector3:
    """Validate a three-element numeric vector."""

    if isinstance(value, (str, bytes)):
        raise ValueError(f"{field} must contain exactly three numbers")
    try:
        values = tuple(value)
    except TypeError as exc:
        raise ValueError(
            f"{field} must contain exactly three numbers"
        ) from exc
    if len(values) != 3:
        raise ValueError(f"{field} must contain exactly three numbers")
    result = tuple(
        _finite_float(component, f"{field}[{index}]")
        for index, component in enumerate(values)
    )
    if positive and any(component <= 0.0 for component in result):
        raise ValueError(
            f"every component of {field} must be greater than zero"
        )
    return result  # type: ignore[return-value]


def _positive_float(
    config: Mapping[str, Any], key: str, default: float
) -> float:
    result = _finite_float(config.get(key, default), key)
    if result <= 0.0:
        raise ValueError(f"{key} must be greater than zero")
    return result


def _nonnegative_float(
    config: Mapping[str, Any], key: str, default: float
) -> float:
    result = _finite_float(config.get(key, default), key)
    if result < 0.0:
        raise ValueError(f"{key} must be non-negative")
    return result


def _wrap_angle(angle: float) -> float:
    """Wrap an angle to ``[-pi, pi)``."""

    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def _angle_delta(angle: float, reference: float) -> float:
    """Return the shortest signed rotation from *reference* to *angle*."""

    return _wrap_angle(angle - reference)


def _yaw_from_quaternion(orientation: Any, norm_tolerance: float) -> float:
    """Validate a geometry-style quaternion and return its yaw."""

    components = tuple(
        _finite_float(
            getattr(orientation, field, None), f"orientation.{field}"
        )
        for field in ("x", "y", "z", "w")
    )
    norm = math.sqrt(sum(component * component for component in components))
    if norm <= 1e-12:
        raise ObstacleSourceError("motion-capture quaternion has zero norm")
    if abs(norm - 1.0) > norm_tolerance:
        raise ObstacleSourceError(
            "motion-capture quaternion norm "
            f"{norm:.6f} exceeds tolerance {norm_tolerance:.6f}"
        )
    x, y, z, w = (component / norm for component in components)
    sin_yaw = 2.0 * (w * z + x * y)
    cos_yaw = 1.0 - 2.0 * (y * y + z * z)
    return _wrap_angle(math.atan2(sin_yaw, cos_yaw))


def _apply_center_offset(
    rigid_origin_xyz: Vector3, yaw: float, center_offset_xyz: Vector3
) -> Vector3:
    """Transform a body-frame centre offset into the world frame."""

    cosine = math.cos(yaw)
    sine = math.sin(yaw)
    offset_x, offset_y, offset_z = center_offset_xyz
    return (
        rigid_origin_xyz[0] + cosine * offset_x - sine * offset_y,
        rigid_origin_xyz[1] + sine * offset_x + cosine * offset_y,
        rigid_origin_xyz[2] + offset_z,
    )


def _geometry_yaw(raw_yaw: float, offset: float) -> float:
    """Apply the calibrated rigid-frame-to-box yaw offset."""

    return _wrap_angle(raw_yaw + offset)


def _position_span(samples: Sequence[_PoseSample]) -> float:
    """Return the largest Euclidean separation in a calibration window."""

    largest_squared = 0.0
    for first_index, first in enumerate(samples):
        for second in samples[first_index + 1:]:
            squared = sum(
                (left - right) ** 2
                for left, right in zip(
                    first.rigid_origin_xyz, second.rigid_origin_xyz
                )
            )
            largest_squared = max(largest_squared, squared)
    return math.sqrt(largest_squared)


def _unwrapped_yaws(samples: Sequence[_PoseSample]) -> Tuple[float, ...]:
    """Unwrap a small stationary yaw window around its first sample."""

    reference = samples[0].yaw
    return tuple(
        reference + _angle_delta(sample.yaw, reference)
        for sample in samples
    )


class ObstacleSource:
    """Resolve and monitor one static box obstacle from a plain dictionary.

    Fixed-source configuration example::

        {
            "name": "wall",
            "source": "fixed",
            "center_xyz": [1.2, 0.0, 0.5],
            "size_xyz": [0.2, 0.8, 1.0],
            "yaw": 0.0,
            "geometry_yaw_offset_rad": 0.0,
            "center_offset_xyz": [0.0, 0.0, 0.0],
        }

    Mocap-source configuration example::

        {
            "name": "wall",
            "source": "mocap",
            "rigid_body_name": "obstacle1",
            "size_xyz": [0.2, 0.8, 1.0],
            "geometry_yaw_offset_rad": 0.0,
            "center_offset_xyz": [0.0, 0.0, 0.5],
            "sample_count": 60,
            "max_position_span_m": 0.01,
            "max_yaw_span_rad": 0.05,
            "max_age_s": 0.25,
            "max_live_drift_m": 0.02,
            "max_live_yaw_drift_rad": 0.10,
        }

    Args:
        config: Ordinary mapping containing the fields above.
        node: Optional ``rclpy`` node.  A mocap source creates a sensor-QoS
            subscription on construction when a node is supplied.  Tests may
            omit it and call :meth:`process_message` directly.
        clock: Optional receive-time function returning seconds.  By default,
            the ROS node clock is used when available, otherwise
            ``time.monotonic``.
    """

    def __init__(
        self,
        config: Mapping[str, Any],
        node: Any = None,
        clock: Optional[Callable[[], float]] = None,
    ) -> None:
        if not isinstance(config, Mapping):
            raise ValueError("obstacle config must be a mapping")

        self._config = dict(config)
        self._node = node
        self._lock = threading.RLock()
        self._subscription = None
        self._latched_input_error: Optional[str] = None
        self._resolved: Optional[ResolvedObstacle] = None
        self._last_sample: Optional[_PoseSample] = None

        source = str(config.get("source", "")).strip().lower()
        if source not in {"fixed", "mocap"}:
            raise ValueError("source must be either 'fixed' or 'mocap'")
        self.source = source

        self.size_xyz = _vector3(
            config.get("size_xyz"), "size_xyz", positive=True
        )
        self.center_offset_xyz = _vector3(
            config.get("center_offset_xyz", (0.0, 0.0, 0.0)),
            "center_offset_xyz",
        )
        self.geometry_yaw_offset_rad = _finite_float(
            config.get("geometry_yaw_offset_rad", 0.0),
            "geometry_yaw_offset_rad",
        )
        self.world_frame = str(config.get("world_frame", "world")).strip()
        if not self.world_frame:
            raise ValueError("world_frame must be a non-empty string")

        self.poses_topic = str(config.get("poses_topic", "/poses")).strip()
        if not self.poses_topic:
            raise ValueError("poses_topic must be a non-empty string")

        if clock is not None:
            self._clock = clock
        elif node is not None:
            self._clock = lambda: node.get_clock().now().nanoseconds / 1e9
        else:
            self._clock = time.monotonic

        if source == "fixed":
            self.rigid_body_name = None
            self.name = str(config.get("name", "obstacle")).strip()
            if not self.name:
                raise ValueError("name must be a non-empty string")
            configured_origin = _vector3(
                config.get("center_xyz"), "center_xyz"
            )
            yaw_value = config.get("yaw", config.get("yaw_rad", 0.0))
            raw_yaw = _wrap_angle(
                _finite_float(yaw_value, "yaw")
            )
            center = _apply_center_offset(
                configured_origin, raw_yaw, self.center_offset_xyz
            )
            self._resolved = ResolvedObstacle(
                name=self.name,
                center_xyz=center,
                size_xyz=self.size_xyz,
                yaw=_geometry_yaw(
                    raw_yaw, self.geometry_yaw_offset_rad),
                source="fixed",
                rigid_body_name=None,
            )
            self.sample_count = 0
            self._samples: Deque[_PoseSample] = deque()
            self.max_position_span_m = 0.0
            self.max_yaw_span_rad = 0.0
            self.max_age_s = math.inf
            self.max_live_drift_m = math.inf
            self.max_live_yaw_drift_rad = math.inf
            self.quaternion_norm_tolerance = 0.0
            return

        rigid_body_name = str(config.get("rigid_body_name", "")).strip()
        if not rigid_body_name:
            raise ValueError(
                "mocap source requires a non-empty rigid_body_name"
            )
        self.rigid_body_name = rigid_body_name
        self.name = str(config.get("name", rigid_body_name)).strip()
        if not self.name:
            raise ValueError("name must be a non-empty string")

        raw_sample_count = config.get("sample_count", 60)
        if isinstance(raw_sample_count, bool) or not isinstance(
            raw_sample_count, Integral
        ):
            raise ValueError("sample_count must be a positive integer")
        self.sample_count = int(raw_sample_count)
        if self.sample_count < 1:
            raise ValueError("sample_count must be a positive integer")

        self.max_position_span_m = _nonnegative_float(
            config, "max_position_span_m", 0.01
        )
        self.max_yaw_span_rad = _nonnegative_float(
            config, "max_yaw_span_rad", 0.05
        )
        self.max_age_s = _positive_float(config, "max_age_s", 0.25)
        self.max_live_drift_m = _nonnegative_float(
            config, "max_live_drift_m", 0.02
        )
        self.max_live_yaw_drift_rad = _nonnegative_float(
            config, "max_live_yaw_drift_rad", 0.10
        )
        self.quaternion_norm_tolerance = _nonnegative_float(
            config, "quaternion_norm_tolerance", 0.05
        )
        self._samples = deque(maxlen=self.sample_count)

        if node is not None:
            if qos_profile_sensor_data is None:
                raise RuntimeError(
                    "ROS motion-capture messages are unavailable in this "
                    "environment"
                )
            self._subscription = node.create_subscription(
                NamedPoseArray,
                self.poses_topic,
                self._ros_callback,
                qos_profile_sensor_data,
            )

    @property
    def is_resolved(self) -> bool:
        """Whether a fixed result exists or mocap calibration was frozen."""

        with self._lock:
            return self._resolved is not None

    @property
    def samples_collected(self) -> int:
        """Return the number of valid samples in the calibration window."""

        with self._lock:
            return len(self._samples)

    @property
    def resolved(self) -> Optional[ResolvedObstacle]:
        """Return the result, or ``None`` before calibration completes."""

        with self._lock:
            return self._resolved

    @property
    def last_receive_time_s(self) -> Optional[float]:
        """Receive time of the latest valid rigid-body pose."""

        with self._lock:
            if self._last_sample is None:
                return None
            return self._last_sample.receive_time_s

    def _ros_callback(self, message: Any) -> None:
        """Latch invalid input so a ROS callback cannot fail silently."""

        try:
            self.process_message(message)
        except (ObstacleSourceError, ValueError) as exc:
            with self._lock:
                self._latched_input_error = str(exc)

    def process_message(
        self, message: Any, received_time_s: Optional[float] = None
    ) -> bool:
        """Validate and consume one ``NamedPoseArray``-like message.

        Args:
            message: An object with ``header.frame_id`` and an iterable
                ``poses`` whose entries have ``name`` and ``pose`` attributes.
            received_time_s: Optional local receive timestamp for deterministic
                tests.  It must share a clock domain with later
                :meth:`assert_healthy` calls.

        Returns:
            ``True`` when the configured rigid body was present, otherwise
            ``False``.  Absence is handled through the freshness timeout.

        Raises:
            ObstacleSourceError: If frame, pose, quaternion, or receive time is
                invalid.  The same failure is latched for health checks.
        """

        if self.source != "mocap":
            raise ObstacleSourceError(
                "fixed obstacle sources do not consume /poses"
            )

        try:
            frame_id = str(message.header.frame_id)
        except AttributeError as exc:
            return self._raise_input_error(
                "/poses message has no header.frame_id", exc
            )
        if frame_id != self.world_frame:
            return self._raise_input_error(
                f"/poses frame is {frame_id!r}; expected {self.world_frame!r}"
            )

        if received_time_s is None:
            received_time_s = self._clock()
        try:
            receive_time = _finite_float(received_time_s, "received_time_s")
        except ValueError as exc:
            return self._raise_input_error(str(exc), exc)

        try:
            named_poses = message.poses
        except AttributeError as exc:
            return self._raise_input_error(
                "/poses message has no poses field", exc
            )

        matching_pose = None
        for named_pose in named_poses:
            if getattr(named_pose, "name", None) == self.rigid_body_name:
                matching_pose = getattr(named_pose, "pose", None)
                break
        if matching_pose is None:
            return False

        try:
            rigid_origin = (
                _finite_float(matching_pose.position.x, "position.x"),
                _finite_float(matching_pose.position.y, "position.y"),
                _finite_float(matching_pose.position.z, "position.z"),
            )
            yaw = _yaw_from_quaternion(
                matching_pose.orientation, self.quaternion_norm_tolerance
            )
        except (AttributeError, ValueError, ObstacleSourceError) as exc:
            return self._raise_input_error(
                f"invalid pose for {self.rigid_body_name}: {exc}", exc
            )

        sample = _PoseSample(rigid_origin, yaw, receive_time)
        with self._lock:
            self._last_sample = sample
            if self._resolved is None:
                self._samples.append(sample)
        return True

    def _raise_input_error(
        self, message: str, cause: Optional[Exception] = None
    ) -> Any:
        """Latch and raise a consistent invalid-input error."""

        with self._lock:
            self._latched_input_error = message
        error = ObstacleSourceError(message)
        if cause is not None:
            raise error from cause
        raise error

    def resolve(self) -> ResolvedObstacle:
        """Return a fixed obstacle or validate and freeze the mocap median.

        The latest ``sample_count`` samples form the calibration window.  The
        window must satisfy both maximum pairwise position span and unwrapped
        yaw span before its component-wise median is accepted.
        """

        with self._lock:
            if self._latched_input_error is not None:
                raise ObstacleSourceError(
                    "invalid motion-capture input: "
                    f"{self._latched_input_error}"
                )
            if self._resolved is not None:
                return self._resolved
            samples = tuple(self._samples)

            if len(samples) < self.sample_count:
                raise ObstacleNotReadyError(
                    f"rigid body {self.rigid_body_name!r}: collected "
                    f"{len(samples)}/{self.sample_count} calibration samples"
                )

            position_span = _position_span(samples)
            if position_span > self.max_position_span_m:
                raise ObstacleSourceError(
                    f"rigid body {self.rigid_body_name!r} is not stationary: "
                    f"position span {position_span:.6f} m exceeds "
                    f"{self.max_position_span_m:.6f} m"
                )

            unwrapped_yaws = _unwrapped_yaws(samples)
            yaw_span = max(unwrapped_yaws) - min(unwrapped_yaws)
            if yaw_span > self.max_yaw_span_rad:
                raise ObstacleSourceError(
                    f"rigid body {self.rigid_body_name!r} is not stationary: "
                    f"yaw span {yaw_span:.6f} rad exceeds "
                    f"{self.max_yaw_span_rad:.6f} rad"
                )

            rigid_origin = tuple(
                statistics.median(
                    sample.rigid_origin_xyz[axis] for sample in samples
                )
                for axis in range(3)
            )
            raw_yaw = _wrap_angle(statistics.median(unwrapped_yaws))
            center = _apply_center_offset(
                rigid_origin, raw_yaw, self.center_offset_xyz
            )
            self._resolved = ResolvedObstacle(
                name=self.name,
                center_xyz=center,  # type: ignore[arg-type]
                size_xyz=self.size_xyz,
                yaw=_geometry_yaw(
                    raw_yaw, self.geometry_yaw_offset_rad),
                source="mocap",
                rigid_body_name=self.rigid_body_name,
            )
            return self._resolved

    # ``freeze`` makes the intended mission transition especially readable.
    freeze = resolve

    def wait_until_resolved(self, timeout_s: float) -> ResolvedObstacle:
        """Spin the supplied ROS node until enough mocap samples can be frozen.

        A wall-clock timeout is used so this method also terminates when ROS
        simulation time is paused.  Callers already managing an executor may
        instead spin externally, inspect :attr:`samples_collected`, and call
        :meth:`resolve` themselves.
        """

        if self._resolved is not None:
            return self._resolved
        if self._node is None or rclpy is None:
            raise RuntimeError(
                "wait_until_resolved requires an rclpy node"
            )
        timeout = _positive_float(
            {"timeout_s": timeout_s}, "timeout_s", 1.0
        )
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self._lock:
                if self._latched_input_error is not None:
                    raise ObstacleSourceError(
                        "invalid motion-capture input: "
                        f"{self._latched_input_error}"
                    )
                enough_samples = len(self._samples) >= self.sample_count
            if enough_samples:
                return self.resolve()
            remaining = deadline - time.monotonic()
            rclpy.spin_once(
                self._node,
                timeout_sec=min(0.05, max(remaining, 0.0)),
            )
        raise ObstacleNotReadyError(
            f"timed out after {timeout:.3f} s waiting for rigid body "
            f"{self.rigid_body_name!r}: collected "
            f"{self.samples_collected}/{self.sample_count} samples"
        )

    def assert_healthy(self, now_s: Optional[float] = None) -> None:
        """Fail if the frozen mocap obstacle is stale or has moved.

        Fixed obstacles are configuration constants and therefore require no
        live check.  For mocap obstacles, freshness uses the receive
        timestamp; translation is measured at the configured geometric centre
        (after the body-frame offset), and calibrated geometry yaw uses the
        shortest angular difference.  A constant geometry-yaw offset therefore
        never looks like live obstacle rotation.

        Args:
            now_s: Current time in the receive clock domain.  Omit to use the
                source's configured clock.
        """

        with self._lock:
            if self._resolved is None:
                raise ObstacleNotReadyError(
                    "obstacle has not been resolved and frozen"
                )
            if self.source == "fixed":
                return
            if self._latched_input_error is not None:
                raise ObstacleHealthError(
                    "invalid motion-capture input: "
                    f"{self._latched_input_error}"
                )
            latest = self._last_sample
            resolved = self._resolved

        if latest is None:  # Defensive; resolution necessarily needs samples.
            raise ObstacleHealthError("no live motion-capture obstacle pose")
        current_time = self._clock() if now_s is None else now_s
        try:
            current_time = _finite_float(current_time, "now_s")
        except ValueError as exc:
            raise ObstacleHealthError(str(exc)) from exc
        age = current_time - latest.receive_time_s
        if age < -1e-6:
            raise ObstacleHealthError(
                "current time precedes the latest obstacle receive timestamp"
            )
        if age > self.max_age_s:
            raise ObstacleHealthError(
                f"rigid body {self.rigid_body_name!r} is stale: "
                f"age {age:.3f} s exceeds {self.max_age_s:.3f} s"
            )

        latest_center = _apply_center_offset(
            latest.rigid_origin_xyz,
            latest.yaw,
            self.center_offset_xyz,
        )
        drift = math.sqrt(
            sum(
                (current - frozen) ** 2
                for current, frozen in zip(
                    latest_center, resolved.center_xyz
                )
            )
        )
        if drift > self.max_live_drift_m:
            raise ObstacleHealthError(
                f"rigid body {self.rigid_body_name!r} moved {drift:.6f} m; "
                f"limit is {self.max_live_drift_m:.6f} m"
            )

        latest_geometry_yaw = _geometry_yaw(
            latest.yaw, self.geometry_yaw_offset_rad)
        yaw_drift = abs(_angle_delta(
            latest_geometry_yaw, resolved.yaw))
        if yaw_drift > self.max_live_yaw_drift_rad:
            raise ObstacleHealthError(
                f"rigid body {self.rigid_body_name!r} yaw changed "
                f"{yaw_drift:.6f} rad; limit is "
                f"{self.max_live_yaw_drift_rad:.6f} rad"
            )


def resolve_fixed_obstacle(config: Mapping[str, Any]) -> ResolvedObstacle:
    """Validate and resolve one ``source: fixed`` configuration."""

    source = ObstacleSource(config)
    if source.source != "fixed":
        raise ValueError("resolve_fixed_obstacle requires source: fixed")
    return source.resolve()
