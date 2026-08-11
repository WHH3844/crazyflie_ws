"""Self-consistent, ROS-independent FullState reference generation.

The Stage 2B excitation is defined from a smooth scalar velocity profile.  Its
position is the analytic integral of that velocity, and its acceleration is
the analytic derivative.  Generating all three quantities from the same
profile prevents contradictory commands such as a fixed position paired with
a non-zero velocity.

This module intentionally has no ROS imports so reference generation and its
consistency checks can run in dry-run tests on any Python 3 installation.
"""

from __future__ import annotations

import bisect
import math
from dataclasses import dataclass
from numbers import Real
from typing import Iterator, Sequence, Tuple, Union


Vector3 = Tuple[float, float, float]
Quaternion = Tuple[float, float, float, float]

PHASE_PROFILE_HOLD_BEFORE = "PROFILE_HOLD_BEFORE"
PHASE_PROFILE_RAMP_UP = "PROFILE_RAMP_UP"
PHASE_PROFILE_CONSTANT = "PROFILE_CONSTANT"
PHASE_PROFILE_RAMP_DOWN = "PROFILE_RAMP_DOWN"
PHASE_PROFILE_HOLD_AFTER = "PROFILE_HOLD_AFTER"

_PHASES = (
    PHASE_PROFILE_HOLD_BEFORE,
    PHASE_PROFILE_RAMP_UP,
    PHASE_PROFILE_CONSTANT,
    PHASE_PROFILE_RAMP_DOWN,
    PHASE_PROFILE_HOLD_AFTER,
)
_AXIS_INDEX = {"x": 0, "y": 1, "z": 2}
_ZERO_VECTOR: Vector3 = (0.0, 0.0, 0.0)


def _finite_float(name: str, value: Real) -> float:
    if isinstance(value, bool) or not isinstance(value, Real):
        raise TypeError(f"{name} must be a real number")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{name} must be finite")
    return result


def _fixed_length_tuple(name: str, values: Sequence[Real], length: int) -> tuple:
    if isinstance(values, (str, bytes)):
        raise TypeError(f"{name} must be a sequence of {length} real numbers")
    try:
        result = tuple(
            _finite_float(f"{name}[{index}]", value)
            for index, value in enumerate(values)
        )
    except TypeError as exc:
        raise TypeError(f"{name} must be a sequence of {length} real numbers") from exc
    if len(result) != length:
        raise ValueError(f"{name} must contain exactly {length} values")
    return result


def _normalise_quaternion(values: Sequence[Real]) -> Quaternion:
    quaternion = _fixed_length_tuple("orientation", values, 4)
    norm = math.sqrt(sum(component * component for component in quaternion))
    if norm <= 1e-12:
        raise ValueError("orientation quaternion must have non-zero norm")
    return tuple(component / norm for component in quaternion)  # type: ignore[return-value]


@dataclass(frozen=True)
class ProfileConfig:
    """Configuration for one five-segment velocity excitation.

    ``target_velocity_mps`` carries the direction sign.  Durations are in
    seconds and ``sample_rate_hz`` is the reference-generation frequency.
    Hold and constant durations may be zero; both ramp durations must be
    strictly positive so velocity and acceleration remain well-defined.
    """

    axis: str = "x"
    target_velocity_mps: float = 0.05
    hold_before_s: float = 3.0
    ramp_up_s: float = 0.5
    constant_s: float = 2.0
    ramp_down_s: float = 0.5
    hold_after_s: float = 3.0
    sample_rate_hz: float = 50.0

    def __post_init__(self) -> None:
        if not isinstance(self.axis, str):
            raise TypeError("axis must be one of 'x', 'y', or 'z'")
        axis = self.axis.lower()
        if axis not in _AXIS_INDEX:
            raise ValueError("axis must be one of 'x', 'y', or 'z'")
        object.__setattr__(self, "axis", axis)

        target_velocity = _finite_float(
            "target_velocity_mps", self.target_velocity_mps
        )
        if target_velocity == 0.0:
            raise ValueError("target_velocity_mps must be non-zero")
        object.__setattr__(self, "target_velocity_mps", target_velocity)

        for field_name in ("hold_before_s", "constant_s", "hold_after_s"):
            value = _finite_float(field_name, getattr(self, field_name))
            if value < 0.0:
                raise ValueError(f"{field_name} must be non-negative")
            object.__setattr__(self, field_name, value)

        for field_name in ("ramp_up_s", "ramp_down_s"):
            value = _finite_float(field_name, getattr(self, field_name))
            if value <= 0.0:
                raise ValueError(f"{field_name} must be greater than zero")
            object.__setattr__(self, field_name, value)

        sample_rate = _finite_float("sample_rate_hz", self.sample_rate_hz)
        if sample_rate <= 0.0:
            raise ValueError("sample_rate_hz must be greater than zero")
        object.__setattr__(self, "sample_rate_hz", sample_rate)

    @property
    def sample_period_s(self) -> float:
        return 1.0 / self.sample_rate_hz

    @property
    def duration_s(self) -> float:
        return sum(self.segment_durations_s)

    @property
    def segment_durations_s(self) -> Tuple[float, float, float, float, float]:
        return (
            self.hold_before_s,
            self.ramp_up_s,
            self.constant_s,
            self.ramp_down_s,
            self.hold_after_s,
        )

    @property
    def segment_boundaries_s(self) -> Tuple[float, float, float, float, float]:
        boundaries = []
        elapsed = 0.0
        for duration in self.segment_durations_s:
            elapsed += duration
            boundaries.append(elapsed)
        return tuple(boundaries)  # type: ignore[return-value]


@dataclass(frozen=True)
class ReferenceSample:
    """One complete reference sample, ready to map into a FullState message."""

    stream_sequence: int
    time_s: float
    reference_dt_s: float
    phase: str
    segment_id: int
    position: Vector3
    orientation: Quaternion
    velocity: Vector3
    angular_velocity: Vector3
    acceleration: Vector3


@dataclass(frozen=True)
class ReferenceConsistencyReport:
    """Finite-difference comparison of the generated p/v/a reference."""

    interval_count: int
    max_position_velocity_error_mps: float
    rms_position_velocity_error_mps: float
    max_velocity_acceleration_error_mps2: float
    rms_velocity_acceleration_error_mps2: float
    position_tolerance_mps: float
    acceleration_tolerance_mps2: float
    passed: bool

    @property
    def is_consistent(self) -> bool:
        return self.passed


@dataclass(frozen=True)
class ReferenceTrajectory:
    """Immutable generated trajectory with sequence and time-based access."""

    config: ProfileConfig
    initial_position: Vector3
    orientation: Quaternion
    samples: Tuple[ReferenceSample, ...]

    def __len__(self) -> int:
        return len(self.samples)

    def __iter__(self) -> Iterator[ReferenceSample]:
        return iter(self.samples)

    def __getitem__(
        self, index: Union[int, slice]
    ) -> Union[ReferenceSample, Tuple[ReferenceSample, ...]]:
        return self.samples[index]

    @property
    def duration_s(self) -> float:
        return self.config.duration_s

    @property
    def sample_period_s(self) -> float:
        return self.config.sample_period_s

    @property
    def sample_times_s(self) -> Tuple[float, ...]:
        return tuple(sample.time_s for sample in self.samples)

    def sample_at(self, time_s: Real) -> ReferenceSample:
        """Evaluate the analytic reference at an arbitrary elapsed time.

        Exact scheduled times return the pre-generated sample.  Other in-range
        times are evaluated analytically and receive the preceding scheduled
        sequence number.  This lets a monotonic timer query the reference
        without introducing interpolation inconsistency.
        """

        elapsed = _finite_float("time_s", time_s)
        tolerance = max(1e-12, self.duration_s * 1e-12)
        if elapsed < -tolerance or elapsed > self.duration_s + tolerance:
            raise ValueError(
                f"time_s must be in [0, {self.duration_s}], got {elapsed}"
            )
        elapsed = min(max(elapsed, 0.0), self.duration_s)

        times = self.sample_times_s
        insertion = bisect.bisect_left(times, elapsed)
        for candidate in (insertion, insertion - 1):
            if 0 <= candidate < len(times) and math.isclose(
                times[candidate], elapsed, rel_tol=0.0, abs_tol=tolerance
            ):
                return self.samples[candidate]

        sequence = max(0, insertion - 1)
        return _evaluate_sample(
            config=self.config,
            initial_position=self.initial_position,
            orientation=self.orientation,
            time_s=elapsed,
            stream_sequence=sequence,
            reference_dt_s=self.sample_period_s,
        )


def _smoothstep5(u: float) -> float:
    """Quintic smoothstep with zero first and second derivative at endpoints."""

    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u))


def _smoothstep5_derivative(u: float) -> float:
    return 30.0 * u * u * (1.0 - u) * (1.0 - u)


def _smoothstep5_integral(u: float) -> float:
    return u**4 * (2.5 + u * (-3.0 + u))


def _scalar_reference(config: ProfileConfig, time_s: float) -> tuple:
    """Return ``(displacement, velocity, acceleration, phase, segment_id)``."""

    b_hold, b_up, b_constant, b_down, _ = config.segment_boundaries_s
    target = config.target_velocity_mps

    if time_s < b_hold:
        return 0.0, 0.0, 0.0, PHASE_PROFILE_HOLD_BEFORE, 0

    ramp_up_displacement = 0.5 * target * config.ramp_up_s
    if time_s < b_up:
        u = (time_s - b_hold) / config.ramp_up_s
        velocity = target * _smoothstep5(u)
        acceleration = target * _smoothstep5_derivative(u) / config.ramp_up_s
        displacement = (
            target * config.ramp_up_s * _smoothstep5_integral(u)
        )
        return (
            displacement,
            velocity,
            acceleration,
            PHASE_PROFILE_RAMP_UP,
            1,
        )

    constant_displacement = ramp_up_displacement
    if time_s < b_constant:
        displacement = constant_displacement + target * (time_s - b_up)
        return displacement, target, 0.0, PHASE_PROFILE_CONSTANT, 2

    ramp_down_start = constant_displacement + target * config.constant_s
    if time_s < b_down:
        u = (time_s - b_constant) / config.ramp_down_s
        smooth = _smoothstep5(u)
        displacement = ramp_down_start + target * config.ramp_down_s * (
            u - _smoothstep5_integral(u)
        )
        velocity = target * (1.0 - smooth)
        acceleration = -target * _smoothstep5_derivative(u) / config.ramp_down_s
        return (
            displacement,
            velocity,
            acceleration,
            PHASE_PROFILE_RAMP_DOWN,
            3,
        )

    final_displacement = ramp_down_start + 0.5 * target * config.ramp_down_s
    return final_displacement, 0.0, 0.0, PHASE_PROFILE_HOLD_AFTER, 4


def _evaluate_sample(
    *,
    config: ProfileConfig,
    initial_position: Vector3,
    orientation: Quaternion,
    time_s: float,
    stream_sequence: int,
    reference_dt_s: float,
) -> ReferenceSample:
    displacement, speed, acceleration_scalar, phase, segment_id = _scalar_reference(
        config, time_s
    )
    axis_index = _AXIS_INDEX[config.axis]

    position = list(initial_position)
    position[axis_index] += displacement
    velocity = [0.0, 0.0, 0.0]
    velocity[axis_index] = speed
    acceleration = [0.0, 0.0, 0.0]
    acceleration[axis_index] = acceleration_scalar

    return ReferenceSample(
        stream_sequence=stream_sequence,
        time_s=time_s,
        reference_dt_s=reference_dt_s,
        phase=phase,
        segment_id=segment_id,
        position=tuple(position),  # type: ignore[arg-type]
        orientation=orientation,
        velocity=tuple(velocity),  # type: ignore[arg-type]
        angular_velocity=_ZERO_VECTOR,
        acceleration=tuple(acceleration),  # type: ignore[arg-type]
    )


def _sample_times(duration_s: float, sample_rate_hz: float) -> Tuple[float, ...]:
    period = 1.0 / sample_rate_hz
    exact_intervals = duration_s * sample_rate_hz
    nearest_intervals = round(exact_intervals)
    if math.isclose(
        exact_intervals, nearest_intervals, rel_tol=1e-12, abs_tol=1e-12
    ):
        interval_count = int(nearest_intervals)
        times = [index * period for index in range(interval_count + 1)]
        times[-1] = duration_s
        return tuple(times)

    interval_count = int(math.floor(exact_intervals))
    times = [index * period for index in range(interval_count + 1)]
    times.append(duration_s)
    return tuple(times)


def generate_reference(
    config: ProfileConfig,
    initial_position: Sequence[Real] = (0.0, 0.0, 0.0),
    orientation: Sequence[Real] = (0.0, 0.0, 0.0, 1.0),
) -> ReferenceTrajectory:
    """Generate a complete sampled Stage 2B reference trajectory.

    ``orientation`` follows ROS quaternion order ``(x, y, z, w)``.  It is
    normalized once and then held exactly constant for every sample.
    """

    if not isinstance(config, ProfileConfig):
        raise TypeError("config must be a ProfileConfig")
    position_tuple = _fixed_length_tuple("initial_position", initial_position, 3)
    orientation_tuple = _normalise_quaternion(orientation)
    times = _sample_times(config.duration_s, config.sample_rate_hz)
    samples = []
    previous_time = 0.0
    for sequence, time_s in enumerate(times):
        reference_dt_s = 0.0 if sequence == 0 else time_s - previous_time
        samples.append(
            _evaluate_sample(
                config=config,
                initial_position=position_tuple,  # type: ignore[arg-type]
                orientation=orientation_tuple,
                time_s=time_s,
                stream_sequence=sequence,
                reference_dt_s=reference_dt_s,
            )
        )
        previous_time = time_s
    return ReferenceTrajectory(
        config=config,
        initial_position=position_tuple,  # type: ignore[arg-type]
        orientation=orientation_tuple,
        samples=tuple(samples),
    )


def _validate_tolerance(name: str, value: Real) -> float:
    tolerance = _finite_float(name, value)
    if tolerance < 0.0:
        raise ValueError(f"{name} must be non-negative")
    return tolerance


def check_reference_consistency(
    trajectory: ReferenceTrajectory,
    *,
    position_tolerance_mps: Real = 1e-3,
    acceleration_tolerance_mps2: Real = 2e-2,
) -> ReferenceConsistencyReport:
    """Check ``dp/dt ~= v`` and ``dv/dt ~= a`` on every sample interval.

    Secant derivatives are compared with the analytic reference at each
    interval midpoint.  This handles segment boundaries and a possible short
    final interval without relying on a uniform-grid finite difference.
    """

    if not isinstance(trajectory, ReferenceTrajectory):
        raise TypeError("trajectory must be a ReferenceTrajectory")
    position_tolerance = _validate_tolerance(
        "position_tolerance_mps", position_tolerance_mps
    )
    acceleration_tolerance = _validate_tolerance(
        "acceleration_tolerance_mps2", acceleration_tolerance_mps2
    )
    if len(trajectory.samples) < 2:
        raise ValueError("trajectory must contain at least two samples")

    position_errors = []
    acceleration_errors = []
    for first, second in zip(trajectory.samples, trajectory.samples[1:]):
        dt = second.time_s - first.time_s
        if dt <= 0.0:
            raise ValueError("trajectory sample times must be strictly increasing")
        midpoint = trajectory.sample_at(first.time_s + 0.5 * dt)
        for axis_index in range(3):
            position_derivative = (
                second.position[axis_index] - first.position[axis_index]
            ) / dt
            velocity_derivative = (
                second.velocity[axis_index] - first.velocity[axis_index]
            ) / dt
            position_errors.append(
                abs(position_derivative - midpoint.velocity[axis_index])
            )
            acceleration_errors.append(
                abs(velocity_derivative - midpoint.acceleration[axis_index])
            )

    max_position_error = max(position_errors)
    max_acceleration_error = max(acceleration_errors)
    rms_position_error = math.sqrt(
        sum(error * error for error in position_errors) / len(position_errors)
    )
    rms_acceleration_error = math.sqrt(
        sum(error * error for error in acceleration_errors)
        / len(acceleration_errors)
    )
    return ReferenceConsistencyReport(
        interval_count=len(trajectory.samples) - 1,
        max_position_velocity_error_mps=max_position_error,
        rms_position_velocity_error_mps=rms_position_error,
        max_velocity_acceleration_error_mps2=max_acceleration_error,
        rms_velocity_acceleration_error_mps2=rms_acceleration_error,
        position_tolerance_mps=position_tolerance,
        acceleration_tolerance_mps2=acceleration_tolerance,
        passed=(
            max_position_error <= position_tolerance
            and max_acceleration_error <= acceleration_tolerance
        ),
    )


def assert_reference_consistent(
    trajectory: ReferenceTrajectory,
    *,
    position_tolerance_mps: Real = 1e-3,
    acceleration_tolerance_mps2: Real = 2e-2,
) -> ReferenceConsistencyReport:
    """Return a consistency report, or raise ``AssertionError`` if it fails."""

    report = check_reference_consistency(
        trajectory,
        position_tolerance_mps=position_tolerance_mps,
        acceleration_tolerance_mps2=acceleration_tolerance_mps2,
    )
    if not report.passed:
        raise AssertionError(
            "reference is inconsistent: "
            f"max |dp/dt-v|={report.max_position_velocity_error_mps:.6g} m/s "
            f"(tolerance {report.position_tolerance_mps:.6g}), "
            "max |dv/dt-a|="
            f"{report.max_velocity_acceleration_error_mps2:.6g} m/s^2 "
            f"(tolerance {report.acceleration_tolerance_mps2:.6g})"
        )
    return report
