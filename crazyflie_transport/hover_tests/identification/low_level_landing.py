"""ROS-independent low-level landing reference and safety state machine.

The module deliberately does not send commands.  A caller supplies samples from
one clock domain and executes the actions in :class:`LandingDecision`.  This
keeps the safety ordering testable without ROS, a radio, or a Crazyflie.

The nominal ordering is intentionally strict::

    FullState descent -> ground-relative touchdown confirmation
    -> atomic callback gate/backlog cancel/exact-stop-ACK/disarm service
    -> independent service-result and armed-clear Status confirmation
    -> ground-only exact notifySetpointsStop packet link ACK -> finished

Before touchdown, a latched fault keeps streaming the last safe FullState and
never requests disarm or priority cleanup.  Touchdown is an irreversible latch:
after it, FullState never resumes and an unconfirmed ground action requires
operator intervention.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from numbers import Integral, Real
from typing import Hashable, Optional, Sequence, Tuple


Vector2 = Tuple[float, float]
Vector3 = Tuple[float, float, float]
QuaternionXYZW = Tuple[float, float, float, float]

SUPERVISOR_INFO_IS_ARMED = 0x0002
AUDITED_SUPERVISOR_KNOWN_MASK = 0x07FF
_TIME_ABS_TOLERANCE_S = 1e-6


def _duration_reached(elapsed_s: float, required_s: float) -> bool:
    """Compare durations without rejecting an exact decimal boundary by one ULP."""

    return elapsed_s >= required_s or math.isclose(
        elapsed_s,
        required_s,
        rel_tol=0.0,
        abs_tol=_TIME_ABS_TOLERANCE_S,
    )


_QUINTIC_PEAK_FIRST_DERIVATIVE = 15.0 / 8.0
_QUINTIC_PEAK_SECOND_DERIVATIVE = 10.0 * math.sqrt(3.0) / 3.0


def _finite_float(name: str, value: Real) -> float:
    if isinstance(value, bool) or not isinstance(value, Real):
        raise TypeError(f"{name} must be a real number")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{name} must be finite")
    return result


def _finite_tuple(name: str, values: Sequence[Real], length: int) -> tuple:
    if isinstance(values, (str, bytes)):
        raise TypeError(f"{name} must be a sequence of {length} real numbers")
    try:
        result = tuple(
            _finite_float(f"{name}[{index}]", value)
            for index, value in enumerate(values)
        )
    except TypeError as exc:
        raise TypeError(
            f"{name} must be a sequence of {length} real numbers"
        ) from exc
    if len(result) != length:
        raise ValueError(f"{name} must contain exactly {length} values")
    return result


def _sample_identity(sample_id: Hashable) -> Hashable:
    if sample_id is None:
        raise ValueError("sample_id must not be None")
    try:
        hash(sample_id)
    except TypeError as exc:
        raise TypeError("sample_id must be hashable") from exc
    return sample_id


@dataclass(frozen=True)
class FullStateSetpoint:
    """One complete FullState command using ROS quaternion order ``xyzw``."""

    position: Vector3
    velocity: Vector3
    acceleration: Vector3
    orientation_xyzw: QuaternionXYZW
    angular_velocity: Vector3 = (0.0, 0.0, 0.0)

    def __post_init__(self) -> None:
        object.__setattr__(self, "position", _finite_tuple("position", self.position, 3))
        object.__setattr__(self, "velocity", _finite_tuple("velocity", self.velocity, 3))
        object.__setattr__(
            self, "acceleration", _finite_tuple("acceleration", self.acceleration, 3)
        )
        orientation = _finite_tuple("orientation_xyzw", self.orientation_xyzw, 4)
        if math.sqrt(sum(value * value for value in orientation)) <= 1e-12:
            raise ValueError("orientation_xyzw must have non-zero norm")
        # Do not reorder or normalize it: the caller supplied ROS xyzw and the
        # landing profile must preserve exactly that attitude command.
        object.__setattr__(self, "orientation_xyzw", orientation)
        object.__setattr__(
            self,
            "angular_velocity",
            _finite_tuple("angular_velocity", self.angular_velocity, 3),
        )

    @property
    def orientation(self) -> QuaternionXYZW:
        """Alias matching ``ReferenceSample`` for the shared message mapper."""

        return self.orientation_xyzw


@dataclass(frozen=True)
class QuinticLandingProfile:
    """C2-continuous vertical profile with analytic position/velocity/acceleration.

    ``duration_s`` is the smallest duration satisfying ``min_duration_s`` and
    the exact peak speed and acceleration bounds for quintic smoothstep.
    Horizontal position and the ROS-order ``xyzw`` quaternion are held fixed.
    """

    start_z: float
    target_z: float
    hold_xy: Vector2 = (0.0, 0.0)
    orientation_xyzw: QuaternionXYZW = (0.0, 0.0, 0.0, 1.0)
    max_speed_mps: float = 0.20
    max_accel_mps2: float = 0.50
    min_duration_s: float = 1.0
    duration_s: float = field(init=False)

    def __post_init__(self) -> None:
        start_z = _finite_float("start_z", self.start_z)
        target_z = _finite_float("target_z", self.target_z)
        if target_z > start_z:
            raise ValueError("target_z must not be above start_z for landing")
        hold_xy = _finite_tuple("hold_xy", self.hold_xy, 2)
        orientation = _finite_tuple("orientation_xyzw", self.orientation_xyzw, 4)
        if math.sqrt(sum(value * value for value in orientation)) <= 1e-12:
            raise ValueError("orientation_xyzw must have non-zero norm")

        max_speed = _finite_float("max_speed_mps", self.max_speed_mps)
        max_accel = _finite_float("max_accel_mps2", self.max_accel_mps2)
        min_duration = _finite_float("min_duration_s", self.min_duration_s)
        if max_speed <= 0.0:
            raise ValueError("max_speed_mps must be greater than zero")
        if max_accel <= 0.0:
            raise ValueError("max_accel_mps2 must be greater than zero")
        if min_duration <= 0.0:
            raise ValueError("min_duration_s must be greater than zero")

        distance = abs(target_z - start_z)
        speed_duration = (
            _QUINTIC_PEAK_FIRST_DERIVATIVE * distance / max_speed
        )
        accel_duration = math.sqrt(
            _QUINTIC_PEAK_SECOND_DERIVATIVE * distance / max_accel
        )

        object.__setattr__(self, "start_z", start_z)
        object.__setattr__(self, "target_z", target_z)
        object.__setattr__(self, "hold_xy", hold_xy)
        object.__setattr__(self, "orientation_xyzw", orientation)
        object.__setattr__(self, "max_speed_mps", max_speed)
        object.__setattr__(self, "max_accel_mps2", max_accel)
        object.__setattr__(self, "min_duration_s", min_duration)
        object.__setattr__(
            self,
            "duration_s",
            max(min_duration, speed_duration, accel_duration),
        )

    @property
    def distance_m(self) -> float:
        return abs(self.target_z - self.start_z)

    @property
    def peak_speed_mps(self) -> float:
        return (
            _QUINTIC_PEAK_FIRST_DERIVATIVE
            * self.distance_m
            / self.duration_s
        )

    @property
    def peak_accel_mps2(self) -> float:
        return (
            _QUINTIC_PEAK_SECOND_DERIVATIVE
            * self.distance_m
            / (self.duration_s * self.duration_s)
        )

    def sample(self, elapsed_s: Real) -> FullStateSetpoint:
        """Evaluate the analytic profile, clamping to either endpoint."""

        elapsed = _finite_float("elapsed_s", elapsed_s)
        elapsed = min(max(elapsed, 0.0), self.duration_s)
        u = elapsed / self.duration_s

        u2 = u * u
        u3 = u2 * u
        u4 = u3 * u
        u5 = u4 * u
        smooth = 10.0 * u3 - 15.0 * u4 + 6.0 * u5
        smooth_d1 = 30.0 * u2 * (1.0 - u) * (1.0 - u)
        smooth_d2 = 60.0 * u - 180.0 * u2 + 120.0 * u3

        displacement = self.target_z - self.start_z
        z = self.start_z + displacement * smooth
        vz = displacement * smooth_d1 / self.duration_s
        az = displacement * smooth_d2 / (self.duration_s * self.duration_s)

        if elapsed <= 0.0:
            z, vz, az = self.start_z, 0.0, 0.0
        elif elapsed >= self.duration_s:
            z, vz, az = self.target_z, 0.0, 0.0

        return FullStateSetpoint(
            position=(self.hold_xy[0], self.hold_xy[1], z),
            velocity=(0.0, 0.0, vz),
            acceleration=(0.0, 0.0, az),
            orientation_xyzw=self.orientation_xyzw,
            angular_velocity=(0.0, 0.0, 0.0),
        )


def make_quintic_landing_profile(
    *,
    start_z: Real,
    target_z: Real,
    max_speed: Real,
    max_accel: Real,
    min_duration: Real,
    hold_xy: Sequence[Real] = (0.0, 0.0),
    orientation_xyzw: Sequence[Real] = (0.0, 0.0, 0.0, 1.0),
) -> QuinticLandingProfile:
    """Convenience factory using the short limit names from flight configs."""

    return QuinticLandingProfile(
        start_z=start_z,
        target_z=target_z,
        hold_xy=hold_xy,
        orientation_xyzw=orientation_xyzw,
        max_speed_mps=max_speed,
        max_accel_mps2=max_accel,
        min_duration_s=min_duration,
    )


@dataclass(frozen=True)
class ProfileConsistencyReport:
    finite: bool
    limits_satisfied: bool
    max_position_velocity_error_mps: float
    max_velocity_acceleration_error_mps2: float
    passed: bool


def check_profile_consistency(
    profile: QuinticLandingProfile,
    *,
    sample_count: int = 1001,
    position_velocity_tolerance_mps: float = 1e-4,
    velocity_acceleration_tolerance_mps2: float = 1e-3,
) -> ProfileConsistencyReport:
    """Numerically cross-check analytic ``p/v/a`` and exact peak limits."""

    if isinstance(sample_count, bool) or not isinstance(sample_count, Integral):
        raise TypeError("sample_count must be an integer")
    if sample_count < 3:
        raise ValueError("sample_count must be at least 3")
    p_tol = _finite_float(
        "position_velocity_tolerance_mps", position_velocity_tolerance_mps
    )
    a_tol = _finite_float(
        "velocity_acceleration_tolerance_mps2",
        velocity_acceleration_tolerance_mps2,
    )
    if p_tol < 0.0 or a_tol < 0.0:
        raise ValueError("consistency tolerances must be non-negative")

    dt = profile.duration_s / (sample_count - 1)
    samples = tuple(profile.sample(index * dt) for index in range(sample_count))
    finite = all(
        math.isfinite(value)
        for sample in samples
        for values in (
            sample.position,
            sample.velocity,
            sample.acceleration,
            sample.orientation_xyzw,
            sample.angular_velocity,
        )
        for value in values
    )
    position_errors = []
    acceleration_errors = []
    for index in range(1, sample_count - 1):
        dz_dt = (
            samples[index + 1].position[2]
            - samples[index - 1].position[2]
        ) / (2.0 * dt)
        dv_dt = (
            samples[index + 1].velocity[2]
            - samples[index - 1].velocity[2]
        ) / (2.0 * dt)
        position_errors.append(abs(dz_dt - samples[index].velocity[2]))
        acceleration_errors.append(abs(dv_dt - samples[index].acceleration[2]))

    max_position_error = max(position_errors, default=0.0)
    max_acceleration_error = max(acceleration_errors, default=0.0)
    limit_tolerance = 1e-12
    limits_satisfied = (
        profile.peak_speed_mps <= profile.max_speed_mps + limit_tolerance
        and profile.peak_accel_mps2
        <= profile.max_accel_mps2 + limit_tolerance
    )
    passed = (
        finite
        and limits_satisfied
        and max_position_error <= p_tol
        and max_acceleration_error <= a_tol
    )
    return ProfileConsistencyReport(
        finite=finite,
        limits_satisfied=limits_satisfied,
        max_position_velocity_error_mps=max_position_error,
        max_velocity_acceleration_error_mps2=max_acceleration_error,
        passed=passed,
    )


@dataclass(frozen=True)
class MocapSample:
    """One raw mocap position sample; velocity is derived from distinct samples."""

    sample_id: Hashable
    timestamp_s: float
    position: Vector3


@dataclass(frozen=True)
class StatusSample:
    """One validated Status sample carrying the firmware supervisor bitfield.

    ``valid`` must be false for the all-zero transport placeholder identified by
    the Stage 2B Status contract.  An invalid sample can never confirm disarm;
    a valid sample containing bits outside the exact audited mask fails closed.
    """

    sample_id: Hashable
    timestamp_s: float
    supervisor_info: int
    valid: bool

    @property
    def armed(self) -> bool:
        return bool(self.supervisor_info & SUPERVISOR_INFO_IS_ARMED)


@dataclass(frozen=True)
class StopDisarmResult:
    """Independent evidence from the atomic quiesce/stop/disarm service."""

    request_id: Hashable
    timestamp_s: float
    accepted: bool
    firmware_response_received: bool
    low_level_quiesced: bool
    stop_link_acked: bool


def stop_disarm_result_from_service_response(
    request_id: Hashable,
    timestamp_s: Real,
    response: object,
) -> StopDisarmResult:
    """Fail-closed adapter contract for the future atomic stop executor."""

    return StopDisarmResult(
        request_id=request_id,
        timestamp_s=float(timestamp_s),
        accepted=getattr(response, "accepted", False) is True,
        firmware_response_received=(
            getattr(response, "firmware_response_received", False) is True
        ),
        low_level_quiesced=(
            getattr(response, "low_level_quiesced", False) is True
        ),
        stop_link_acked=getattr(response, "stop_link_acked", False) is True,
    )


@dataclass(frozen=True)
class NotifyResult:
    """Audited evidence for one exact single-vehicle notify packet."""

    request_id: Hashable
    timestamp_s: float
    accepted: bool
    link_acked: bool
    message: str = ""

    @property
    def completed(self) -> bool:
        """Only an accepted request with its exact link ACK is complete."""

        return self.accepted and self.link_acked


def notify_result_from_service_response(
    request_id: Hashable,
    timestamp_s: Real,
    response: object,
) -> NotifyResult:
    """Fail-closed adapter contract for a future ROS landing executor.

    Older empty responses, broadcast responses, and Python/simulation backends
    all map to incomplete evidence because missing fields default to false.
    """

    return NotifyResult(
        request_id=request_id,
        timestamp_s=float(timestamp_s),
        accepted=getattr(response, "accepted", False) is True,
        link_acked=getattr(response, "link_acked", False) is True,
        message=getattr(response, "message", ""),
    )


@dataclass(frozen=True)
class LandingSafetyConfig:
    max_mocap_age_s: float = 0.20
    max_status_age_s: float = 1.50
    future_timestamp_tolerance_s: float = 0.05
    max_mocap_interval_s: float = 0.25

    touchdown_height_above_ground_m: float = 0.03
    touchdown_height_below_ground_m: float = 0.01
    touchdown_max_vertical_speed_mps: float = 0.05
    touchdown_max_horizontal_speed_mps: float = 0.05
    touchdown_max_xy_error_m: float = 0.05
    touchdown_min_samples: int = 4
    touchdown_min_duration_s: float = 0.15
    touchdown_confirmation_timeout_s: float = 2.0
    minimum_below_ground_reference_m: float = 0.005
    maximum_below_ground_reference_m: float = 0.030

    min_mocap_z_m: float = -0.20
    max_mocap_z_m: float = 5.0
    max_xy_error_m: float = 0.50
    max_abs_vertical_speed_mps: float = 2.0
    max_horizontal_speed_mps: float = 2.0

    stop_disarm_retry_interval_s: float = 0.25
    stop_disarm_timeout_s: float = 3.0
    disarm_clear_samples: int = 2
    audited_supervisor_known_mask: int = AUDITED_SUPERVISOR_KNOWN_MASK
    notify_retry_interval_s: float = 0.25
    notify_timeout_s: float = 1.0

    def __post_init__(self) -> None:
        positive = (
            "max_mocap_age_s",
            "max_status_age_s",
            "max_mocap_interval_s",
            "touchdown_height_above_ground_m",
            "touchdown_height_below_ground_m",
            "touchdown_max_vertical_speed_mps",
            "touchdown_max_horizontal_speed_mps",
            "touchdown_max_xy_error_m",
            "touchdown_min_duration_s",
            "touchdown_confirmation_timeout_s",
            "minimum_below_ground_reference_m",
            "maximum_below_ground_reference_m",
            "max_xy_error_m",
            "max_abs_vertical_speed_mps",
            "max_horizontal_speed_mps",
            "stop_disarm_retry_interval_s",
            "stop_disarm_timeout_s",
            "notify_retry_interval_s",
            "notify_timeout_s",
        )
        for name in positive:
            value = _finite_float(name, getattr(self, name))
            if value <= 0.0:
                raise ValueError(f"{name} must be greater than zero")
            object.__setattr__(self, name, value)

        future_tolerance = _finite_float(
            "future_timestamp_tolerance_s", self.future_timestamp_tolerance_s
        )
        if future_tolerance < 0.0:
            raise ValueError("future_timestamp_tolerance_s must be non-negative")
        object.__setattr__(self, "future_timestamp_tolerance_s", future_tolerance)

        min_z = _finite_float("min_mocap_z_m", self.min_mocap_z_m)
        max_z = _finite_float("max_mocap_z_m", self.max_mocap_z_m)
        if max_z <= min_z:
            raise ValueError("max_mocap_z_m must be above min_mocap_z_m")
        object.__setattr__(self, "min_mocap_z_m", min_z)
        object.__setattr__(self, "max_mocap_z_m", max_z)

        for name in ("touchdown_min_samples", "disarm_clear_samples"):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, Integral):
                raise TypeError(f"{name} must be an integer")
            if value < 2:
                raise ValueError(f"{name} must be at least 2")
            object.__setattr__(self, name, int(value))

        known_mask = self.audited_supervisor_known_mask
        if isinstance(known_mask, bool) or not isinstance(known_mask, Integral):
            raise TypeError("audited_supervisor_known_mask must be an integer mask")
        if int(known_mask) != AUDITED_SUPERVISOR_KNOWN_MASK:
            raise ValueError(
                "audited_supervisor_known_mask must match the exact audited "
                "firmware contract 0x07ff"
            )
        object.__setattr__(self, "audited_supervisor_known_mask", int(known_mask))

        if self.minimum_below_ground_reference_m > self.maximum_below_ground_reference_m:
            raise ValueError(
                "minimum_below_ground_reference_m must not exceed its maximum"
            )
        if self.touchdown_max_xy_error_m > self.max_xy_error_m:
            raise ValueError(
                "touchdown_max_xy_error_m must not exceed max_xy_error_m"
            )


class LandingPhase(str, Enum):
    DESCENDING = "DESCENDING"
    TOUCHDOWN_CONFIRM = "TOUCHDOWN_CONFIRM"
    STOP_DISARM = "STOP_DISARM"
    GROUND_VERIFY = "GROUND_VERIFY"
    PRIORITY_CLEANUP = "PRIORITY_CLEANUP"
    FINISHED = "FINISHED"
    AIRBORNE_FAULT_HOLD = "AIRBORNE_FAULT_HOLD"
    GROUND_STOP_UNCONFIRMED = "GROUND_STOP_UNCONFIRMED"


@dataclass(frozen=True)
class LandingDecision:
    """Actions for one cycle; there is deliberately no high-level land action."""

    phase: LandingPhase
    command: FullStateSetpoint
    continue_stream: bool
    request_stop_disarm: bool
    request_notify: bool
    finished: bool
    operator_intervention: bool
    reason: str


@dataclass(frozen=True)
class _MocapKinematics:
    sample: MocapSample
    velocity: Optional[Vector3]


class _SampleFault(RuntimeError):
    pass


class LowLevelLandingController:
    """Latched single-vehicle landing state machine with irreversible ground stop."""

    def __init__(
        self,
        profile: QuinticLandingProfile,
        *,
        ground_z_m: Real,
        start_time_s: Real,
        safety: Optional[LandingSafetyConfig] = None,
    ) -> None:
        self.profile = profile
        self.safety = safety if safety is not None else LandingSafetyConfig()
        self.ground_z_m = _finite_float("ground_z_m", ground_z_m)
        self.start_time_s = _finite_float("start_time_s", start_time_s)

        for name, value in (
            ("profile.start_z", profile.start_z),
            ("ground_z_m", self.ground_z_m),
            ("profile.target_z", profile.target_z),
        ):
            if not self.safety.min_mocap_z_m <= value <= self.safety.max_mocap_z_m:
                raise ValueError(f"{name} is outside the configured z safety bounds")
        penetration = self.ground_z_m - profile.target_z
        if not (
            self.safety.minimum_below_ground_reference_m
            <= penetration
            <= self.safety.maximum_below_ground_reference_m
        ):
            raise ValueError(
                "profile.target_z must be a small, bounded amount below ground_z_m"
            )
        if profile.start_z <= self.ground_z_m:
            raise ValueError("profile.start_z must be above ground_z_m")

        self.phase = LandingPhase.DESCENDING
        self._last_now_s = self.start_time_s
        self._last_safe_command = profile.sample(0.0)
        self._latest_mocap: Optional[_MocapKinematics] = None
        self._latest_status: Optional[StatusSample] = None
        self._latest_stop_disarm_result: Optional[StopDisarmResult] = None
        self._latest_notify_result: Optional[NotifyResult] = None

        self._touchdown_first_timestamp_s: Optional[float] = None
        self._touchdown_sample_count = 0
        self._touchdown_latched = False
        self._first_stop_disarm_request_s: Optional[float] = None
        self._last_stop_disarm_request_s: Optional[float] = None
        self._stop_disarm_confirmed = False
        self._clear_status_count = 0
        self._status_clear_confirmed = False
        self._last_counted_clear_status_id: Optional[Hashable] = None
        self._first_notify_request_s: Optional[float] = None
        self._last_notify_request_s: Optional[float] = None
        self._fault_reason = ""

    @property
    def last_safe_command(self) -> FullStateSetpoint:
        return self._last_safe_command

    @property
    def touchdown_latched(self) -> bool:
        return self._touchdown_latched

    @property
    def fault_reason(self) -> str:
        return self._fault_reason

    def _decision(
        self,
        *,
        continue_stream: bool,
        request_stop_disarm: bool = False,
        request_notify: bool = False,
        finished: bool = False,
        operator_intervention: bool = False,
        reason: str = "",
    ) -> LandingDecision:
        if self._touchdown_latched and continue_stream:
            raise AssertionError("FullState cannot resume after touchdown is latched")
        if request_stop_disarm and self.phase not in (
            LandingPhase.STOP_DISARM,
            LandingPhase.GROUND_VERIFY,
        ):
            raise AssertionError("stop/disarm requested outside a ground phase")
        if request_notify and self.phase is not LandingPhase.PRIORITY_CLEANUP:
            raise AssertionError("notify requested outside PRIORITY_CLEANUP")
        if request_stop_disarm and request_notify:
            raise AssertionError("stop/disarm and notify cannot be requested together")
        return LandingDecision(
            phase=self.phase,
            command=self._last_safe_command,
            continue_stream=continue_stream,
            request_stop_disarm=request_stop_disarm,
            request_notify=request_notify,
            finished=finished,
            operator_intervention=operator_intervention,
            reason=reason,
        )

    def _airborne_fault(self, reason: str) -> LandingDecision:
        if self.phase is not LandingPhase.AIRBORNE_FAULT_HOLD:
            self.phase = LandingPhase.AIRBORNE_FAULT_HOLD
            self._fault_reason = reason
        return self._decision(
            continue_stream=True,
            operator_intervention=True,
            reason=self._fault_reason,
        )

    def _ground_unconfirmed(self, reason: str) -> LandingDecision:
        self._touchdown_latched = True
        if self.phase is not LandingPhase.GROUND_STOP_UNCONFIRMED:
            self.phase = LandingPhase.GROUND_STOP_UNCONFIRMED
            self._fault_reason = reason
        return self._decision(
            continue_stream=False,
            operator_intervention=True,
            reason=self._fault_reason,
        )

    def _validate_timestamp(self, name: str, timestamp_s: Real, now_s: float) -> float:
        timestamp = _finite_float(name, timestamp_s)
        if timestamp > now_s + self.safety.future_timestamp_tolerance_s:
            raise _SampleFault(f"{name} is in the future")
        return timestamp

    def _ingest_mocap(self, sample: Optional[MocapSample], now_s: float) -> bool:
        if sample is None:
            return False
        sample_id = _sample_identity(sample.sample_id)
        timestamp = self._validate_timestamp("mocap timestamp", sample.timestamp_s, now_s)
        position = _finite_tuple("mocap position", sample.position, 3)
        normalized = MocapSample(sample_id, timestamp, position)
        previous = self._latest_mocap
        if previous is not None:
            if sample_id == previous.sample.sample_id:
                if normalized != previous.sample:
                    raise _SampleFault("mocap sample_id was reused with changed data")
                return False
            if timestamp <= previous.sample.timestamp_s:
                return False
            dt = timestamp - previous.sample.timestamp_s
            if dt > self.safety.max_mocap_interval_s:
                raise _SampleFault("mocap gap exceeds max_mocap_interval_s")
            velocity = tuple(
                (position[index] - previous.sample.position[index]) / dt
                for index in range(3)
            )
        else:
            velocity = None

        xy_error = math.hypot(
            position[0] - self.profile.hold_xy[0],
            position[1] - self.profile.hold_xy[1],
        )
        if xy_error > self.safety.max_xy_error_m:
            raise _SampleFault("mocap XY error exceeds safety bound")
        if not self.safety.min_mocap_z_m <= position[2] <= self.safety.max_mocap_z_m:
            raise _SampleFault("mocap height is outside safety bounds")
        if velocity is not None:
            if math.hypot(velocity[0], velocity[1]) > self.safety.max_horizontal_speed_mps:
                raise _SampleFault("mocap horizontal speed exceeds safety bound")
            if abs(velocity[2]) > self.safety.max_abs_vertical_speed_mps:
                raise _SampleFault("mocap vertical speed exceeds safety bound")
        self._latest_mocap = _MocapKinematics(normalized, velocity)
        return True

    def _ingest_status(self, sample: Optional[StatusSample], now_s: float) -> bool:
        if sample is None:
            return False
        sample_id = _sample_identity(sample.sample_id)
        timestamp = self._validate_timestamp("status timestamp", sample.timestamp_s, now_s)
        if not isinstance(sample.valid, bool):
            raise _SampleFault("Status valid flag must be boolean")
        if isinstance(sample.supervisor_info, bool) or not isinstance(
            sample.supervisor_info, Integral
        ):
            raise _SampleFault("supervisor_info must be an integer bitfield")
        info = int(sample.supervisor_info)
        if not 0 <= info <= 0xFFFF:
            raise _SampleFault("supervisor_info is outside uint16 range")
        if not sample.valid:
            return False
        unknown_bits = info & ~self.safety.audited_supervisor_known_mask
        if unknown_bits:
            raise _SampleFault(
                "validated Status contains supervisor_info bits outside the "
                f"audited 0x{self.safety.audited_supervisor_known_mask:04x} mask: "
                f"0x{unknown_bits:04x}"
            )
        normalized = StatusSample(sample_id, timestamp, info, True)
        previous = self._latest_status
        if previous is not None:
            if sample_id == previous.sample_id:
                if normalized != previous:
                    raise _SampleFault("status sample_id was reused with changed data")
                return False
            if timestamp <= previous.timestamp_s:
                return False
        self._latest_status = normalized
        return True

    def _ingest_stop_disarm_result(
        self, result: Optional[StopDisarmResult], now_s: float
    ) -> bool:
        if result is None:
            return False
        request_id = _sample_identity(result.request_id)
        timestamp = self._validate_timestamp(
            "stop/disarm result timestamp", result.timestamp_s, now_s
        )
        for name in (
            "accepted",
            "firmware_response_received",
            "low_level_quiesced",
            "stop_link_acked",
        ):
            if not isinstance(getattr(result, name), bool):
                raise _SampleFault(f"stop/disarm result {name} must be boolean")
        normalized = StopDisarmResult(
            request_id,
            timestamp,
            result.accepted,
            result.firmware_response_received,
            result.low_level_quiesced,
            result.stop_link_acked,
        )
        previous = self._latest_stop_disarm_result
        if previous is not None and request_id == previous.request_id:
            if normalized != previous:
                raise _SampleFault("stop/disarm request_id was reused with changed data")
            return False
        self._latest_stop_disarm_result = normalized
        return True

    def _ingest_notify_result(
        self, result: Optional[NotifyResult], now_s: float
    ) -> bool:
        if result is None:
            return False
        request_id = _sample_identity(result.request_id)
        timestamp = self._validate_timestamp("notify result timestamp", result.timestamp_s, now_s)
        for name in ("accepted", "link_acked"):
            if not isinstance(getattr(result, name), bool):
                raise _SampleFault(f"notify result {name} must be boolean")
        if not isinstance(result.message, str):
            raise _SampleFault("notify result message must be a string")
        normalized = NotifyResult(
            request_id,
            timestamp,
            result.accepted,
            result.link_acked,
            result.message,
        )
        previous = self._latest_notify_result
        if previous is not None and request_id == previous.request_id:
            if normalized != previous:
                raise _SampleFault("notify request_id was reused with changed data")
            return False
        self._latest_notify_result = normalized
        return True

    def _validate_airborne_freshness(self, now_s: float) -> None:
        if self._latest_mocap is None:
            raise _SampleFault("mocap sample is missing")
        if now_s - self._latest_mocap.sample.timestamp_s > self.safety.max_mocap_age_s:
            raise _SampleFault("mocap sample is stale")
        if self._latest_status is None:
            raise _SampleFault("validated Status sample is missing")
        if now_s - self._latest_status.timestamp_s > self.safety.max_status_age_s:
            raise _SampleFault("validated Status sample is stale")

    def _touchdown_sample_qualifies(self) -> bool:
        kinematics = self._latest_mocap
        if kinematics is None or kinematics.velocity is None:
            return False
        position = kinematics.sample.position
        velocity = kinematics.velocity
        height_ok = (
            self.ground_z_m - self.safety.touchdown_height_below_ground_m
            <= position[2]
            <= self.ground_z_m + self.safety.touchdown_height_above_ground_m
        )
        reference_below_ground = (
            self.ground_z_m - self._last_safe_command.position[2]
            >= self.safety.minimum_below_ground_reference_m
        )
        return (
            height_ok
            and reference_below_ground
            and abs(velocity[2]) <= self.safety.touchdown_max_vertical_speed_mps
            and math.hypot(velocity[0], velocity[1])
            <= self.safety.touchdown_max_horizontal_speed_mps
            and math.hypot(
                position[0] - self.profile.hold_xy[0],
                position[1] - self.profile.hold_xy[1],
            )
            <= self.safety.touchdown_max_xy_error_m
        )

    def _update_touchdown_confirmation(self, mocap_is_new: bool) -> bool:
        if not mocap_is_new or self._latest_mocap is None:
            return False
        if not self._touchdown_sample_qualifies():
            self._touchdown_first_timestamp_s = None
            self._touchdown_sample_count = 0
            return False
        timestamp = self._latest_mocap.sample.timestamp_s
        if self._touchdown_first_timestamp_s is None:
            self._touchdown_first_timestamp_s = timestamp
            self._touchdown_sample_count = 1
        else:
            self._touchdown_sample_count += 1
        return (
            self._touchdown_sample_count >= self.safety.touchdown_min_samples
            and _duration_reached(
                timestamp - self._touchdown_first_timestamp_s,
                self.safety.touchdown_min_duration_s,
            )
        )

    def _update_disarm_status_confirmation(self, status_is_new: bool) -> bool:
        if not status_is_new or self._latest_status is None:
            return False
        if self._first_stop_disarm_request_s is None:
            return False
        status = self._latest_status
        if status.timestamp_s <= self._first_stop_disarm_request_s:
            return False
        if status.armed:
            self._clear_status_count = 0
            self._status_clear_confirmed = False
            self._last_counted_clear_status_id = None
            return False
        if status.sample_id == self._last_counted_clear_status_id:
            return False
        self._last_counted_clear_status_id = status.sample_id
        self._clear_status_count += 1
        self._status_clear_confirmed = (
            self._clear_status_count >= self.safety.disarm_clear_samples
        )
        return self._status_clear_confirmed

    def step(
        self,
        *,
        now_s: Real,
        mocap: Optional[MocapSample] = None,
        status: Optional[StatusSample] = None,
        stop_disarm_result: Optional[StopDisarmResult] = None,
        notify_result: Optional[NotifyResult] = None,
    ) -> LandingDecision:
        """Advance one cycle.

        Before touchdown, a fault holds the last FullState for operator recovery.
        Once touchdown is latched, the stream-stop latch is irreversible: stale
        telemetry or service timeout can only end in a ground-unconfirmed state.
        """

        if self.phase is LandingPhase.FINISHED:
            return self._decision(
                continue_stream=False,
                finished=True,
                reason="landing sequence finished",
            )
        if self.phase is LandingPhase.AIRBORNE_FAULT_HOLD:
            return self._airborne_fault(self._fault_reason)
        if self.phase is LandingPhase.GROUND_STOP_UNCONFIRMED:
            return self._ground_unconfirmed(self._fault_reason)

        try:
            now = _finite_float("now_s", now_s)
            if now < self._last_now_s:
                raise _SampleFault("now_s moved backwards")
            self._last_now_s = now
            mocap_is_new = self._ingest_mocap(mocap, now)
            status_is_new = self._ingest_status(status, now)
            stop_result_is_new = self._ingest_stop_disarm_result(
                stop_disarm_result, now
            )
            notify_result_is_new = self._ingest_notify_result(notify_result, now)

            if not self._touchdown_latched:
                self._validate_airborne_freshness(now)
                assert self._latest_status is not None
                if not self._latest_status.armed:
                    raise _SampleFault("armed bit cleared before stop/disarm request")

                elapsed = now - self.start_time_s
                if elapsed < 0.0:
                    raise _SampleFault("landing start_time_s is in the future")
                self._last_safe_command = self.profile.sample(elapsed)
                if (
                    self.ground_z_m - self._last_safe_command.position[2]
                    >= self.safety.minimum_below_ground_reference_m
                ):
                    self.phase = LandingPhase.TOUCHDOWN_CONFIRM
                    if self._update_touchdown_confirmation(mocap_is_new):
                        self._touchdown_latched = True
                        self.phase = LandingPhase.STOP_DISARM
                        self._first_stop_disarm_request_s = now
                        self._last_stop_disarm_request_s = now
                        return self._decision(
                            continue_stream=False,
                            request_stop_disarm=True,
                            reason=(
                                "touchdown confirmed; atomically quiesce low-level "
                                "callbacks, link-ACK stop, and request disarm"
                            ),
                        )
                if _duration_reached(
                    elapsed - self.profile.duration_s,
                    self.safety.touchdown_confirmation_timeout_s,
                ):
                    raise _SampleFault("touchdown confirmation timed out")
                return self._decision(
                    continue_stream=True,
                    reason=(
                        "waiting for distinct ground-relative touchdown evidence"
                        if self.phase is LandingPhase.TOUCHDOWN_CONFIRM
                        else "following bounded quintic descent"
                    ),
                )

            assert self._first_stop_disarm_request_s is not None
            assert self._last_stop_disarm_request_s is not None

            if stop_result_is_new and self._latest_stop_disarm_result is not None:
                result = self._latest_stop_disarm_result
                if result.timestamp_s >= self._first_stop_disarm_request_s:
                    self._stop_disarm_confirmed = (
                        result.accepted
                        and result.firmware_response_received
                        and result.low_level_quiesced
                        and result.stop_link_acked
                    )
                    if self._stop_disarm_confirmed:
                        self.phase = LandingPhase.GROUND_VERIFY

            self._update_disarm_status_confirmation(status_is_new)
            if (
                self.phase in (LandingPhase.STOP_DISARM, LandingPhase.GROUND_VERIFY)
                and self._stop_disarm_confirmed
                and self._status_clear_confirmed
            ):
                self.phase = LandingPhase.PRIORITY_CLEANUP
                return self._decision(
                    continue_stream=False,
                    reason=(
                        "firmware accepted disarm and distinct valid Status samples "
                        "cleared IS_ARMED"
                    ),
                )

            if self.phase in (LandingPhase.STOP_DISARM, LandingPhase.GROUND_VERIFY):
                if _duration_reached(
                    now - self._first_stop_disarm_request_s,
                    self.safety.stop_disarm_timeout_s,
                ):
                    return self._ground_unconfirmed(
                        "ground stop/disarm confirmation timed out"
                    )
                request_retry = _duration_reached(
                    now - self._last_stop_disarm_request_s,
                    self.safety.stop_disarm_retry_interval_s,
                )
                if request_retry:
                    self._last_stop_disarm_request_s = now
                return self._decision(
                    continue_stream=False,
                    request_stop_disarm=request_retry,
                    reason=(
                        "retry atomic ground stop/disarm"
                        if request_retry
                        else "waiting for stop ACK, disarm response, and Status clear"
                    ),
                )

            if self.phase is LandingPhase.PRIORITY_CLEANUP:
                if notify_result_is_new and self._latest_notify_result is not None:
                    result = self._latest_notify_result
                    if (
                        self._first_notify_request_s is not None
                        and result.timestamp_s >= self._first_notify_request_s
                        and result.accepted
                        and result.link_acked
                    ):
                        self.phase = LandingPhase.FINISHED
                        return self._decision(
                            continue_stream=False,
                            finished=True,
                            reason=(
                                "ground-only priority cleanup exact notify packet "
                                "received a link ACK"
                            ),
                        )
                if self._first_notify_request_s is None:
                    self._first_notify_request_s = now
                    self._last_notify_request_s = now
                    return self._decision(
                        continue_stream=False,
                        request_notify=True,
                        reason="request ground-only commander priority cleanup",
                    )
                assert self._last_notify_request_s is not None
                if _duration_reached(
                    now - self._first_notify_request_s,
                    self.safety.notify_timeout_s,
                ):
                    return self._ground_unconfirmed(
                        "ground-only priority cleanup was not confirmed"
                    )
                request_retry = _duration_reached(
                    now - self._last_notify_request_s,
                    self.safety.notify_retry_interval_s,
                )
                if request_retry:
                    self._last_notify_request_s = now
                return self._decision(
                    continue_stream=False,
                    request_notify=request_retry,
                    reason=(
                        "retry ground-only priority cleanup"
                        if request_retry
                        else "waiting for priority cleanup service completion"
                    ),
                )

            raise AssertionError(f"unhandled landing phase {self.phase}")
        except (TypeError, ValueError, _SampleFault) as exc:
            if self._touchdown_latched:
                return self._ground_unconfirmed(str(exc))
            return self._airborne_fault(str(exc))
