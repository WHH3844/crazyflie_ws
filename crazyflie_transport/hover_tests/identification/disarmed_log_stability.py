#!/usr/bin/env python3
"""Pure Stage 2B disarmed logging-stability contract.

This module deliberately has no ROS or Crazyflie imports.  It evaluates a
bounded observation window and never represents its result as a props-off or
flight release.  The companion live observer is subscription-only.
"""

from __future__ import annotations

import dataclasses
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence


AUDITED_SUPERVISOR_KNOWN_MASK = 0x07FF
SUPERVISOR_INFO_IS_ARMED = 0x0002
SUPERVISOR_FATAL_MASK = 0x00E0  # tumbled, locked, crashed
PM_STATE_BATTERY = 0
PROFILE_NAMES = (
    "baseline_no_mocap",
    "motor_no_mocap",
    "motor_broadcast_mocap",
)


def _finite(value: Any) -> bool:
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError):
        return False


@dataclass(frozen=True)
class StreamSample:
    receive_monotonic_s: float
    valid: bool = True
    firmware_timestamp_ms: Optional[int] = None
    value_count: Optional[int] = None
    actual_outputs_all_zero: Optional[bool] = None
    position_xyz: Optional[tuple[float, float, float]] = None


@dataclass(frozen=True)
class StatusSample:
    receive_monotonic_s: float
    supervisor_info: int
    battery_voltage: float
    pm_state: int
    valid: bool = True
    rssi: Optional[int] = None
    num_rx_broadcast: Optional[int] = None
    num_tx_broadcast: Optional[int] = None
    num_rx_unicast: Optional[int] = None
    num_tx_unicast: Optional[int] = None
    latency_unicast_ms: Optional[int] = None


@dataclass(frozen=True)
class LinkSample:
    receive_monotonic_s: float
    sent_count: int
    ack_count: int
    valid: bool = True
    sent_ping_count: Optional[int] = None
    receive_count: Optional[int] = None


@dataclass(frozen=True)
class QueueSample:
    receive_monotonic_s: float
    queue_depth: int
    outstanding_count: int
    valid: bool = True


@dataclass(frozen=True)
class StabilityPolicy:
    duration_s: float = 60.0
    warmup_s: float = 5.0
    min_pose_rate_hz: float = 8.0
    min_status_rate_hz: float = 0.8
    min_motor_rate_hz: float = 8.0
    min_mocap_rate_hz: float = 80.0
    min_link_rate_hz: float = 0.8
    min_queue_rate_hz: float = 10.0
    max_pose_gap_s: float = 0.35
    max_status_gap_s: float = 2.0
    max_motor_gap_s: float = 0.35
    max_mocap_gap_s: float = 0.05
    max_link_gap_s: float = 2.0
    max_queue_gap_s: float = 0.25
    minimum_voltage_v: float = 3.8
    minimum_ack_rate: float = 0.80
    minimum_broadcast_receive_rate: float = 0.80
    maximum_raw_onboard_position_error_m: float = 0.10
    maximum_queue_depth: int = 5
    maximum_outstanding_count: int = 5
    final_zero_queue_samples: int = 3
    motor_value_count: int = 8

    def __post_init__(self) -> None:
        positive = (
            "duration_s", "min_pose_rate_hz", "min_status_rate_hz",
            "min_motor_rate_hz", "min_mocap_rate_hz", "min_link_rate_hz",
            "min_queue_rate_hz",
            "max_pose_gap_s", "max_status_gap_s", "max_motor_gap_s",
            "max_mocap_gap_s", "max_link_gap_s", "max_queue_gap_s",
            "minimum_voltage_v", "maximum_raw_onboard_position_error_m",
        )
        for name in positive:
            value = getattr(self, name)
            if not _finite(value) or float(value) <= 0.0:
                raise ValueError(f"{name} must be finite and positive")
        if not _finite(self.warmup_s) or not 0.0 <= self.warmup_s < self.duration_s:
            raise ValueError("warmup_s must be finite and smaller than duration_s")
        if not 0.0 < self.minimum_ack_rate <= 1.0:
            raise ValueError("minimum_ack_rate must be within (0, 1]")
        if not 0.0 < self.minimum_broadcast_receive_rate <= 1.0:
            raise ValueError(
                "minimum_broadcast_receive_rate must be within (0, 1]"
            )
        for name in (
            "maximum_queue_depth", "maximum_outstanding_count",
            "final_zero_queue_samples", "motor_value_count",
        ):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, int) or value < 1:
                raise ValueError(f"{name} must be a positive integer")


def policy_from_config(config: Mapping[str, Any]) -> StabilityPolicy:
    section = config.get("disarmed_logging_stability")
    if not isinstance(section, Mapping):
        raise ValueError("disarmed_logging_stability must be a mapping")
    exact = {
        "schema_version": 1,
        "scope": "stage2b_disarmed_logging_stability_only",
        "live_observer_implemented": True,
        "observe_enabled": True,
        "b001_release_on_pass": False,
        "props_off_release_on_pass": False,
    }
    for name, expected in exact.items():
        actual = section.get(name)
        if type(actual) is not type(expected) or actual != expected:
            raise ValueError(
                f"disarmed_logging_stability.{name} must be {expected!r}"
            )
    fields = dataclasses.fields(StabilityPolicy)
    values: dict[str, Any] = {}
    for field in fields:
        if field.name not in section:
            raise ValueError(
                f"disarmed_logging_stability.{field.name} is required"
            )
        actual = section[field.name]
        expected_type = type(field.default)
        if type(actual) is not expected_type:
            raise ValueError(
                f"disarmed_logging_stability.{field.name} must have "
                f"type {expected_type.__name__}"
            )
        values[field.name] = actual
    return StabilityPolicy(**values)


def profile_from_config(
    config: Mapping[str, Any], profile: str, *, package_root: Path
) -> dict[str, Any]:
    section = config.get("disarmed_logging_stability")
    if not isinstance(section, Mapping):
        raise ValueError("disarmed_logging_stability must be a mapping")
    profiles = section.get("profiles")
    if not isinstance(profiles, Mapping) or set(profiles) != set(PROFILE_NAMES):
        raise ValueError(
            "disarmed_logging_stability.profiles must contain exactly "
            + ", ".join(PROFILE_NAMES)
        )
    if profile not in PROFILE_NAMES:
        raise ValueError(f"unknown disarmed logging profile: {profile}")
    selected = profiles[profile]
    if not isinstance(selected, Mapping):
        raise ValueError(f"profile {profile} must be a mapping")
    expected_motor = profile != "baseline_no_mocap"
    expected_mocap = profile == "motor_broadcast_mocap"
    if selected.get("require_motor_outputs") is not expected_motor:
        raise ValueError(f"profile {profile} has the wrong motor-output contract")
    if selected.get("mocap_enabled") is not expected_mocap:
        raise ValueError(f"profile {profile} has the wrong mocap contract")
    configured_path = selected.get("crazyflies_yaml_file")
    if not isinstance(configured_path, str) or not configured_path.strip():
        raise ValueError(f"profile {profile} crazyflies_yaml_file must be a path")
    path = Path(configured_path).expanduser()
    if not path.is_absolute():
        path = package_root / path
    path = path.resolve()
    expected_name = (
        "stage2b_nokov1_logging_baseline_crazyflies.yaml"
        if not expected_motor
        else "stage2b_nokov1_logging_motor_crazyflies.yaml"
    )
    if path.name != expected_name or not path.is_file():
        raise ValueError(
            f"profile {profile} must select existing audited {expected_name}"
        )
    return {
        "name": profile,
        "require_motor_outputs": expected_motor,
        "mocap_enabled": expected_mocap,
        "crazyflies_yaml_file": str(path),
    }


@dataclass(frozen=True)
class StabilityReport:
    scope: str
    profile: str
    passed: bool
    failures: tuple[str, ...]
    start_monotonic_s: float
    end_monotonic_s: float
    required_duration_s: float
    observed_duration_s: float
    require_motor_outputs: bool
    require_mocap: bool
    firmware_reset_detection_available: bool
    sample_counts: Mapping[str, int]
    maximum_gaps_s: Mapping[str, Optional[float]]
    aggregate_ack_rate: Optional[float]
    minimum_window_ack_rate: Optional[float]
    below_threshold_ack_windows: int
    link_totals: Mapping[str, Optional[int]]
    status_radio_ranges: Mapping[str, Optional[float]]
    minimum_broadcast_receive_rate: Optional[float]
    maximum_raw_onboard_position_error_m: Optional[float]
    maximum_queue_depth: Optional[int]
    maximum_outstanding_count: Optional[int]
    minimum_battery_voltage_v: Optional[float]
    props_off_released: bool = False
    b001_released: bool = False

    def to_dict(self) -> dict[str, Any]:
        return dataclasses.asdict(self)


def _window(samples: Sequence[Any], start_s: float, end_s: float) -> list[Any]:
    result = [
        sample for sample in samples
        if _finite(getattr(sample, "receive_monotonic_s", None))
        and start_s <= float(sample.receive_monotonic_s) <= end_s
    ]
    return sorted(result, key=lambda sample: float(sample.receive_monotonic_s))


def _maximum_gap(samples: Sequence[Any], start_s: float, end_s: float) -> Optional[float]:
    if not samples:
        return None
    times = [start_s] + [float(sample.receive_monotonic_s) for sample in samples] + [end_s]
    return max(right - left for left, right in zip(times, times[1:]))


def _stream_checks(
    name: str,
    samples: Sequence[StreamSample],
    *,
    start_s: float,
    end_s: float,
    minimum_rate_hz: float,
    maximum_gap_s: float,
    failures: list[str],
) -> tuple[list[StreamSample], Optional[float]]:
    selected = _window(samples, start_s, end_s)
    minimum_count = math.floor((end_s - start_s) * minimum_rate_hz)
    if len(selected) < minimum_count:
        failures.append(
            f"{name} sample count {len(selected)} is below required {minimum_count}"
        )
    if any(sample.valid is not True for sample in selected):
        failures.append(f"{name} contains an invalid sample")
    gap = _maximum_gap(selected, start_s, end_s)
    if gap is None or gap > maximum_gap_s:
        failures.append(
            f"{name} maximum gap {gap!r}s exceeds {maximum_gap_s:.3f}s"
        )
    return selected, gap


def _firmware_timestamp_regressed(samples: Sequence[StreamSample]) -> bool:
    values = [sample.firmware_timestamp_ms for sample in samples]
    if any(value is None for value in values):
        return True
    previous = int(values[0]) if values else 0
    for raw in values[1:]:
        current = int(raw)
        if current < previous:
            # A genuine uint32 millisecond wrap is allowed.  Any ordinary
            # regression is a firmware reset/restart indicator.
            wrap = previous >= 0xF0000000 and current <= 0x0FFFFFFF
            if not wrap:
                return True
        elif current == previous:
            return True
        previous = current
    return False


def analyze_disarmed_stability(
    *,
    profile: str,
    policy: StabilityPolicy,
    start_monotonic_s: float,
    end_monotonic_s: float,
    pose_samples: Sequence[StreamSample],
    status_samples: Sequence[StatusSample],
    link_samples: Sequence[LinkSample],
    queue_samples: Sequence[QueueSample],
    motor_samples: Sequence[StreamSample] = (),
    mocap_samples: Sequence[StreamSample] = (),
    require_motor_outputs: bool,
    require_mocap: bool = False,
) -> StabilityReport:
    """Evaluate one no-arm observation window with fail-closed semantics."""

    if not profile:
        raise ValueError("profile must be non-empty")
    if not _finite(start_monotonic_s) or not _finite(end_monotonic_s):
        raise ValueError("observation bounds must be finite")
    if end_monotonic_s <= start_monotonic_s:
        raise ValueError("observation end must be after start")

    failures: list[str] = []
    observed_duration = end_monotonic_s - start_monotonic_s
    if observed_duration < policy.duration_s:
        failures.append(
            f"observation duration {observed_duration:.3f}s is below "
            f"required {policy.duration_s:.3f}s"
        )
    analysis_start = start_monotonic_s + policy.warmup_s
    analysis_end = end_monotonic_s
    if analysis_end <= analysis_start:
        analysis_start = start_monotonic_s

    poses, pose_gap = _stream_checks(
        "pose", pose_samples, start_s=analysis_start, end_s=analysis_end,
        minimum_rate_hz=policy.min_pose_rate_hz,
        maximum_gap_s=policy.max_pose_gap_s, failures=failures,
    )

    mocap: list[StreamSample] = []
    mocap_gap: Optional[float] = None
    maximum_position_error: Optional[float] = None
    if require_mocap:
        mocap, mocap_gap = _stream_checks(
            "mocap", mocap_samples,
            start_s=analysis_start,
            end_s=analysis_end,
            minimum_rate_hz=policy.min_mocap_rate_hz,
            maximum_gap_s=policy.max_mocap_gap_s,
            failures=failures,
        )
        if any(
            sample.position_xyz is None
            or len(sample.position_xyz) != 3
            or not all(_finite(value) for value in sample.position_xyz)
            for sample in mocap
        ):
            failures.append("mocap contains a missing or non-finite selected position")
        if any(
            sample.position_xyz is None
            or len(sample.position_xyz) != 3
            or not all(_finite(value) for value in sample.position_xyz)
            for sample in poses
        ):
            failures.append("onboard pose lacks a finite position for mocap comparison")
        if mocap and poses and not any(
            "position" in failure for failure in failures
        ):
            raw_index = 0
            errors: list[float] = []
            for onboard in poses:
                while (
                    raw_index + 1 < len(mocap)
                    and abs(
                        mocap[raw_index + 1].receive_monotonic_s
                        - onboard.receive_monotonic_s
                    )
                    <= abs(
                        mocap[raw_index].receive_monotonic_s
                        - onboard.receive_monotonic_s
                    )
                ):
                    raw_index += 1
                raw_position = mocap[raw_index].position_xyz
                onboard_position = onboard.position_xyz
                assert raw_position is not None and onboard_position is not None
                errors.append(math.sqrt(sum(
                    (float(actual) - float(reference)) ** 2
                    for actual, reference in zip(onboard_position, raw_position)
                )))
            maximum_position_error = max(errors)
            if (
                maximum_position_error
                > policy.maximum_raw_onboard_position_error_m
            ):
                failures.append(
                    "maximum raw/onboard position error "
                    f"{maximum_position_error:.6f}m exceeds "
                    f"{policy.maximum_raw_onboard_position_error_m:.3f}m"
                )
    elif mocap_samples:
        failures.append("no-mocap profile unexpectedly received raw mocap samples")

    statuses = _window(status_samples, analysis_start, analysis_end)
    minimum_status_count = math.floor(
        (analysis_end - analysis_start) * policy.min_status_rate_hz
    )
    if len(statuses) < minimum_status_count:
        failures.append(
            f"status sample count {len(statuses)} is below required "
            f"{minimum_status_count}"
        )
    status_gap = _maximum_gap(statuses, analysis_start, analysis_end)
    if status_gap is None or status_gap > policy.max_status_gap_s:
        failures.append(
            f"status maximum gap {status_gap!r}s exceeds "
            f"{policy.max_status_gap_s:.3f}s"
        )
    if any(sample.valid is not True for sample in statuses):
        failures.append("status contains an invalid or placeholder sample")
    status_radio_fields = tuple(
        (
            sample.rssi, sample.num_rx_broadcast, sample.num_tx_broadcast,
            sample.num_rx_unicast, sample.num_tx_unicast,
            sample.latency_unicast_ms,
        )
        for sample in statuses
    )
    if any(
        any(
            value is None
            or isinstance(value, bool)
            or not isinstance(value, int)
            or value < 0
            for value in values
        )
        for values in status_radio_fields
    ):
        failures.append("status radio diagnostics are missing or invalid")
    broadcast_rates: list[float] = []
    if require_mocap:
        for sample in statuses:
            transmitted = int(sample.num_tx_broadcast or 0)
            received = int(sample.num_rx_broadcast or 0)
            if transmitted <= 0 or received > transmitted * 1.05:
                failures.append(
                    "status broadcast counters are absent or internally inconsistent"
                )
                continue
            broadcast_rates.append(received / transmitted)
        if len(broadcast_rates) != len(statuses):
            failures.append("not every Status sample proves broadcast delivery")
        minimum_broadcast_rate = (
            min(broadcast_rates) if broadcast_rates else None
        )
        if (
            minimum_broadcast_rate is None
            or minimum_broadcast_rate
            < policy.minimum_broadcast_receive_rate
        ):
            failures.append(
                "minimum per-Status broadcast receive rate "
                f"{minimum_broadcast_rate!r} is below "
                f"{policy.minimum_broadcast_receive_rate:.3f}"
            )
    else:
        minimum_broadcast_rate = None
    if any(int(sample.supervisor_info) & ~AUDITED_SUPERVISOR_KNOWN_MASK for sample in statuses):
        failures.append("status contains supervisor bits outside audited mask 0x07ff")
    if any(int(sample.supervisor_info) & SUPERVISOR_INFO_IS_ARMED for sample in statuses):
        failures.append("aircraft became armed during the disarmed-only observation")
    if any(int(sample.supervisor_info) & SUPERVISOR_FATAL_MASK for sample in statuses):
        failures.append("status contains tumbled, locked, or crashed state")
    if any(int(sample.pm_state) != PM_STATE_BATTERY for sample in statuses):
        failures.append("status power-management state is not BATTERY")
    battery_values = [
        float(sample.battery_voltage)
        for sample in statuses if _finite(sample.battery_voltage)
    ]
    minimum_battery = min(battery_values) if battery_values else None
    if len(battery_values) != len(statuses):
        failures.append("status contains non-finite battery voltage")
    if minimum_battery is None or minimum_battery < policy.minimum_voltage_v:
        failures.append(
            f"minimum battery voltage {minimum_battery!r}V is below "
            f"{policy.minimum_voltage_v:.3f}V"
        )

    links = _window(link_samples, analysis_start, analysis_end)
    minimum_link_count = math.floor(
        (analysis_end - analysis_start) * policy.min_link_rate_hz
    )
    if len(links) < minimum_link_count:
        failures.append(
            f"link sample count {len(links)} is below required {minimum_link_count}"
        )
    link_gap = _maximum_gap(links, analysis_start, analysis_end)
    if link_gap is None or link_gap > policy.max_link_gap_s:
        failures.append(
            f"link maximum gap {link_gap!r}s exceeds {policy.max_link_gap_s:.3f}s"
        )
    if any(
        sample.valid is not True
        or sample.sent_count < 0
        or sample.ack_count < 0
        or sample.ack_count > sample.sent_count
        or sample.sent_ping_count is None
        or isinstance(sample.sent_ping_count, bool)
        or not isinstance(sample.sent_ping_count, int)
        or sample.sent_ping_count < 0
        or sample.sent_ping_count > sample.sent_count
        or sample.receive_count is None
        or isinstance(sample.receive_count, bool)
        or not isinstance(sample.receive_count, int)
        or sample.receive_count < 0
        or sample.receive_count > sample.ack_count
        for sample in links
    ):
        failures.append("link statistics contain an invalid count")
    total_sent = sum(max(0, int(sample.sent_count)) for sample in links)
    total_ack = sum(max(0, int(sample.ack_count)) for sample in links)
    aggregate_ack_rate = total_ack / total_sent if total_sent else None
    window_ack_rates = [
        sample.ack_count / sample.sent_count
        for sample in links if sample.sent_count > 0
    ]
    minimum_window_ack_rate = min(window_ack_rates) if window_ack_rates else None
    below_threshold_ack_windows = sum(
        rate < policy.minimum_ack_rate for rate in window_ack_rates
    )
    total_sent_ping = sum(
        int(sample.sent_ping_count)
        for sample in links if sample.sent_ping_count is not None
    )
    total_receive = sum(
        int(sample.receive_count)
        for sample in links if sample.receive_count is not None
    )
    if len(window_ack_rates) != len(links):
        failures.append("link statistics contain a window with no unicast attempts")
    if aggregate_ack_rate is None or aggregate_ack_rate < policy.minimum_ack_rate:
        failures.append(
            f"aggregate link ACK rate {aggregate_ack_rate!r} is below "
            f"{policy.minimum_ack_rate:.3f}"
        )
    if minimum_window_ack_rate is None or below_threshold_ack_windows:
        failures.append(
            f"minimum per-window link ACK rate {minimum_window_ack_rate!r} is "
            f"below {policy.minimum_ack_rate:.3f} in "
            f"{below_threshold_ack_windows} window(s)"
        )

    queues = _window(queue_samples, analysis_start, analysis_end)
    minimum_queue_count = math.floor(
        (analysis_end - analysis_start) * policy.min_queue_rate_hz
    )
    if len(queues) < minimum_queue_count:
        failures.append(
            f"queue sample count {len(queues)} is below required {minimum_queue_count}"
        )
    queue_gap = _maximum_gap(queues, analysis_start, analysis_end)
    if queue_gap is None or queue_gap > policy.max_queue_gap_s:
        failures.append(
            f"queue maximum gap {queue_gap!r}s exceeds {policy.max_queue_gap_s:.3f}s"
        )
    if any(
        sample.valid is not True
        or sample.queue_depth < 0
        or sample.outstanding_count < 0
        for sample in queues
    ):
        failures.append("queue telemetry contains an invalid count")
    maximum_queue = max((sample.queue_depth for sample in queues), default=None)
    maximum_outstanding = max(
        (sample.outstanding_count for sample in queues), default=None
    )
    if maximum_queue is None or maximum_queue > policy.maximum_queue_depth:
        failures.append(
            f"maximum queue depth {maximum_queue!r} exceeds "
            f"{policy.maximum_queue_depth}"
        )
    if (
        maximum_outstanding is None
        or maximum_outstanding > policy.maximum_outstanding_count
    ):
        failures.append(
            f"maximum outstanding count {maximum_outstanding!r} exceeds "
            f"{policy.maximum_outstanding_count}"
        )
    final_queues = queues[-policy.final_zero_queue_samples:]
    if (
        len(final_queues) != policy.final_zero_queue_samples
        or any(sample.queue_depth != 0 or sample.outstanding_count != 0 for sample in final_queues)
    ):
        failures.append("final queue/outstanding window is not distinctly zero")

    motors: list[StreamSample] = []
    motor_gap: Optional[float] = None
    if require_motor_outputs:
        motors, motor_gap = _stream_checks(
            "motor", motor_samples, start_s=analysis_start, end_s=analysis_end,
            minimum_rate_hz=policy.min_motor_rate_hz,
            maximum_gap_s=policy.max_motor_gap_s, failures=failures,
        )
        if any(sample.value_count != policy.motor_value_count for sample in motors):
            failures.append("motor log value count differs from the audited 8-value block")
        if any(sample.actual_outputs_all_zero is not True for sample in motors):
            failures.append("actual motor output was nonzero while the aircraft was disarmed")
        if _firmware_timestamp_regressed(motors):
            failures.append("motor firmware timestamp repeated or regressed (reset suspected)")
    elif motor_samples:
        failures.append("baseline profile unexpectedly received motor-output samples")

    return StabilityReport(
        scope="stage2b_disarmed_logging_stability_only",
        profile=profile,
        passed=not failures,
        failures=tuple(dict.fromkeys(failures)),
        start_monotonic_s=float(start_monotonic_s),
        end_monotonic_s=float(end_monotonic_s),
        required_duration_s=policy.duration_s,
        observed_duration_s=observed_duration,
        require_motor_outputs=require_motor_outputs,
        require_mocap=require_mocap,
        firmware_reset_detection_available=require_motor_outputs,
        sample_counts={
            "pose": len(poses), "status": len(statuses), "link": len(links),
            "queue": len(queues), "motor": len(motors), "mocap": len(mocap),
        },
        maximum_gaps_s={
            "pose": pose_gap, "status": status_gap, "link": link_gap,
            "queue": queue_gap, "motor": motor_gap, "mocap": mocap_gap,
        },
        aggregate_ack_rate=aggregate_ack_rate,
        minimum_window_ack_rate=minimum_window_ack_rate,
        below_threshold_ack_windows=below_threshold_ack_windows,
        link_totals={
            "sent": total_sent,
            "acknowledged": total_ack,
            "idle_ping": total_sent_ping,
            "non_ping": total_sent - total_sent_ping,
            "downlink_received": total_receive,
        },
        status_radio_ranges={
            "rssi_min": min(
                (float(sample.rssi) for sample in statuses if sample.rssi is not None),
                default=None,
            ),
            "rssi_max": max(
                (float(sample.rssi) for sample in statuses if sample.rssi is not None),
                default=None,
            ),
            "latency_unicast_ms_min": min(
                (
                    float(sample.latency_unicast_ms)
                    for sample in statuses
                    if sample.latency_unicast_ms is not None
                ),
                default=None,
            ),
            "latency_unicast_ms_max": max(
                (
                    float(sample.latency_unicast_ms)
                    for sample in statuses
                    if sample.latency_unicast_ms is not None
                ),
                default=None,
            ),
        },
        minimum_broadcast_receive_rate=minimum_broadcast_rate,
        maximum_raw_onboard_position_error_m=maximum_position_error,
        maximum_queue_depth=maximum_queue,
        maximum_outstanding_count=maximum_outstanding,
        minimum_battery_voltage_v=minimum_battery,
    )


def synthetic_nominal_report(
    *,
    profile: str = "motor_no_mocap",
    require_motor_outputs: bool = True,
    require_mocap: bool = False,
    policy: Optional[StabilityPolicy] = None,
) -> StabilityReport:
    """Generate deterministic evidence for the offline CLI and regression tests."""

    policy = policy or StabilityPolicy()
    start = 100.0
    end = start + policy.duration_s
    reference_position = (1.0, 2.0, 0.5)
    pose = [
        StreamSample(
            start + index / 10.0,
            position_xyz=reference_position,
        )
        for index in range(601)
    ]
    status = [
        StatusSample(
            start + index, 0x0001, 4.05, PM_STATE_BATTERY,
            rssi=42,
            num_rx_broadcast=95 if require_mocap else 0,
            num_tx_broadcast=100 if require_mocap else 0,
            num_rx_unicast=98,
            num_tx_unicast=100,
            latency_unicast_ms=5,
        )
        for index in range(61)
    ]
    link = [
        LinkSample(
            start + index, 100, 98,
            sent_ping_count=88,
            receive_count=12,
        )
        for index in range(61)
    ]
    queue = [QueueSample(start + index / 20.0, 0, 0) for index in range(1201)]
    motor = [
        StreamSample(
            start + index / 10.0,
            firmware_timestamp_ms=10_000 + index * 100,
            value_count=8,
            actual_outputs_all_zero=True,
        )
        for index in range(601)
    ] if require_motor_outputs else []
    mocap = [
        StreamSample(
            start + index / 100.0,
            position_xyz=reference_position,
        )
        for index in range(6001)
    ] if require_mocap else []
    return analyze_disarmed_stability(
        profile=profile,
        policy=policy,
        start_monotonic_s=start,
        end_monotonic_s=end,
        pose_samples=pose,
        status_samples=status,
        link_samples=link,
        queue_samples=queue,
        motor_samples=motor,
        mocap_samples=mocap,
        require_motor_outputs=require_motor_outputs,
        require_mocap=require_mocap,
    )
