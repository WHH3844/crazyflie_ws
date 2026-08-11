#!/usr/bin/env python3
"""Fail-closed motor-output evidence for Stage 2B props-off checks.

The Crazyflie generic log message carries only an ordered ``float32[]``.  This
module therefore validates the selected single-aircraft YAML and binds the
ordered values to that immutable logging contract before interpreting them.
It contains no ROS, radio, arming, or flight side effects and is suitable for
offline tests.
"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Iterable, Mapping, Optional, Sequence

import yaml


STAGE2B_ROBOT_NAMES = ("nokov1", "nokov2", "nokov3")
MOTOR_CUSTOM_TOPIC_NAME = "motor_outputs"
MOTOR_MESSAGE_TYPE = "crazyflie_interfaces/msg/LogDataGeneric"
MOTOR_LOG_FREQUENCY_HZ = 10
MOTOR_LOG_VARIABLES = (
    "motor.m1",
    "motor.m2",
    "motor.m3",
    "motor.m4",
    "motor.m1req",
    "motor.m2req",
    "motor.m3req",
    "motor.m4req",
)
MOTOR_ZERO_GATE_VARIABLES = MOTOR_LOG_VARIABLES[:4]
MOTOR_DIAGNOSTIC_VARIABLES = MOTOR_LOG_VARIABLES[4:]
# The audited 2025.09.1 firmware declares m1..m4 as LOG_UINT16 and the four
# requested values as LOG_INT32.  24 bytes fits the local generic block limit
# of 26 bytes and the eight variables fit its nine-variable limit.
MOTOR_LOG_STORAGE_BYTES = (2, 2, 2, 2, 4, 4, 4, 4)
MOTOR_LOG_PAYLOAD_BYTES = sum(MOTOR_LOG_STORAGE_BYTES)
MOTOR_LOG_BLOCK_MAX_BYTES = 26
MOTOR_LOG_BLOCK_MAX_VARIABLES = 9


def _mapping(value: Any, label: str) -> Mapping[str, Any]:
    if not isinstance(value, Mapping):
        raise ValueError(f"{label} must be a mapping")
    return value


def _exact_int(value: Any, expected: int, label: str) -> None:
    if type(value) is not int or value != expected:
        raise ValueError(f"{label} must be integer {expected}")


def _exact_float(value: Any, expected: float, label: str) -> None:
    if type(value) is not float or value != expected:
        raise ValueError(f"{label} must be float {expected}")


def _absolute_topic(value: Any, label: str) -> str:
    if (
        not isinstance(value, str)
        or not value.startswith("/")
        or value == "/"
        or value.endswith("/")
    ):
        raise ValueError(f"{label} must be a non-empty absolute ROS topic")
    return value


def validate_motor_logging_yaml(
    content: Mapping[str, Any], robot_name: str, *, source_label: str
) -> None:
    """Require one exact custom motor log block in an isolated robot YAML."""

    if robot_name not in STAGE2B_ROBOT_NAMES:
        raise ValueError(f"Unknown Stage 2B robot {robot_name!r}")
    robots = _mapping(content.get("robots"), f"{source_label}.robots")
    if set(robots) != {robot_name}:
        raise ValueError(
            f"{source_label} motor evidence must select only {robot_name}"
        )
    all_config = _mapping(content.get("all"), f"{source_label}.all")
    firmware_logging = _mapping(
        all_config.get("firmware_logging"),
        f"{source_label}.all.firmware_logging",
    )
    if firmware_logging.get("enabled") is not True:
        raise ValueError(f"{source_label} must enable firmware logging")
    custom_topics = _mapping(
        firmware_logging.get("custom_topics"),
        f"{source_label}.all.firmware_logging.custom_topics",
    )
    if set(custom_topics) != {MOTOR_CUSTOM_TOPIC_NAME}:
        raise ValueError(
            f"{source_label} must configure only custom topic "
            f"{MOTOR_CUSTOM_TOPIC_NAME!r}"
        )
    motor_log = _mapping(
        custom_topics.get(MOTOR_CUSTOM_TOPIC_NAME),
        f"{source_label}.all.firmware_logging.custom_topics."
        f"{MOTOR_CUSTOM_TOPIC_NAME}",
    )
    _exact_int(
        motor_log.get("frequency"),
        MOTOR_LOG_FREQUENCY_HZ,
        f"{source_label} motor log frequency",
    )
    variables = motor_log.get("vars")
    if not isinstance(variables, list) or tuple(variables) != MOTOR_LOG_VARIABLES:
        raise ValueError(
            f"{source_label} motor log vars must preserve the audited value order"
        )
    if (
        MOTOR_LOG_PAYLOAD_BYTES > MOTOR_LOG_BLOCK_MAX_BYTES
        or len(MOTOR_LOG_VARIABLES) > MOTOR_LOG_BLOCK_MAX_VARIABLES
    ):
        raise ValueError("audited motor log block exceeds the local transport limit")


def _resolve_props_off_path(
    config: Mapping[str, Any], robot_name: str, explicit_path: Optional[Path]
) -> Path:
    if explicit_path is not None:
        return Path(explicit_path).expanduser().resolve()
    safety = _mapping(config.get("safety"), "safety")
    paths = _mapping(
        safety.get("props_off_crazyflies_yaml_files"),
        "safety.props_off_crazyflies_yaml_files",
    )
    value = paths.get(robot_name)
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"No props-off crazyflies YAML configured for {robot_name}")
    path = Path(value).expanduser()
    if not path.is_absolute():
        # .../crazyswarm2/crazyflie_transport/hover_tests/recording ->
        # .../crazyswarm2, the root used by config-relative package paths.
        path = Path(__file__).resolve().parents[3] / path
    return path.resolve()


def load_motor_evidence_contract(
    config: Mapping[str, Any],
    robot_name: str,
    props_off_config: Optional[Path] = None,
) -> dict[str, Any]:
    """Validate and return the selected robot's immutable motor log contract."""

    if robot_name not in STAGE2B_ROBOT_NAMES:
        raise ValueError(f"Unknown Stage 2B robot {robot_name!r}")
    policy = _mapping(config.get("motor_evidence"), "motor_evidence")
    if policy.get("message_type") != MOTOR_MESSAGE_TYPE:
        raise ValueError(
            f"motor_evidence.message_type must be {MOTOR_MESSAGE_TYPE}"
        )
    _exact_int(
        policy.get("frequency_hz"),
        MOTOR_LOG_FREQUENCY_HZ,
        "motor_evidence.frequency_hz",
    )
    variables = policy.get("variables_in_value_order")
    if not isinstance(variables, list) or tuple(variables) != MOTOR_LOG_VARIABLES:
        raise ValueError(
            "motor_evidence.variables_in_value_order must preserve audited order"
        )
    zero_gate_variables = policy.get("zero_gate_variables")
    if (
        not isinstance(zero_gate_variables, list)
        or tuple(zero_gate_variables) != MOTOR_ZERO_GATE_VARIABLES
    ):
        raise ValueError(
            "motor_evidence.zero_gate_variables must be motor.m1..motor.m4"
        )
    diagnostic_variables = policy.get("diagnostic_only_variables")
    if (
        not isinstance(diagnostic_variables, list)
        or tuple(diagnostic_variables) != MOTOR_DIAGNOSTIC_VARIABLES
    ):
        raise ValueError(
            "motor_evidence.diagnostic_only_variables must be motor.m1req..motor.m4req"
        )
    _exact_int(
        policy.get("required_value_count"),
        len(MOTOR_LOG_VARIABLES),
        "motor_evidence.required_value_count",
    )
    _exact_int(
        policy.get("zero_confirmation_samples"),
        5,
        "motor_evidence.zero_confirmation_samples",
    )
    _exact_float(
        policy.get("post_request_guard_s"),
        0.20,
        "motor_evidence.post_request_guard_s",
    )
    _exact_float(
        policy.get("max_inter_sample_s"),
        0.25,
        "motor_evidence.max_inter_sample_s",
    )
    _exact_float(
        policy.get("max_sample_age_s"),
        0.25,
        "motor_evidence.max_sample_age_s",
    )
    _exact_float(
        policy.get("zero_abs_tolerance"),
        0.0,
        "motor_evidence.zero_abs_tolerance",
    )

    topics = _mapping(config.get("topics"), "topics")
    motor_topics = _mapping(topics.get("motor_outputs"), "topics.motor_outputs")
    if set(motor_topics) != set(STAGE2B_ROBOT_NAMES):
        raise ValueError(
            "topics.motor_outputs must contain exactly nokov1, nokov2, and nokov3"
        )
    normalized_topics = {
        name: _absolute_topic(value, f"topics.motor_outputs.{name}")
        for name, value in motor_topics.items()
    }
    expected_topics = {
        name: f"/{name}/{MOTOR_CUSTOM_TOPIC_NAME}"
        for name in STAGE2B_ROBOT_NAMES
    }
    if normalized_topics != expected_topics:
        raise ValueError(
            "topics.motor_outputs must use the isolated /<robot>/motor_outputs names"
        )

    path = _resolve_props_off_path(config, robot_name, props_off_config)
    if not path.is_file():
        raise ValueError(f"Props-off crazyflies YAML does not exist: {path}")
    content = yaml.safe_load(path.read_text(encoding="utf-8"))
    content = _mapping(content, str(path))
    validate_motor_logging_yaml(content, robot_name, source_label=path.name)

    return {
        "robot_name": robot_name,
        "topic": normalized_topics[robot_name],
        "custom_topic_name": MOTOR_CUSTOM_TOPIC_NAME,
        "message_type": MOTOR_MESSAGE_TYPE,
        "frequency_hz": MOTOR_LOG_FREQUENCY_HZ,
        "period_s": 1.0 / MOTOR_LOG_FREQUENCY_HZ,
        "variables_in_value_order": list(MOTOR_LOG_VARIABLES),
        "zero_gate_variables": list(MOTOR_ZERO_GATE_VARIABLES),
        "diagnostic_only_variables": list(MOTOR_DIAGNOSTIC_VARIABLES),
        "storage_bytes_in_value_order": list(MOTOR_LOG_STORAGE_BYTES),
        "payload_bytes": MOTOR_LOG_PAYLOAD_BYTES,
        "required_value_count": len(MOTOR_LOG_VARIABLES),
        "zero_confirmation_samples": int(policy["zero_confirmation_samples"]),
        "post_request_guard_s": float(policy["post_request_guard_s"]),
        "max_inter_sample_s": float(policy["max_inter_sample_s"]),
        "max_sample_age_s": float(policy["max_sample_age_s"]),
        "zero_abs_tolerance": float(policy["zero_abs_tolerance"]),
        "props_off_config_path": str(path),
        "semantics": {
            "motor.m1..m4": (
                "LOG_UINT16 final PWM/DSHOT ratios passed to the motor driver; "
                "zero is not a physical RPM or current measurement"
            ),
            "motor.m1req..m4req": (
                "LOG_INT32 battery-compensated uncapped requested motor power; "
                "diagnostic only because disarm motorsStop() does not refresh it"
            ),
            "float_conversion": (
                "LogDataGeneric converts firmware integers to float32 values"
            ),
            "window_reset": (
                "invalid, nonzero-actual, stale-gap, duplicate, or regressing "
                "samples reset the consecutive window; a later fresh sequence "
                "must establish all required distinct zero samples again"
            ),
        },
    }


@dataclass(frozen=True)
class MotorLogSample:
    local_sequence: int
    robot_name: str
    topic: str
    receive_ros_sec: float
    receive_monotonic_sec: float
    firmware_timestamp_ms: int
    values: tuple[float, ...]
    valid: bool
    actual_outputs_all_zero: bool
    requested_outputs_all_zero: bool
    error: str

    def to_dict(self) -> dict[str, Any]:
        value = asdict(self)
        value["values"] = list(self.values)
        return value


@dataclass(frozen=True)
class MotorEvidenceMarker:
    request_monotonic_sec: float
    local_sequence_at_request: int


@dataclass(frozen=True)
class MotorZeroEvidenceReport:
    passed: bool
    reason: str
    robot_name: str
    topic: str
    marker_sequence: int
    request_monotonic_sec: float
    eligible_sample_count: int
    consecutive_zero_sample_count: int
    required_zero_sample_count: int
    confirmed_local_sequences: tuple[int, ...]
    confirmed_firmware_timestamps_ms: tuple[int, ...]
    latest_sample_age_s: Optional[float]
    invalid_sample_count_after_marker: int
    nonzero_actual_sample_count_after_marker: int
    nonzero_requested_diagnostic_count_after_marker: int

    def to_dict(self) -> dict[str, Any]:
        value = asdict(self)
        value["confirmed_local_sequences"] = list(
            self.confirmed_local_sequences
        )
        value["confirmed_firmware_timestamps_ms"] = list(
            self.confirmed_firmware_timestamps_ms
        )
        return value


def decode_motor_log_sample(
    contract: Mapping[str, Any],
    *,
    local_sequence: int,
    robot_name: str,
    topic: str,
    receive_ros_sec: float,
    receive_monotonic_sec: float,
    firmware_timestamp_ms: Any,
    values: Iterable[Any],
) -> MotorLogSample:
    """Decode one generic log sample; malformed input becomes invalid evidence."""

    errors: list[str] = []
    if robot_name != contract.get("robot_name"):
        errors.append("robot does not match selected contract")
    if topic != contract.get("topic"):
        errors.append("topic does not match selected contract")
    if type(local_sequence) is not int or local_sequence <= 0:
        errors.append("local sequence must be a positive integer")
    normalized_times: list[float] = []
    for label, value in (
        ("receive ROS time", receive_ros_sec),
        ("receive monotonic time", receive_monotonic_sec),
    ):
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            errors.append(f"{label} must be finite")
            normalized_times.append(0.0)
        elif not math.isfinite(float(value)) or float(value) < 0.0:
            errors.append(f"{label} must be finite and non-negative")
            normalized_times.append(0.0)
        else:
            normalized_times.append(float(value))
    if (
        type(firmware_timestamp_ms) is not int
        or not 0 <= firmware_timestamp_ms <= 0xFFFFFFFF
    ):
        errors.append("firmware timestamp must be uint32 milliseconds")
        normalized_timestamp = 0
    else:
        normalized_timestamp = firmware_timestamp_ms
    try:
        raw_values = tuple(values)
    except TypeError:
        raw_values = ()
        errors.append("values must be iterable")
    expected_count = int(contract.get("required_value_count", -1))
    if len(raw_values) != expected_count:
        errors.append(
            f"value count {len(raw_values)} does not match {expected_count}"
        )
    normalized_values: list[float] = []
    for index, value in enumerate(raw_values):
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            errors.append(f"value[{index}] is not finite numeric data")
            normalized_values.append(float("nan"))
            continue
        normalized = float(value)
        normalized_values.append(normalized)
        if not math.isfinite(normalized):
            errors.append(f"value[{index}] is not finite numeric data")

    tolerance = float(contract.get("zero_abs_tolerance", -1.0))
    valid = not errors and tolerance >= 0.0
    actual_count = len(MOTOR_ZERO_GATE_VARIABLES)
    actual_outputs_all_zero = bool(
        valid
        and all(
            abs(value) <= tolerance
            for value in normalized_values[:actual_count]
        )
    )
    requested_outputs_all_zero = bool(
        valid
        and all(
            abs(value) <= tolerance
            for value in normalized_values[actual_count:]
        )
    )
    return MotorLogSample(
        local_sequence=int(local_sequence) if type(local_sequence) is int else 0,
        robot_name=str(robot_name),
        topic=str(topic),
        receive_ros_sec=normalized_times[0],
        receive_monotonic_sec=normalized_times[1],
        firmware_timestamp_ms=normalized_timestamp,
        values=tuple(normalized_values),
        valid=valid,
        actual_outputs_all_zero=actual_outputs_all_zero,
        requested_outputs_all_zero=requested_outputs_all_zero,
        error="; ".join(errors),
    )


def _firmware_time_is_newer(current: int, previous: int) -> bool:
    delta = (int(current) - int(previous)) & 0xFFFFFFFF
    return 0 < delta < 0x80000000


def assess_motor_zero_window(
    contract: Mapping[str, Any],
    samples: Sequence[MotorLogSample],
    marker: MotorEvidenceMarker,
    *,
    now_monotonic_sec: float,
) -> MotorZeroEvidenceReport:
    """Require a fresh, distinct, consecutive post-request all-zero window."""

    if not math.isfinite(float(now_monotonic_sec)):
        raise ValueError("now_monotonic_sec must be finite")
    guard_s = float(contract["post_request_guard_s"])
    eligible_after = float(marker.request_monotonic_sec) + guard_s
    post_marker = [
        sample
        for sample in samples
        if sample.local_sequence > marker.local_sequence_at_request
        and sample.receive_monotonic_sec > marker.request_monotonic_sec
    ]
    eligible = [
        sample
        for sample in post_marker
        if sample.receive_monotonic_sec >= eligible_after
    ]
    invalid_count = sum(not sample.valid for sample in post_marker)
    nonzero_actual_count = sum(
        sample.valid and not sample.actual_outputs_all_zero
        for sample in post_marker
    )
    nonzero_requested_count = sum(
        sample.valid and not sample.requested_outputs_all_zero
        for sample in post_marker
    )
    max_gap = float(contract["max_inter_sample_s"])
    run: list[MotorLogSample] = []
    for sample in eligible:
        if not sample.valid or not sample.actual_outputs_all_zero:
            run = []
            continue
        if run:
            host_gap = sample.receive_monotonic_sec - run[-1].receive_monotonic_sec
            if (
                host_gap <= 0.0
                or host_gap > max_gap
                or not _firmware_time_is_newer(
                    sample.firmware_timestamp_ms,
                    run[-1].firmware_timestamp_ms,
                )
            ):
                run = []
        run.append(sample)

    required = int(contract["zero_confirmation_samples"])
    latest_age: Optional[float] = None
    if eligible:
        latest_age = float(now_monotonic_sec) - eligible[-1].receive_monotonic_sec
    passed = bool(
        len(run) >= required
        and latest_age is not None
        and 0.0 <= latest_age <= float(contract["max_sample_age_s"])
    )
    if not post_marker:
        reason = "no post-request motor samples"
    elif not eligible:
        reason = "no samples survived the post-request guard interval"
    elif not eligible[-1].valid:
        reason = f"latest motor sample is invalid: {eligible[-1].error}"
    elif not eligible[-1].actual_outputs_all_zero:
        reason = "latest actual motor output sample is nonzero"
    elif latest_age is None or latest_age < 0.0:
        reason = "latest motor sample time is invalid"
    elif latest_age > float(contract["max_sample_age_s"]):
        reason = "latest motor sample is stale"
    elif len(run) < required:
        reason = "insufficient consecutive distinct all-zero motor samples"
    else:
        reason = "fresh post-request motor-zero window confirmed"

    confirmed = tuple(run[-required:]) if passed else ()
    return MotorZeroEvidenceReport(
        passed=passed,
        reason=reason,
        robot_name=str(contract["robot_name"]),
        topic=str(contract["topic"]),
        marker_sequence=int(marker.local_sequence_at_request),
        request_monotonic_sec=float(marker.request_monotonic_sec),
        eligible_sample_count=len(eligible),
        consecutive_zero_sample_count=len(run),
        required_zero_sample_count=required,
        confirmed_local_sequences=tuple(
            sample.local_sequence for sample in confirmed
        ),
        confirmed_firmware_timestamps_ms=tuple(
            sample.firmware_timestamp_ms for sample in confirmed
        ),
        latest_sample_age_s=latest_age,
        invalid_sample_count_after_marker=invalid_count,
        nonzero_actual_sample_count_after_marker=nonzero_actual_count,
        nonzero_requested_diagnostic_count_after_marker=nonzero_requested_count,
    )


class MotorEvidenceCollector:
    """Thread-safe selected-aircraft collector with explicit request markers."""

    def __init__(self, contract: Mapping[str, Any]) -> None:
        self.contract = dict(contract)
        self._samples: list[MotorLogSample] = []
        self._lock = threading.Lock()
        self._next_sequence = 1

    def append_values(
        self,
        *,
        firmware_timestamp_ms: Any,
        values: Iterable[Any],
        receive_ros_sec: float,
        receive_monotonic_sec: Optional[float] = None,
    ) -> MotorLogSample:
        if receive_monotonic_sec is None:
            receive_monotonic_sec = time.monotonic()
        with self._lock:
            sequence = self._next_sequence
            self._next_sequence += 1
            sample = decode_motor_log_sample(
                self.contract,
                local_sequence=sequence,
                robot_name=str(self.contract["robot_name"]),
                topic=str(self.contract["topic"]),
                receive_ros_sec=receive_ros_sec,
                receive_monotonic_sec=receive_monotonic_sec,
                firmware_timestamp_ms=firmware_timestamp_ms,
                values=values,
            )
            self._samples.append(sample)
            return sample

    def mark_request(
        self, request_monotonic_sec: Optional[float] = None
    ) -> MotorEvidenceMarker:
        if request_monotonic_sec is None:
            request_monotonic_sec = time.monotonic()
        request_time = float(request_monotonic_sec)
        if not math.isfinite(request_time) or request_time < 0.0:
            raise ValueError("request_monotonic_sec must be finite and non-negative")
        with self._lock:
            return MotorEvidenceMarker(
                request_monotonic_sec=request_time,
                local_sequence_at_request=self._next_sequence - 1,
            )

    def zero_report(
        self,
        marker: MotorEvidenceMarker,
        *,
        now_monotonic_sec: Optional[float] = None,
    ) -> MotorZeroEvidenceReport:
        if now_monotonic_sec is None:
            now_monotonic_sec = time.monotonic()
        with self._lock:
            samples = tuple(self._samples)
        return assess_motor_zero_window(
            self.contract,
            samples,
            marker,
            now_monotonic_sec=float(now_monotonic_sec),
        )

    def samples(self) -> tuple[MotorLogSample, ...]:
        with self._lock:
            return tuple(self._samples)
