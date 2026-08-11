#!/usr/bin/env python3
"""ROS-independent Stage 2B single-aircraft props-off harness core.

This module deliberately contains no ROS, Crazyswarm, or radio imports.  It
models the actions that a future reviewed runtime adapter must execute and
keeps the ordering independently testable::

    preflight clear -> confirmed arm -> finite FullState stream
    -> one atomic stop/disarm -> fresh Status and motor-zero evidence
    -> exact single-aircraft notify ACK -> finished

The CLI is dry-run-only.  ``--execute`` is rejected before an output directory
is created; implementing a live adapter is an explicit external release gate.
"""

from __future__ import annotations

import argparse
import csv
import dataclasses
import hashlib
import json
import math
import os
import sys
import tempfile
from dataclasses import dataclass
from enum import Enum
from numbers import Integral, Real
from pathlib import Path
from typing import Any, Hashable, Mapping, Optional, Sequence

CRAZYFLIE_TRANSPORT_ROOT = Path(__file__).resolve().parents[2]
if str(CRAZYFLIE_TRANSPORT_ROOT) not in sys.path:
    sys.path.insert(0, str(CRAZYFLIE_TRANSPORT_ROOT))

from hover_tests.identification.low_level_landing import (
    AUDITED_SUPERVISOR_KNOWN_MASK,
    FullStateSetpoint,
    NotifyResult,
    StatusSample,
    SUPERVISOR_INFO_IS_ARMED,
)
from hover_tests.recording.motor_evidence import (
    MotorEvidenceCollector,
    MotorEvidenceMarker,
    MotorLogSample,
    MotorZeroEvidenceReport,
)


ROBOT_NAMES = ("nokov1", "nokov2", "nokov3")
MAX_STREAM_COMMANDS = 25
MAX_STREAM_DURATION_S = 0.50
MOTOR_ZERO_REQUIRED_SAMPLES = 5
QUEUE_ZERO_REQUIRED_SAMPLES = 3
MINIMUM_STOP_EVIDENCE_TIMEOUT_S = 0.80
RUNTIME_EXECUTOR_IMPLEMENTED = False
EXECUTION_RELEASE_GATES = (
    "reviewed_rclpy_single_aircraft_adapter",
    "clean_rebuild_and_overlay_prefix_proof",
    "live_single_aircraft_graph_and_uri_proof",
    "selected_rosbag_ready_manifest",
    "fresh_pose_yaw_hold_reference_report",
    "battery_pm_supervisor_preflight_report",
    "preflight_queue_and_outstanding_zero_report",
    "operator_props_removed_airframe_fixed_confirmation",
    "operator_radio_and_single_aircraft_power_confirmation",
)
_TIME_TOLERANCE_S = 1e-9
SUPERVISOR_INFO_CAN_BE_ARMED = 0x0001
SUPERVISOR_INFO_IS_TUMBLED = 0x0020
SUPERVISOR_INFO_IS_LOCKED = 0x0040
SUPERVISOR_INFO_IS_CRASHED = 0x0080
SUPERVISOR_FATAL_MASK = (
    SUPERVISOR_INFO_IS_TUMBLED
    | SUPERVISOR_INFO_IS_LOCKED
    | SUPERVISOR_INFO_IS_CRASHED
)


def _finite_float(name: str, value: Real) -> float:
    if isinstance(value, bool) or not isinstance(value, Real):
        raise TypeError(f"{name} must be a real number")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{name} must be finite")
    return result


def _finite_tuple(name: str, values: Sequence[Real], length: int) -> tuple[float, ...]:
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


def _identity(name: str, value: Hashable) -> Hashable:
    if value is None:
        raise ValueError(f"{name} must not be None")
    try:
        hash(value)
    except TypeError as exc:
        raise TypeError(f"{name} must be hashable") from exc
    return value


def _nonnegative_optional_int(value: Any) -> Optional[int]:
    if isinstance(value, bool) or not isinstance(value, Integral):
        return None
    result = int(value)
    return result if result >= 0 else None


@dataclass(frozen=True)
class ArmServiceResult:
    """Evidence returned by the exact single-aircraft arm service future."""

    request_id: Hashable
    timestamp_s: float
    accepted: bool
    firmware_response_received: bool


def arm_result_from_service_response(
    request_id: Hashable,
    timestamp_s: Real,
    response: object,
) -> ArmServiceResult:
    """Map a ROS-like response without accepting truthy non-boolean values."""

    return ArmServiceResult(
        request_id=request_id,
        timestamp_s=float(timestamp_s),
        accepted=getattr(response, "accepted", False) is True,
        firmware_response_received=(
            getattr(response, "firmware_response_received", False) is True
        ),
    )


@dataclass(frozen=True)
class AtomicDisarmResult:
    """All service-side evidence required from one atomic stop/disarm call."""

    request_id: Hashable
    timestamp_s: float
    accepted: bool
    firmware_response_received: bool
    low_level_quiesced: bool
    stop_link_acked: bool
    cancelled_queued_low_level_packets: Optional[int]
    outgoing_queue_depth: Optional[int]
    outgoing_outstanding_count: Optional[int]
    message: str = ""

    @property
    def completed(self) -> bool:
        return (
            self.accepted
            and self.firmware_response_received
            and self.low_level_quiesced
            and self.stop_link_acked
            and self.cancelled_queued_low_level_packets is not None
            and self.outgoing_queue_depth == 0
            and self.outgoing_outstanding_count == 0
        )


def atomic_disarm_result_from_service_response(
    request_id: Hashable,
    timestamp_s: Real,
    response: object,
) -> AtomicDisarmResult:
    """Fail closed for old/partial Arm responses and malformed counters."""

    message = getattr(response, "message", "")
    return AtomicDisarmResult(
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
        cancelled_queued_low_level_packets=_nonnegative_optional_int(
            getattr(response, "cancelled_queued_low_level_packets", None)
        ),
        outgoing_queue_depth=_nonnegative_optional_int(
            getattr(response, "outgoing_queue_depth", None)
        ),
        outgoing_outstanding_count=_nonnegative_optional_int(
            getattr(response, "outgoing_outstanding_count", None)
        ),
        message=message if isinstance(message, str) else "",
    )


@dataclass(frozen=True)
class StopRequestMarker:
    """Boundary captured immediately before the adapter calls stop/disarm.

    ``motor_local_sequence_at_request`` must come from the same
    :class:`MotorEvidenceCollector` marker later used for the motor-zero report.
    A decision timestamp is not a substitute for this call boundary.
    """

    request_id: Hashable
    request_monotonic_s: float
    motor_local_sequence_at_request: int


@dataclass(frozen=True)
class HoldReferenceEvidence:
    """Fresh selected-pose report that is frozen before the arm request."""

    report_id: Hashable
    robot_name: str
    latest_timestamp_s: float
    position: tuple[float, float, float]
    orientation_xyzw: tuple[float, float, float, float]
    distinct_sample_count: int
    max_position_deviation_m: float
    max_yaw_deviation_rad: float
    valid: bool


@dataclass(frozen=True)
class QueueDrainObservation:
    """One selected-aircraft host queue/outstanding observation."""

    sample_id: Hashable
    robot_name: str
    timestamp_s: float
    queue_depth: int
    outstanding_count: int
    valid: bool = True


@dataclass(frozen=True)
class PropsOffHarnessConfig:
    """Bounded single-aircraft props-off state-machine configuration."""

    robot_name: str = "nokov1"
    stream_hz: float = 50.0
    stream_sample_count: int = 10
    max_stream_lateness_periods: float = 2.0
    preflight_timeout_s: float = 3.0
    arm_confirmation_timeout_s: float = 1.5
    stop_disarm_timeout_s: float = 3.0
    notify_timeout_s: float = 1.5
    max_status_age_s: float = 1.5
    max_motor_age_s: float = 0.25
    max_queue_age_s: float = 0.25
    max_hold_reference_age_s: float = 0.20
    preflight_status_samples: int = 2
    hold_reference_min_samples: int = 3
    hold_reference_max_position_deviation_m: float = 0.010
    hold_reference_max_yaw_deviation_rad: float = math.radians(3.0)
    status_clear_samples: int = 2
    queue_zero_samples: int = QUEUE_ZERO_REQUIRED_SAMPLES
    audited_supervisor_known_mask: int = AUDITED_SUPERVISOR_KNOWN_MASK

    def __post_init__(self) -> None:
        if self.robot_name not in ROBOT_NAMES:
            raise ValueError(f"robot_name must be one of {ROBOT_NAMES}")

        for name in (
            "stream_hz",
            "max_stream_lateness_periods",
            "preflight_timeout_s",
            "arm_confirmation_timeout_s",
            "stop_disarm_timeout_s",
            "notify_timeout_s",
            "max_status_age_s",
            "max_motor_age_s",
            "max_queue_age_s",
            "max_hold_reference_age_s",
            "hold_reference_max_position_deviation_m",
            "hold_reference_max_yaw_deviation_rad",
        ):
            value = _finite_float(name, getattr(self, name))
            if value <= 0.0:
                raise ValueError(f"{name} must be greater than zero")
            object.__setattr__(self, name, value)

        for name in (
            "stream_sample_count",
            "status_clear_samples",
            "preflight_status_samples",
            "hold_reference_min_samples",
            "queue_zero_samples",
        ):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, Integral):
                raise TypeError(f"{name} must be an integer")
            minimum = 1 if name == "stream_sample_count" else 2
            if int(value) < minimum:
                raise ValueError(f"{name} must be at least {minimum}")
            object.__setattr__(self, name, int(value))

        if self.queue_zero_samples != QUEUE_ZERO_REQUIRED_SAMPLES:
            raise ValueError(
                f"queue_zero_samples must be exactly {QUEUE_ZERO_REQUIRED_SAMPLES}"
            )
        if self.preflight_status_samples != 2:
            raise ValueError("preflight_status_samples must be exactly 2")
        if self.hold_reference_min_samples < 3:
            raise ValueError("hold_reference_min_samples must be at least 3")

        if self.stream_sample_count > MAX_STREAM_COMMANDS:
            raise ValueError(
                f"stream_sample_count must not exceed {MAX_STREAM_COMMANDS}"
            )
        if self.stream_duration_s > MAX_STREAM_DURATION_S + _TIME_TOLERANCE_S:
            raise ValueError(
                f"finite stream duration must not exceed {MAX_STREAM_DURATION_S:.2f}s"
            )
        if self.stop_disarm_timeout_s < MINIMUM_STOP_EVIDENCE_TIMEOUT_S:
            raise ValueError(
                "stop_disarm_timeout_s is too short for the audited 200 ms guard "
                "and five-sample 10 Hz motor-zero window"
            )
        mask = self.audited_supervisor_known_mask
        if isinstance(mask, bool) or not isinstance(mask, Integral):
            raise TypeError("audited_supervisor_known_mask must be an integer")
        if int(mask) != AUDITED_SUPERVISOR_KNOWN_MASK:
            raise ValueError("audited_supervisor_known_mask must be exactly 0x07ff")
        object.__setattr__(self, "audited_supervisor_known_mask", int(mask))

    @property
    def stream_period_s(self) -> float:
        return 1.0 / self.stream_hz

    @property
    def stream_duration_s(self) -> float:
        return self.stream_sample_count / self.stream_hz

class PropsOffPhase(str, Enum):
    PRECHECK = "PRECHECK"
    ARM_REQUEST = "ARM_REQUEST"
    ARM_VERIFY = "ARM_VERIFY"
    FINITE_FULLSTATE = "FINITE_FULLSTATE"
    STOP_DISARM = "STOP_DISARM"
    GROUND_VERIFY = "GROUND_VERIFY"
    PRIORITY_CLEANUP = "PRIORITY_CLEANUP"
    POST_NOTIFY_VERIFY = "POST_NOTIFY_VERIFY"
    FINISHED = "FINISHED"
    SAFE_ABORTED = "SAFE_ABORTED"
    STOP_UNCONFIRMED = "STOP_UNCONFIRMED"


TERMINAL_PHASES = {
    PropsOffPhase.FINISHED,
    PropsOffPhase.SAFE_ABORTED,
    PropsOffPhase.STOP_UNCONFIRMED,
}


@dataclass(frozen=True)
class PropsOffDecision:
    """One adapter-facing action set; actions are deliberately non-overlapping."""

    phase: PropsOffPhase
    request_arm: bool = False
    arm_request_id: Optional[str] = None
    publish_full_state: bool = False
    stream_sequence: Optional[int] = None
    command: Optional[FullStateSetpoint] = None
    request_stop_disarm: bool = False
    stop_disarm_request_id: Optional[str] = None
    request_notify: bool = False
    notify_request_id: Optional[str] = None
    finished: bool = False
    operator_intervention: bool = False
    reason: str = ""


class _EvidenceFault(RuntimeError):
    pass


class PropsOffHarnessController:
    """Single-use state machine with a permanent post-arm stream-close latch."""

    def __init__(
        self,
        config: PropsOffHarnessConfig,
        *,
        start_time_s: Real = 0.0,
        run_id: str = "props_off",
    ) -> None:
        if not isinstance(run_id, str) or not run_id.strip():
            raise ValueError("run_id must be a non-empty string")
        self.config = config
        self.start_time_s = _finite_float("start_time_s", start_time_s)
        self.run_id = run_id
        self.phase = PropsOffPhase.PRECHECK
        self._last_now_s = self.start_time_s

        self._arm_request_id = f"{run_id}:arm:1"
        self._stop_request_id = f"{run_id}:stop-disarm:1"
        self._notify_request_id = f"{run_id}:notify:1"
        self._arm_requested_at: Optional[float] = None
        self._stop_requested_at: Optional[float] = None
        self._stop_action_issued_at: Optional[float] = None
        self._stop_motor_marker_sequence: Optional[int] = None
        self._notify_requested_at: Optional[float] = None
        self._notify_acked_at: Optional[float] = None
        self._stream_started_at: Optional[float] = None
        self._stream_sequence = 0
        self._stream_closed = False
        self._stop_request_issued = False
        self._notify_request_issued = False
        self._abort_after_cleanup = False
        self._fault_reason = ""

        self._latest_status: Optional[StatusSample] = None
        self._latest_motor: Optional[MotorLogSample] = None
        self._latest_queue: Optional[QueueDrainObservation] = None
        self._hold_reference: Optional[HoldReferenceEvidence] = None
        self._frozen_command: Optional[FullStateSetpoint] = None
        self._latest_arm_result: Optional[ArmServiceResult] = None
        self._latest_stop_result: Optional[AtomicDisarmResult] = None
        self._latest_notify_result: Optional[NotifyResult] = None
        self._arm_response_confirmed = False
        self._armed_status_confirmed = False
        self._stop_response_confirmed = False
        self._status_clear_count = 0
        self._motor_zero_confirmed = False
        self._queue_zero_count = 0
        self._preflight_queue_zero_count = 0
        self._preflight_clear_status_count = 0
        self._last_clear_status_id: Optional[Hashable] = None
        self._last_zero_queue_id: Optional[Hashable] = None
        self._last_preflight_zero_queue_id: Optional[Hashable] = None
        self._last_preflight_clear_status_id: Optional[Hashable] = None
        self._post_notify_status_clear = False
        self._post_notify_motor_zero = False
        self._post_notify_queue_zero = False

    @property
    def stream_closed(self) -> bool:
        return self._stream_closed

    @property
    def stop_request_count(self) -> int:
        return int(self._stop_request_issued)

    @property
    def fault_reason(self) -> str:
        return self._fault_reason

    def _decision(self, **changes: Any) -> PropsOffDecision:
        decision = PropsOffDecision(phase=self.phase, **changes)
        action_count = sum(
            (
                decision.request_arm,
                decision.publish_full_state,
                decision.request_stop_disarm,
                decision.request_notify,
            )
        )
        if action_count > 1:
            raise AssertionError("props-off actions must never overlap")
        if self._stream_closed and decision.publish_full_state:
            raise AssertionError("FullState cannot resume after stream close")
        if decision.request_arm and self.phase is not PropsOffPhase.ARM_REQUEST:
            raise AssertionError("arm requested outside ARM_REQUEST")
        if decision.request_stop_disarm and self.phase is not PropsOffPhase.STOP_DISARM:
            raise AssertionError("stop/disarm requested outside STOP_DISARM")
        if decision.request_notify and self.phase is not PropsOffPhase.PRIORITY_CLEANUP:
            raise AssertionError("notify requested outside PRIORITY_CLEANUP")
        return decision

    def _terminal_decision(self) -> PropsOffDecision:
        return self._decision(
            finished=self.phase is PropsOffPhase.FINISHED,
            operator_intervention=self.phase is not PropsOffPhase.FINISHED,
            reason=(
                "props-off sequence finished with exact notify ACK"
                if self.phase is PropsOffPhase.FINISHED
                else self._fault_reason
            ),
        )

    def _safe_abort_before_arm(self, reason: str) -> PropsOffDecision:
        self.phase = PropsOffPhase.SAFE_ABORTED
        self._fault_reason = reason
        return self._terminal_decision()

    def _begin_stop(self, now: float, reason: str, *, abort: bool) -> PropsOffDecision:
        self._stream_closed = True
        self._abort_after_cleanup = self._abort_after_cleanup or abort
        if abort and not self._fault_reason:
            self._fault_reason = reason
        if self._stop_request_issued:
            return self._stop_unconfirmed(
                "a second atomic stop/disarm request was prevented"
            )
        self.phase = PropsOffPhase.STOP_DISARM
        self._stop_request_issued = True
        self._stop_action_issued_at = now
        return self._decision(
            request_stop_disarm=True,
            stop_disarm_request_id=self._stop_request_id,
            reason=reason,
        )

    def _stop_unconfirmed(self, reason: str) -> PropsOffDecision:
        self._stream_closed = True
        self.phase = PropsOffPhase.STOP_UNCONFIRMED
        if not self._fault_reason:
            self._fault_reason = reason
        else:
            self._fault_reason = f"{self._fault_reason}; {reason}"
        return self._terminal_decision()

    def _validate_timestamp(self, name: str, value: Real, now: float) -> float:
        timestamp = _finite_float(name, value)
        if timestamp > now + _TIME_TOLERANCE_S:
            raise _EvidenceFault(f"{name} is in the future")
        return timestamp

    def _ingest_status(self, sample: Optional[StatusSample], now: float) -> bool:
        if sample is None:
            return False
        sample_id = _identity("status sample_id", sample.sample_id)
        timestamp = self._validate_timestamp(
            "status timestamp_s", sample.timestamp_s, now
        )
        if not isinstance(sample.valid, bool):
            raise _EvidenceFault("Status valid must be boolean")
        if isinstance(sample.supervisor_info, bool) or not isinstance(
            sample.supervisor_info, Integral
        ):
            raise _EvidenceFault("Status supervisor_info must be an integer")
        supervisor_info = int(sample.supervisor_info)
        if not 0 <= supervisor_info <= 0xFFFF:
            raise _EvidenceFault("Status supervisor_info is outside uint16")
        if not sample.valid:
            return False
        unknown = supervisor_info & ~self.config.audited_supervisor_known_mask
        if unknown:
            raise _EvidenceFault(
                f"Status contains unaudited supervisor bits 0x{unknown:04x}"
            )
        fatal = supervisor_info & SUPERVISOR_FATAL_MASK
        if fatal:
            raise _EvidenceFault(
                f"Status contains fatal supervisor condition bits 0x{fatal:04x}"
            )
        normalized = StatusSample(
            sample_id=sample_id,
            timestamp_s=timestamp,
            supervisor_info=supervisor_info,
            valid=True,
        )
        previous = self._latest_status
        if previous is not None:
            if sample_id == previous.sample_id:
                if normalized != previous:
                    raise _EvidenceFault(
                        "Status sample_id was reused with changed data"
                    )
                return False
            if timestamp <= previous.timestamp_s:
                return False
        self._latest_status = normalized
        return True

    def _ingest_motor(
        self, sample: Optional[MotorLogSample], now: float
    ) -> bool:
        if sample is None:
            return False
        sample_id = _identity("motor local_sequence", sample.local_sequence)
        timestamp = self._validate_timestamp(
            "motor receive_monotonic_sec", sample.receive_monotonic_sec, now
        )
        for name in (
            "valid",
            "actual_outputs_all_zero",
            "requested_outputs_all_zero",
        ):
            if not isinstance(getattr(sample, name), bool):
                raise _EvidenceFault(f"motor {name} must be boolean")
        if not sample.valid:
            raise _EvidenceFault(
                "latest selected-aircraft motor sample is invalid: "
                + (sample.error or "unspecified decoder failure")
            )
        if sample.robot_name != self.config.robot_name:
            raise _EvidenceFault("motor sample does not match the selected robot")
        if sample.topic != f"/{self.config.robot_name}/motor_outputs":
            raise _EvidenceFault("motor sample does not match the selected topic")
        if not isinstance(sample.values, tuple) or len(sample.values) != 8:
            raise _EvidenceFault("motor sample must contain the audited eight values")
        if any(not math.isfinite(float(value)) for value in sample.values):
            raise _EvidenceFault("motor sample values must be finite")
        normalized = sample
        previous = self._latest_motor
        if previous is not None:
            if sample_id == previous.local_sequence:
                if normalized != previous:
                    raise _EvidenceFault(
                        "motor local_sequence was reused with changed data"
                    )
                return False
            if timestamp <= previous.receive_monotonic_sec:
                return False
        self._latest_motor = normalized
        return True

    def _ingest_hold_reference(
        self,
        report: Optional[HoldReferenceEvidence],
        now: float,
    ) -> bool:
        if report is None:
            return False
        if self._arm_requested_at is not None:
            raise _EvidenceFault("hold reference cannot change after the arm request")
        _identity("hold reference report_id", report.report_id)
        if report.robot_name != self.config.robot_name:
            raise _EvidenceFault("hold reference does not match the selected robot")
        if not isinstance(report.valid, bool) or report.valid is not True:
            raise _EvidenceFault("hold reference report is invalid")
        timestamp = self._validate_timestamp(
            "hold reference latest_timestamp_s", report.latest_timestamp_s, now
        )
        if now - timestamp > self.config.max_hold_reference_age_s:
            raise _EvidenceFault("hold reference report is stale")
        position = _finite_tuple("hold reference position", report.position, 3)
        orientation = _finite_tuple(
            "hold reference orientation_xyzw", report.orientation_xyzw, 4
        )
        norm = math.sqrt(sum(value * value for value in orientation))
        if abs(norm - 1.0) > 1e-6:
            raise _EvidenceFault("hold reference quaternion must be unit length")
        count = report.distinct_sample_count
        if (
            isinstance(count, bool)
            or not isinstance(count, Integral)
            or int(count) < self.config.hold_reference_min_samples
        ):
            raise _EvidenceFault("hold reference lacks distinct pose samples")
        position_deviation = _finite_float(
            "hold reference max_position_deviation_m",
            report.max_position_deviation_m,
        )
        yaw_deviation = _finite_float(
            "hold reference max_yaw_deviation_rad",
            report.max_yaw_deviation_rad,
        )
        if position_deviation < 0.0 or (
            position_deviation
            > self.config.hold_reference_max_position_deviation_m
        ):
            raise _EvidenceFault("hold reference position spread exceeds its bound")
        if yaw_deviation < 0.0 or (
            yaw_deviation > self.config.hold_reference_max_yaw_deviation_rad
        ):
            raise _EvidenceFault("hold reference yaw spread exceeds its bound")
        normalized = HoldReferenceEvidence(
            report_id=report.report_id,
            robot_name=report.robot_name,
            latest_timestamp_s=timestamp,
            position=position,
            orientation_xyzw=orientation,
            distinct_sample_count=int(count),
            max_position_deviation_m=position_deviation,
            max_yaw_deviation_rad=yaw_deviation,
            valid=True,
        )
        if self._hold_reference is not None:
            previous = self._hold_reference
            if normalized.report_id == previous.report_id:
                if normalized != previous:
                    raise _EvidenceFault(
                        "hold reference report_id was reused with changed data"
                    )
                return False
            if normalized.latest_timestamp_s <= previous.latest_timestamp_s:
                raise _EvidenceFault(
                    "replacement hold reference must be newer than the previous report"
                )
        self._hold_reference = normalized
        self._frozen_command = FullStateSetpoint(
            position=normalized.position,
            velocity=(0.0, 0.0, 0.0),
            acceleration=(0.0, 0.0, 0.0),
            orientation_xyzw=normalized.orientation_xyzw,
            angular_velocity=(0.0, 0.0, 0.0),
        )
        return True

    def _update_preflight_queue(self, queue_is_new: bool) -> None:
        if not queue_is_new or self._latest_queue is None:
            return
        queue = self._latest_queue
        if queue.queue_depth != 0 or queue.outstanding_count != 0:
            self._preflight_queue_zero_count = 0
            self._last_preflight_zero_queue_id = None
        elif queue.sample_id != self._last_preflight_zero_queue_id:
            self._last_preflight_zero_queue_id = queue.sample_id
            self._preflight_queue_zero_count += 1

    def _update_preflight_status(self, status_is_new: bool) -> None:
        if not status_is_new or self._latest_status is None:
            return
        status = self._latest_status
        qualifies = (
            not status.armed
            and bool(status.supervisor_info & SUPERVISOR_INFO_CAN_BE_ARMED)
        )
        if not qualifies:
            self._preflight_clear_status_count = 0
            self._last_preflight_clear_status_id = None
        elif status.sample_id != self._last_preflight_clear_status_id:
            self._last_preflight_clear_status_id = status.sample_id
            self._preflight_clear_status_count += 1

    def _ingest_queue(
        self,
        sample: Optional[QueueDrainObservation],
        now: float,
    ) -> bool:
        if sample is None:
            return False
        sample_id = _identity("queue sample_id", sample.sample_id)
        timestamp = self._validate_timestamp(
            "queue timestamp_s", sample.timestamp_s, now
        )
        if sample.robot_name != self.config.robot_name:
            raise _EvidenceFault("queue evidence does not match the selected robot")
        if not isinstance(sample.valid, bool) or sample.valid is not True:
            raise _EvidenceFault("latest queue evidence is invalid")
        for name in ("queue_depth", "outstanding_count"):
            value = getattr(sample, name)
            if (
                isinstance(value, bool)
                or not isinstance(value, Integral)
                or int(value) < 0
            ):
                raise _EvidenceFault(f"queue evidence {name} is invalid")
        normalized = QueueDrainObservation(
            sample_id=sample_id,
            robot_name=sample.robot_name,
            timestamp_s=timestamp,
            queue_depth=int(sample.queue_depth),
            outstanding_count=int(sample.outstanding_count),
            valid=True,
        )
        previous = self._latest_queue
        if previous is not None:
            if sample_id == previous.sample_id:
                if normalized != previous:
                    raise _EvidenceFault("queue sample_id was reused with changed data")
                return False
            if timestamp <= previous.timestamp_s:
                return False
        self._latest_queue = normalized
        return True

    def _ingest_stop_marker(
        self,
        marker: Optional[StopRequestMarker],
        now: float,
    ) -> bool:
        if marker is None:
            return False
        if not self._stop_request_issued or self._stop_action_issued_at is None:
            raise _EvidenceFault("stop request marker arrived before its action")
        if self._stop_requested_at is not None:
            normalized_time = _finite_float(
                "stop marker request_monotonic_s", marker.request_monotonic_s
            )
            if (
                marker.request_id != self._stop_request_id
                or not math.isclose(
                    normalized_time,
                    self._stop_requested_at,
                    rel_tol=0.0,
                    abs_tol=1e-9,
                )
                or marker.motor_local_sequence_at_request
                != self._stop_motor_marker_sequence
            ):
                raise _EvidenceFault("stop request marker changed after capture")
            return False
        if marker.request_id != self._stop_request_id:
            raise _EvidenceFault("stop request marker has the wrong request_id")
        timestamp = self._validate_timestamp(
            "stop marker request_monotonic_s", marker.request_monotonic_s, now
        )
        if timestamp < self._stop_action_issued_at:
            raise _EvidenceFault("stop request marker predates its action")
        sequence = marker.motor_local_sequence_at_request
        if isinstance(sequence, bool) or not isinstance(sequence, Integral) or sequence < 0:
            raise _EvidenceFault("stop marker motor sequence is invalid")
        self._stop_requested_at = timestamp
        self._stop_motor_marker_sequence = int(sequence)
        return True

    def _ingest_motor_zero_report(
        self,
        report: Optional[MotorZeroEvidenceReport],
    ) -> bool:
        if report is None:
            return False
        if self._stop_requested_at is None:
            raise _EvidenceFault("motor-zero report arrived before stop/disarm")
        if not isinstance(report.passed, bool):
            raise _EvidenceFault("motor-zero report passed must be boolean")
        if report.robot_name != self.config.robot_name:
            raise _EvidenceFault("motor-zero report robot does not match")
        if report.topic != f"/{self.config.robot_name}/motor_outputs":
            raise _EvidenceFault("motor-zero report topic does not match")
        request_time = _finite_float(
            "motor-zero report request_monotonic_sec",
            report.request_monotonic_sec,
        )
        if not math.isclose(
            request_time,
            self._stop_requested_at,
            rel_tol=0.0,
            abs_tol=1e-6,
        ):
            raise _EvidenceFault(
                "motor-zero report marker does not match the stop request"
            )
        if (
            type(report.marker_sequence) is not int
            or report.marker_sequence != self._stop_motor_marker_sequence
        ):
            raise _EvidenceFault(
                "motor-zero report sequence does not match the stop marker"
            )
        required = report.required_zero_sample_count
        consecutive = report.consecutive_zero_sample_count
        sequences = tuple(report.confirmed_local_sequences)
        firmware_times = tuple(report.confirmed_firmware_timestamps_ms)
        if (
            isinstance(required, bool)
            or not isinstance(required, Integral)
            or int(required) != MOTOR_ZERO_REQUIRED_SAMPLES
            or isinstance(consecutive, bool)
            or not isinstance(consecutive, Integral)
            or int(consecutive) < 0
        ):
            raise _EvidenceFault("motor-zero report counts are invalid")
        if report.passed:
            if (
                int(consecutive) < int(required)
                or len(sequences) != int(required)
                or len(firmware_times) != int(required)
                or len(set(sequences)) != len(sequences)
                or len(set(firmware_times)) != len(firmware_times)
                or any(type(value) is not int for value in sequences)
                or any(type(value) is not int for value in firmware_times)
                or any(
                    later <= earlier
                    for earlier, later in zip(sequences, sequences[1:])
                )
            ):
                raise _EvidenceFault(
                    "passed motor-zero report lacks its distinct confirmation window"
                )
            age = report.latest_sample_age_s
            if (
                age is None
                or not math.isfinite(float(age))
                or not 0.0 <= float(age) <= self.config.max_motor_age_s
            ):
                raise _EvidenceFault(
                    "passed motor-zero report does not contain fresh evidence"
                )
            self._motor_zero_confirmed = True
            return True
        return False

    def _ingest_arm_result(
        self, result: Optional[ArmServiceResult], now: float
    ) -> bool:
        if result is None:
            return False
        if self._arm_requested_at is None:
            raise _EvidenceFault("arm result arrived before the arm request")
        request_id = _identity("arm result request_id", result.request_id)
        if request_id != self._arm_request_id:
            raise _EvidenceFault("arm result does not match the active request")
        timestamp = self._validate_timestamp(
            "arm result timestamp_s", result.timestamp_s, now
        )
        for name in ("accepted", "firmware_response_received"):
            if not isinstance(getattr(result, name), bool):
                raise _EvidenceFault(f"arm result {name} must be boolean")
        normalized = ArmServiceResult(
            request_id,
            timestamp,
            result.accepted,
            result.firmware_response_received,
        )
        previous = self._latest_arm_result
        if previous is not None:
            if normalized != previous:
                raise _EvidenceFault("arm result changed for one request_id")
            return False
        self._latest_arm_result = normalized
        return True

    def _ingest_stop_result(
        self, result: Optional[AtomicDisarmResult], now: float
    ) -> bool:
        if result is None:
            return False
        if self._stop_requested_at is None:
            raise _EvidenceFault(
                "stop/disarm result arrived before the call_async marker"
            )
        request_id = _identity("stop result request_id", result.request_id)
        if request_id != self._stop_request_id:
            raise _EvidenceFault("stop/disarm result does not match the active request")
        timestamp = self._validate_timestamp(
            "stop result timestamp_s", result.timestamp_s, now
        )
        for name in (
            "accepted",
            "firmware_response_received",
            "low_level_quiesced",
            "stop_link_acked",
        ):
            if not isinstance(getattr(result, name), bool):
                raise _EvidenceFault(f"stop/disarm result {name} must be boolean")
        for name in (
            "cancelled_queued_low_level_packets",
            "outgoing_queue_depth",
            "outgoing_outstanding_count",
        ):
            value = getattr(result, name)
            if value is not None and (
                isinstance(value, bool)
                or not isinstance(value, Integral)
                or int(value) < 0
            ):
                raise _EvidenceFault(f"stop/disarm result {name} is invalid")
        if not isinstance(result.message, str):
            raise _EvidenceFault("stop/disarm result message must be a string")
        normalized = AtomicDisarmResult(
            request_id=request_id,
            timestamp_s=timestamp,
            accepted=result.accepted,
            firmware_response_received=result.firmware_response_received,
            low_level_quiesced=result.low_level_quiesced,
            stop_link_acked=result.stop_link_acked,
            cancelled_queued_low_level_packets=(
                None
                if result.cancelled_queued_low_level_packets is None
                else int(result.cancelled_queued_low_level_packets)
            ),
            outgoing_queue_depth=(
                None
                if result.outgoing_queue_depth is None
                else int(result.outgoing_queue_depth)
            ),
            outgoing_outstanding_count=(
                None
                if result.outgoing_outstanding_count is None
                else int(result.outgoing_outstanding_count)
            ),
            message=result.message,
        )
        previous = self._latest_stop_result
        if previous is not None:
            if normalized != previous:
                raise _EvidenceFault("stop/disarm result changed for one request_id")
            return False
        self._latest_stop_result = normalized
        return True

    def _ingest_notify_result(
        self, result: Optional[NotifyResult], now: float
    ) -> bool:
        if result is None:
            return False
        if self._notify_requested_at is None:
            raise _EvidenceFault("notify result arrived before the notify request")
        request_id = _identity("notify result request_id", result.request_id)
        if request_id != self._notify_request_id:
            raise _EvidenceFault("notify result does not match the active request")
        timestamp = self._validate_timestamp(
            "notify result timestamp_s", result.timestamp_s, now
        )
        for name in ("accepted", "link_acked"):
            if not isinstance(getattr(result, name), bool):
                raise _EvidenceFault(f"notify result {name} must be boolean")
        if not isinstance(result.message, str):
            raise _EvidenceFault("notify result message must be a string")
        normalized = NotifyResult(
            request_id=request_id,
            timestamp_s=timestamp,
            accepted=result.accepted,
            link_acked=result.link_acked,
            message=result.message,
        )
        previous = self._latest_notify_result
        if previous is not None:
            if normalized != previous:
                raise _EvidenceFault("notify result changed for one request_id")
            return False
        self._latest_notify_result = normalized
        return True

    def _fresh_status(self, now: float) -> StatusSample:
        if self._latest_status is None:
            raise _EvidenceFault("validated Status evidence is missing")
        if now - self._latest_status.timestamp_s > self.config.max_status_age_s:
            raise _EvidenceFault("validated Status evidence is stale")
        return self._latest_status

    def _fresh_motor(self, now: float) -> MotorLogSample:
        if self._latest_motor is None:
            raise _EvidenceFault("validated motor evidence is missing")
        if (
            now - self._latest_motor.receive_monotonic_sec
            > self.config.max_motor_age_s
        ):
            raise _EvidenceFault("validated motor evidence is stale")
        return self._latest_motor

    def _fresh_queue(self, now: float) -> QueueDrainObservation:
        if self._latest_queue is None:
            raise _EvidenceFault("validated queue evidence is missing")
        if now - self._latest_queue.timestamp_s > self.config.max_queue_age_s:
            raise _EvidenceFault("validated queue evidence is stale")
        return self._latest_queue

    def _update_post_stop_evidence(
        self,
        *,
        status_is_new: bool,
        queue_is_new: bool,
    ) -> None:
        assert self._stop_requested_at is not None
        if status_is_new and self._latest_status is not None:
            status = self._latest_status
            if status.timestamp_s > self._stop_requested_at:
                if status.armed:
                    self._status_clear_count = 0
                    self._last_clear_status_id = None
                elif status.sample_id != self._last_clear_status_id:
                    self._last_clear_status_id = status.sample_id
                    self._status_clear_count += 1
        if queue_is_new and self._latest_queue is not None:
            queue = self._latest_queue
            if queue.timestamp_s > self._stop_requested_at:
                if queue.queue_depth != 0 or queue.outstanding_count != 0:
                    self._queue_zero_count = 0
                    self._last_zero_queue_id = None
                elif queue.sample_id != self._last_zero_queue_id:
                    self._last_zero_queue_id = queue.sample_id
                    self._queue_zero_count += 1

    def step(
        self,
        *,
        now_s: Real,
        status: Optional[StatusSample] = None,
        motor: Optional[MotorLogSample] = None,
        hold_reference: Optional[HoldReferenceEvidence] = None,
        queue: Optional[QueueDrainObservation] = None,
        stop_request_marker: Optional[StopRequestMarker] = None,
        motor_zero_report: Optional[MotorZeroEvidenceReport] = None,
        arm_result: Optional[ArmServiceResult] = None,
        stop_disarm_result: Optional[AtomicDisarmResult] = None,
        notify_result: Optional[NotifyResult] = None,
    ) -> PropsOffDecision:
        """Advance one cycle and return at most one runtime-adapter action."""

        if self.phase in TERMINAL_PHASES:
            return self._terminal_decision()

        try:
            now = _finite_float("now_s", now_s)
            if now < self._last_now_s:
                raise _EvidenceFault("now_s moved backwards")
            self._last_now_s = now
            status_is_new = self._ingest_status(status, now)
            motor_is_new = self._ingest_motor(motor, now)
            self._ingest_hold_reference(hold_reference, now)
            queue_is_new = self._ingest_queue(queue, now)
            if self.phase is PropsOffPhase.PRECHECK:
                self._update_preflight_queue(queue_is_new)
                self._update_preflight_status(status_is_new)
            arm_result_is_new = self._ingest_arm_result(arm_result, now)
            self._ingest_stop_marker(stop_request_marker, now)
            stop_result_is_new = self._ingest_stop_result(
                stop_disarm_result, now
            )
            notify_result_is_new = self._ingest_notify_result(notify_result, now)
            self._ingest_motor_zero_report(motor_zero_report)

            if self.phase is PropsOffPhase.PRECHECK:
                if now - self.start_time_s > self.config.preflight_timeout_s:
                    return self._safe_abort_before_arm(
                        "preflight Status/motor-zero evidence timed out"
                    )
                try:
                    current_status = self._fresh_status(now)
                    current_motor = self._fresh_motor(now)
                    self._fresh_queue(now)
                except _EvidenceFault:
                    return self._decision(
                        reason=(
                            "waiting for fresh preflight Status/motor/queue evidence"
                        )
                    )
                if current_status.armed:
                    return self._safe_abort_before_arm(
                        "aircraft was already armed before the harness request"
                    )
                if not (
                    current_status.supervisor_info
                    & SUPERVISOR_INFO_CAN_BE_ARMED
                ):
                    return self._safe_abort_before_arm(
                        "Status CAN_BE_ARMED was clear before the arm request"
                    )
                if not current_motor.actual_outputs_all_zero:
                    return self._safe_abort_before_arm(
                        "actual motor output was non-zero before the harness request"
                    )
                if (
                    self._preflight_clear_status_count
                    < self.config.preflight_status_samples
                ):
                    return self._decision(
                        reason=(
                            "waiting for two distinct disarmed CAN_BE_ARMED Status "
                            "samples"
                        )
                    )
                if self._hold_reference is None or self._frozen_command is None:
                    return self._decision(
                        reason="waiting for fresh selected pose/yaw hold reference"
                    )
                if (
                    now - self._hold_reference.latest_timestamp_s
                    > self.config.max_hold_reference_age_s
                ):
                    return self._decision(
                        reason="hold reference became stale; require a fresh report"
                    )
                if (
                    self._preflight_queue_zero_count
                    < self.config.queue_zero_samples
                ):
                    return self._decision(
                        reason=(
                            "waiting for three distinct preflight queue/outstanding "
                            "zero samples"
                        )
                    )
                self.phase = PropsOffPhase.ARM_REQUEST
                self._arm_requested_at = now
                return self._decision(
                    request_arm=True,
                    arm_request_id=self._arm_request_id,
                    reason="request exact single-aircraft arm confirmation",
                )

            if self.phase is PropsOffPhase.ARM_REQUEST:
                self.phase = PropsOffPhase.ARM_VERIFY

            if self.phase is PropsOffPhase.ARM_VERIFY:
                assert self._arm_requested_at is not None
                if arm_result_is_new and self._latest_arm_result is not None:
                    result = self._latest_arm_result
                    if result.timestamp_s < self._arm_requested_at:
                        raise _EvidenceFault("arm result predates its request")
                    if not (result.accepted and result.firmware_response_received):
                        return self._begin_stop(
                            now,
                            "arm was not exactly confirmed; request bounded atomic stop",
                            abort=True,
                        )
                    self._arm_response_confirmed = True
                if status_is_new and self._latest_status is not None:
                    status_sample = self._latest_status
                    if (
                        status_sample.timestamp_s > self._arm_requested_at
                        and status_sample.armed
                    ):
                        self._armed_status_confirmed = True
                if self._arm_response_confirmed and self._armed_status_confirmed:
                    self.phase = PropsOffPhase.FINITE_FULLSTATE
                    self._stream_started_at = now
                elif (
                    now - self._arm_requested_at
                    >= self.config.arm_confirmation_timeout_s
                ):
                    return self._begin_stop(
                        now,
                        "arm confirmation timed out; request bounded atomic stop",
                        abort=True,
                    )
                else:
                    return self._decision(
                        reason="waiting for arm response and fresh armed Status"
                    )

            if self.phase is PropsOffPhase.FINITE_FULLSTATE:
                current_status = self._fresh_status(now)
                if not current_status.armed:
                    raise _EvidenceFault(
                        "armed Status cleared before the stop/disarm request"
                    )
                assert self._stream_started_at is not None
                if self._stream_sequence >= self.config.stream_sample_count:
                    return self._begin_stop(
                        now,
                        "finite FullState stream completed; atomically quiesce and disarm",
                        abort=False,
                    )
                target_time = (
                    self._stream_started_at
                    + self._stream_sequence * self.config.stream_period_s
                )
                lateness = now - target_time
                maximum_lateness = (
                    self.config.max_stream_lateness_periods
                    * self.config.stream_period_s
                )
                if lateness > maximum_lateness + _TIME_TOLERANCE_S:
                    raise _EvidenceFault("FullState scheduler lateness exceeded its bound")
                if now + _TIME_TOLERANCE_S < target_time:
                    return self._decision(reason="waiting for the next finite stream tick")
                sequence = self._stream_sequence
                self._stream_sequence += 1
                if self._frozen_command is None:
                    raise _EvidenceFault("frozen FullState hold reference is missing")
                return self._decision(
                    publish_full_state=True,
                    stream_sequence=sequence,
                    command=self._frozen_command,
                    reason="publish one bounded single-aircraft FullState hold",
                )

            if self.phase in (
                PropsOffPhase.STOP_DISARM,
                PropsOffPhase.GROUND_VERIFY,
            ):
                if self._stop_requested_at is None:
                    assert self._stop_action_issued_at is not None
                    if (
                        now - self._stop_action_issued_at
                        > self.config.max_stream_lateness_periods
                        * self.config.stream_period_s
                    ):
                        return self._stop_unconfirmed(
                            "runtime adapter did not return the call_async stop marker"
                        )
                    return self._decision(
                        reason="waiting for the actual stop/disarm call_async marker"
                    )
                self._update_post_stop_evidence(
                    status_is_new=status_is_new,
                    queue_is_new=queue_is_new,
                )
                if (
                    self._motor_zero_confirmed
                    and motor_is_new
                    and self._latest_motor is not None
                    and not self._latest_motor.actual_outputs_all_zero
                ):
                    return self._stop_unconfirmed(
                        "actual motor output became nonzero after its zero report"
                    )
                if stop_result_is_new and self._latest_stop_result is not None:
                    result = self._latest_stop_result
                    if result.timestamp_s < self._stop_requested_at:
                        raise _EvidenceFault("stop/disarm result predates its request")
                    if not result.completed:
                        return self._stop_unconfirmed(
                            "atomic stop/disarm response was incomplete or rejected"
                        )
                    self._stop_response_confirmed = True
                    self.phase = PropsOffPhase.GROUND_VERIFY
                if (
                    self._stop_response_confirmed
                    and self._status_clear_count >= self.config.status_clear_samples
                    and self._motor_zero_confirmed
                    and self._queue_zero_count >= self.config.queue_zero_samples
                ):
                    current_status = self._fresh_status(now)
                    current_motor = self._fresh_motor(now)
                    current_queue = self._fresh_queue(now)
                    if current_status.armed:
                        return self._stop_unconfirmed(
                            "armed Status was set at the ground verification gate"
                        )
                    if not current_motor.actual_outputs_all_zero:
                        return self._stop_unconfirmed(
                            "actual motor output was nonzero at the ground gate"
                        )
                    if (
                        current_queue.queue_depth != 0
                        or current_queue.outstanding_count != 0
                    ):
                        return self._stop_unconfirmed(
                            "queue/outstanding was nonzero at the ground gate"
                        )
                    self.phase = PropsOffPhase.PRIORITY_CLEANUP
                    return self._decision(
                        reason=(
                            "atomic stop confirmed with fresh armed-clear Status and "
                            "fresh motor-zero window plus three queue/outstanding zeros"
                        )
                    )
                if (
                    now - self._stop_requested_at
                    >= self.config.stop_disarm_timeout_s
                ):
                    return self._stop_unconfirmed(
                        "atomic stop/disarm, Status-clear, motor-zero, or queue-zero "
                        "evidence timed out"
                    )
                return self._decision(
                    reason=(
                        "waiting for atomic response, fresh Status clear, motor zero, "
                        "and three queue/outstanding zeros"
                    )
                )

            if self.phase is PropsOffPhase.PRIORITY_CLEANUP:
                current_status = self._fresh_status(now)
                current_motor = self._fresh_motor(now)
                current_queue = self._fresh_queue(now)
                if current_status.armed:
                    return self._stop_unconfirmed(
                        "armed Status reappeared during priority cleanup"
                    )
                if not current_motor.actual_outputs_all_zero:
                    return self._stop_unconfirmed(
                        "actual motor output became nonzero during priority cleanup"
                    )
                if current_queue.queue_depth != 0 or current_queue.outstanding_count != 0:
                    return self._stop_unconfirmed(
                        "queue/outstanding became nonzero during priority cleanup"
                    )
                if not self._notify_request_issued:
                    self._notify_request_issued = True
                    self._notify_requested_at = now
                    return self._decision(
                        request_notify=True,
                        notify_request_id=self._notify_request_id,
                        reason="request exact single-aircraft ground priority cleanup",
                    )
                assert self._notify_requested_at is not None
                if notify_result_is_new and self._latest_notify_result is not None:
                    result = self._latest_notify_result
                    if result.timestamp_s < self._notify_requested_at:
                        raise _EvidenceFault("notify result predates its request")
                    if not result.completed:
                        return self._stop_unconfirmed(
                            "priority cleanup lacked request acceptance or exact link ACK"
                        )
                    self._notify_acked_at = result.timestamp_s
                    self.phase = PropsOffPhase.POST_NOTIFY_VERIFY
                    return self._decision(
                        reason=(
                            "exact notify ACK received; require fresh post-ACK Status, "
                            "actual motor, and queue-zero evidence"
                        )
                    )
                if now - self._notify_requested_at >= self.config.notify_timeout_s:
                    return self._stop_unconfirmed(
                        "priority cleanup exact notify ACK timed out"
                    )
                return self._decision(reason="waiting for exact notify packet ACK")

            if self.phase is PropsOffPhase.POST_NOTIFY_VERIFY:
                assert self._notify_acked_at is not None
                if status_is_new and self._latest_status is not None:
                    status_sample = self._latest_status
                    if status_sample.armed:
                        return self._stop_unconfirmed(
                            "armed Status reappeared after the notify ACK"
                        )
                    if status_sample.timestamp_s > self._notify_acked_at:
                        self._post_notify_status_clear = True
                if motor_is_new and self._latest_motor is not None:
                    motor_sample = self._latest_motor
                    if not motor_sample.actual_outputs_all_zero:
                        return self._stop_unconfirmed(
                            "actual motor output became nonzero after the notify ACK"
                        )
                    if motor_sample.receive_monotonic_sec > self._notify_acked_at:
                        self._post_notify_motor_zero = True
                if queue_is_new and self._latest_queue is not None:
                    queue_sample = self._latest_queue
                    if (
                        queue_sample.queue_depth != 0
                        or queue_sample.outstanding_count != 0
                    ):
                        return self._stop_unconfirmed(
                            "queue/outstanding became nonzero after the notify ACK"
                        )
                    if queue_sample.timestamp_s > self._notify_acked_at:
                        self._post_notify_queue_zero = True
                self._fresh_status(now)
                self._fresh_motor(now)
                self._fresh_queue(now)
                if (
                    self._post_notify_status_clear
                    and self._post_notify_motor_zero
                    and self._post_notify_queue_zero
                ):
                    self.phase = (
                        PropsOffPhase.SAFE_ABORTED
                        if self._abort_after_cleanup
                        else PropsOffPhase.FINISHED
                    )
                    if (
                        self.phase is PropsOffPhase.SAFE_ABORTED
                        and not self._fault_reason
                    ):
                        self._fault_reason = (
                            "sequence safely stopped after an earlier fault"
                        )
                    return self._terminal_decision()
                if now - self._notify_acked_at >= self.config.notify_timeout_s:
                    return self._stop_unconfirmed(
                        "post-notify fresh safety evidence timed out"
                    )
                return self._decision(
                    reason="waiting for fresh post-notify safety evidence"
                )

            raise AssertionError(f"unhandled props-off phase {self.phase}")
        except (TypeError, ValueError, _EvidenceFault) as exc:
            if self._arm_requested_at is None:
                return self._safe_abort_before_arm(str(exc))
            if not self._stop_request_issued:
                return self._begin_stop(
                    self._last_now_s,
                    f"fail-closed after arm request: {exc}",
                    abort=True,
                )
            return self._stop_unconfirmed(str(exc))


EVENT_FIELDS = (
    "cycle",
    "now_s",
    "phase",
    "request_arm",
    "arm_request_id",
    "publish_full_state",
    "stream_sequence",
    "request_stop_disarm",
    "stop_disarm_request_id",
    "request_notify",
    "notify_request_id",
    "status_sample_id",
    "status_supervisor_info",
    "status_armed",
    "hold_reference_report_id",
    "queue_sample_id",
    "queue_depth",
    "outstanding_count",
    "motor_sample_id",
    "motor_actual_all_zero",
    "motor_requested_all_zero_diagnostic",
    "motor_zero_report_passed",
    "motor_zero_report_reason",
    "arm_result_request_id",
    "stop_result_request_id",
    "stop_marker_request_id",
    "stop_marker_motor_sequence",
    "notify_result_request_id",
    "finished",
    "operator_intervention",
    "reason",
)

ACTION_FIELDS = (
    "action_sequence",
    "action",
    "request_id",
    "stream_sequence",
    "now_s",
    "robot_name",
    "phase",
    "position_x",
    "position_y",
    "position_z",
    "orientation_qx",
    "orientation_qy",
    "orientation_qz",
    "orientation_qw",
    "velocity_x",
    "velocity_y",
    "velocity_z",
    "angular_velocity_x",
    "angular_velocity_y",
    "angular_velocity_z",
    "acceleration_x",
    "acceleration_y",
    "acceleration_z",
)


def _event_row(
    cycle: int,
    now: float,
    decision: PropsOffDecision,
    *,
    status: Optional[StatusSample],
    motor: Optional[MotorLogSample],
    hold_reference: Optional[HoldReferenceEvidence],
    queue: Optional[QueueDrainObservation],
    stop_request_marker: Optional[StopRequestMarker],
    motor_zero_report: Optional[MotorZeroEvidenceReport],
    arm_result: Optional[ArmServiceResult],
    stop_result: Optional[AtomicDisarmResult],
    notify_result: Optional[NotifyResult],
) -> dict[str, Any]:
    return {
        "cycle": cycle,
        "now_s": now,
        "phase": decision.phase.value,
        "request_arm": decision.request_arm,
        "arm_request_id": decision.arm_request_id,
        "publish_full_state": decision.publish_full_state,
        "stream_sequence": decision.stream_sequence,
        "request_stop_disarm": decision.request_stop_disarm,
        "stop_disarm_request_id": decision.stop_disarm_request_id,
        "request_notify": decision.request_notify,
        "notify_request_id": decision.notify_request_id,
        "status_sample_id": None if status is None else status.sample_id,
        "status_supervisor_info": (
            None if status is None else status.supervisor_info
        ),
        "status_armed": None if status is None else status.armed,
        "hold_reference_report_id": (
            None if hold_reference is None else hold_reference.report_id
        ),
        "queue_sample_id": None if queue is None else queue.sample_id,
        "queue_depth": None if queue is None else queue.queue_depth,
        "outstanding_count": (
            None if queue is None else queue.outstanding_count
        ),
        "motor_sample_id": None if motor is None else motor.local_sequence,
        "motor_actual_all_zero": (
            None if motor is None else motor.actual_outputs_all_zero
        ),
        "motor_requested_all_zero_diagnostic": (
            None if motor is None else motor.requested_outputs_all_zero
        ),
        "motor_zero_report_passed": (
            None if motor_zero_report is None else motor_zero_report.passed
        ),
        "motor_zero_report_reason": (
            None if motor_zero_report is None else motor_zero_report.reason
        ),
        "arm_result_request_id": (
            None if arm_result is None else arm_result.request_id
        ),
        "stop_result_request_id": (
            None if stop_result is None else stop_result.request_id
        ),
        "stop_marker_request_id": (
            None if stop_request_marker is None else stop_request_marker.request_id
        ),
        "stop_marker_motor_sequence": (
            None
            if stop_request_marker is None
            else stop_request_marker.motor_local_sequence_at_request
        ),
        "notify_result_request_id": (
            None if notify_result is None else notify_result.request_id
        ),
        "finished": decision.finished,
        "operator_intervention": decision.operator_intervention,
        "reason": decision.reason,
    }


def _action_row(
    action_sequence: int,
    now: float,
    robot_name: str,
    decision: PropsOffDecision,
) -> dict[str, Any]:
    selected = [
        ("ARM", decision.request_arm, decision.arm_request_id),
        ("PUBLISH_FULL_STATE", decision.publish_full_state, None),
        (
            "ATOMIC_STOP_DISARM",
            decision.request_stop_disarm,
            decision.stop_disarm_request_id,
        ),
        ("NOTIFY_SETPOINTS_STOP", decision.request_notify, decision.notify_request_id),
    ]
    active = [(name, request_id) for name, enabled, request_id in selected if enabled]
    if len(active) != 1:
        raise ValueError("action row requires exactly one adapter action")
    action_name, request_id = active[0]
    command = decision.command
    if decision.publish_full_state and command is None:
        raise ValueError("FullState action requires a command")

    def vector_value(values: Optional[Sequence[float]], index: int) -> Any:
        return None if values is None else values[index]

    return {
        "action_sequence": action_sequence,
        "action": action_name,
        "request_id": request_id,
        "stream_sequence": decision.stream_sequence,
        "now_s": now,
        "robot_name": robot_name,
        "phase": decision.phase.value,
        "position_x": vector_value(None if command is None else command.position, 0),
        "position_y": vector_value(None if command is None else command.position, 1),
        "position_z": vector_value(None if command is None else command.position, 2),
        "orientation_qx": vector_value(
            None if command is None else command.orientation_xyzw, 0
        ),
        "orientation_qy": vector_value(
            None if command is None else command.orientation_xyzw, 1
        ),
        "orientation_qz": vector_value(
            None if command is None else command.orientation_xyzw, 2
        ),
        "orientation_qw": vector_value(
            None if command is None else command.orientation_xyzw, 3
        ),
        "velocity_x": vector_value(None if command is None else command.velocity, 0),
        "velocity_y": vector_value(None if command is None else command.velocity, 1),
        "velocity_z": vector_value(None if command is None else command.velocity, 2),
        "angular_velocity_x": vector_value(
            None if command is None else command.angular_velocity, 0
        ),
        "angular_velocity_y": vector_value(
            None if command is None else command.angular_velocity, 1
        ),
        "angular_velocity_z": vector_value(
            None if command is None else command.angular_velocity, 2
        ),
        "acceleration_x": vector_value(
            None if command is None else command.acceleration, 0
        ),
        "acceleration_y": vector_value(
            None if command is None else command.acceleration, 1
        ),
        "acceleration_z": vector_value(
            None if command is None else command.acceleration, 2
        ),
    }


def simulate_nominal_props_off(
    config: PropsOffHarnessConfig,
    *,
    run_id: str = "dry-run",
) -> tuple[list[dict[str, Any]], list[dict[str, Any]], dict[str, Any]]:
    """Exercise the exact nominal ordering with synthetic, distinct evidence."""

    controller = PropsOffHarnessController(config, start_time_s=0.0, run_id=run_id)
    dt = config.stream_period_s
    events: list[dict[str, Any]] = []
    actions: list[dict[str, Any]] = []
    phase_order: list[str] = []
    pending_arm: Optional[ArmServiceResult] = None
    pending_stop: Optional[AtomicDisarmResult] = None
    pending_stop_marker: Optional[StopRequestMarker] = None
    pending_notify: Optional[NotifyResult] = None
    armed = False
    stop_seen = False
    motor_marker: Optional[MotorEvidenceMarker] = None
    motor_contract = {
        "robot_name": config.robot_name,
        "topic": f"/{config.robot_name}/motor_outputs",
        "required_value_count": 8,
        "zero_abs_tolerance": 0.0,
        "post_request_guard_s": 0.20,
        "max_inter_sample_s": 0.25,
        "max_sample_age_s": config.max_motor_age_s,
        "zero_confirmation_samples": 5,
    }
    motor_collector = MotorEvidenceCollector(motor_contract)
    motor_period_cycles = max(1, int(round(0.10 / dt)))
    action_counts = {"arm": 0, "full_state": 0, "stop_disarm": 0, "notify": 0}

    for cycle in range(4 * MAX_STREAM_COMMANDS + 40):
        now = cycle * dt
        status = StatusSample(
            sample_id=f"dry-status-{cycle}",
            timestamp_s=now,
            supervisor_info=(
                SUPERVISOR_INFO_CAN_BE_ARMED
                | (SUPERVISOR_INFO_IS_ARMED if armed else 0)
            ),
            valid=True,
        )
        hold_reference = (
            HoldReferenceEvidence(
                report_id="dry-hold-reference",
                robot_name=config.robot_name,
                latest_timestamp_s=now,
                position=(0.25, -0.15, 0.08),
                orientation_xyzw=(0.0, 0.0, 0.0, 1.0),
                # The dry-run report represents an already collected stable
                # window.  Match the active policy instead of assuming the
                # core's minimum, otherwise the real Stage 2B policy (20
                # samples) correctly rejects its own nominal fixture.
                distinct_sample_count=config.hold_reference_min_samples,
                max_position_deviation_m=0.0,
                max_yaw_deviation_rad=0.0,
                valid=True,
            )
            if cycle == 0 else None
        )
        queue = QueueDrainObservation(
            sample_id=f"dry-queue-{cycle}",
            robot_name=config.robot_name,
            timestamp_s=now,
            queue_depth=0,
            outstanding_count=0,
            valid=True,
        )
        motor: Optional[MotorLogSample] = None
        if cycle % motor_period_cycles == 0:
            actual = (0.0,) * 4 if not armed or stop_seen else (100.0,) * 4
            # Requested outputs intentionally remain nonzero after disarm.  They
            # are diagnostic-only in the audited firmware contract.
            requested = (0.0,) * 4 if not armed else (100.0,) * 4
            motor = motor_collector.append_values(
                firmware_timestamp_ms=int(round(now * 1000.0)),
                values=actual + requested,
                receive_ros_sec=now,
                receive_monotonic_sec=now,
            )
        arm_result = pending_arm
        stop_result = pending_stop
        stop_request_marker = pending_stop_marker
        notify_result = pending_notify
        motor_zero_report = (
            None
            if motor_marker is None
            else motor_collector.zero_report(
                motor_marker, now_monotonic_sec=now
            )
        )
        pending_arm = None
        pending_stop = None
        pending_stop_marker = None
        pending_notify = None
        decision = controller.step(
            now_s=now,
            status=status,
            motor=motor,
            hold_reference=hold_reference,
            queue=queue,
            stop_request_marker=stop_request_marker,
            motor_zero_report=motor_zero_report,
            arm_result=arm_result,
            stop_disarm_result=stop_result,
            notify_result=notify_result,
        )
        if not phase_order or phase_order[-1] != decision.phase.value:
            phase_order.append(decision.phase.value)
        events.append(
            _event_row(
                cycle,
                now,
                decision,
                status=status,
                motor=motor,
                hold_reference=hold_reference,
                queue=queue,
                stop_request_marker=stop_request_marker,
                motor_zero_report=motor_zero_report,
                arm_result=arm_result,
                stop_result=stop_result,
                notify_result=notify_result,
            )
        )
        if any(
            (
                decision.request_arm,
                decision.publish_full_state,
                decision.request_stop_disarm,
                decision.request_notify,
            )
        ):
            actions.append(
                _action_row(len(actions), now, config.robot_name, decision)
            )
        if decision.request_arm:
            action_counts["arm"] += 1
            armed = True
            pending_arm = ArmServiceResult(
                decision.arm_request_id,
                now + dt,
                True,
                True,
            )
        if decision.publish_full_state:
            if stop_seen:
                raise AssertionError("dry-run produced FullState after stop request")
            action_counts["full_state"] += 1
        if decision.request_stop_disarm:
            action_counts["stop_disarm"] += 1
            stop_seen = True
            armed = False
            pending_stop = AtomicDisarmResult(
                request_id=decision.stop_disarm_request_id,
                timestamp_s=now + dt,
                accepted=True,
                firmware_response_received=True,
                low_level_quiesced=True,
                stop_link_acked=True,
                cancelled_queued_low_level_packets=2,
                outgoing_queue_depth=0,
                outgoing_outstanding_count=0,
                message="dry-run exact stop ACK fixture",
            )
            motor_marker = motor_collector.mark_request(now)
            pending_stop_marker = StopRequestMarker(
                request_id=decision.stop_disarm_request_id,
                request_monotonic_s=now,
                motor_local_sequence_at_request=(
                    motor_marker.local_sequence_at_request
                ),
            )
        if decision.request_notify:
            action_counts["notify"] += 1
            pending_notify = NotifyResult(
                request_id=decision.notify_request_id,
                timestamp_s=now + dt,
                accepted=True,
                link_acked=True,
                message="dry-run exact notify ACK fixture",
            )
        if decision.phase in TERMINAL_PHASES:
            break
    else:
        raise RuntimeError("nominal props-off simulation did not terminate")

    expected_phases = [
        PropsOffPhase.PRECHECK.value,
        PropsOffPhase.ARM_REQUEST.value,
        PropsOffPhase.FINITE_FULLSTATE.value,
        PropsOffPhase.STOP_DISARM.value,
        PropsOffPhase.GROUND_VERIFY.value,
        PropsOffPhase.PRIORITY_CLEANUP.value,
        PropsOffPhase.POST_NOTIFY_VERIFY.value,
        PropsOffPhase.FINISHED.value,
    ]
    failures = []
    if phase_order != expected_phases:
        failures.append(
            f"phase order mismatch: expected {expected_phases}, got {phase_order}"
        )
    if action_counts != {
        "arm": 1,
        "full_state": config.stream_sample_count,
        "stop_disarm": 1,
        "notify": 1,
    }:
        failures.append(f"action counts were not bounded: {action_counts}")
    if not events or events[-1]["phase"] != PropsOffPhase.FINISHED.value:
        failures.append("exact notify ACK did not produce FINISHED")

    report = {
        "passed": not failures,
        "failures": failures,
        "phase_order": phase_order,
        "action_counts": action_counts,
        "stream_closed": controller.stream_closed,
        "stop_request_count": controller.stop_request_count,
        "final_phase": controller.phase.value,
    }
    return events, actions, report


def _atomic_write_text(path: Path, content: str) -> None:
    temporary = path.with_name(path.name + ".tmp")
    temporary.write_text(content, encoding="utf-8")
    os.replace(temporary, path)


def _write_csv(path: Path, fields: Sequence[str], rows: Sequence[Mapping[str, Any]]) -> None:
    temporary = path.with_name(path.name + ".tmp")
    with temporary.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, extrasaction="raise")
        writer.writeheader()
        writer.writerows(rows)
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary, path)


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def write_dry_run_evidence(
    config: PropsOffHarnessConfig,
    *,
    experiment_id: str,
    trial_id: str,
    output_dir: Optional[Path] = None,
) -> tuple[Path, dict[str, Any]]:
    """Create non-overwriting JSON/CSV evidence for the nominal simulation."""

    for name, value in (("experiment_id", experiment_id), ("trial_id", trial_id)):
        if not isinstance(value, str) or not value.strip():
            raise ValueError(f"{name} must be a non-empty string")
    if output_dir is None:
        destination = Path(tempfile.mkdtemp(prefix="stage2b_props_off_dry_run_"))
    else:
        destination = output_dir.expanduser().resolve()
        destination.mkdir(parents=True, exist_ok=False)

    run_id = f"{experiment_id}/{trial_id}/{config.robot_name}"
    events, actions, simulation = simulate_nominal_props_off(
        config, run_id=run_id
    )
    events_path = destination / "props_off_events.csv"
    actions_path = destination / "props_off_actions.csv"
    _write_csv(events_path, EVENT_FIELDS, events)
    _write_csv(actions_path, ACTION_FIELDS, actions)

    summary: dict[str, Any] = {
        "schema_version": 1,
        "mode": "dry_run",
        "experiment_id": experiment_id,
        "trial_id": trial_id,
        "robot_name": config.robot_name,
        "hardware_io_performed": False,
        "ros_initialized": False,
        "radio_connected": False,
        "arm_service_called": False,
        "full_state_published": False,
        "stop_disarm_service_called": False,
        "notify_service_called": False,
        "runtime_executor_implemented": RUNTIME_EXECUTOR_IMPLEMENTED,
        "execute_enabled": False,
        "execution_release_gates": list(EXECUTION_RELEASE_GATES),
        "ready_for_props_off_hardware": False,
        "config": dataclasses.asdict(config),
        "simulation": simulation,
        "evidence_files": {
            "events_csv": events_path.name,
            "actions_csv": actions_path.name,
        },
    }
    summary_path = destination / "props_off_summary.json"
    _atomic_write_text(
        summary_path,
        json.dumps(summary, ensure_ascii=False, indent=2) + "\n",
    )
    checksum_paths = (events_path, actions_path, summary_path)
    checksums = "".join(
        f"{_sha256(path)}  {path.name}\n" for path in checksum_paths
    )
    _atomic_write_text(destination / "SHA256SUMS", checksums)
    return destination, summary


def _parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Stage 2B single-aircraft props-off harness. Defaults to a pure "
            "offline simulation; real execution remains hard-blocked."
        )
    )
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        "--dry-run",
        action="store_true",
        help="Run the ROS/radio-free nominal simulation (default).",
    )
    mode.add_argument(
        "--execute",
        action="store_true",
        help="Request hardware execution; currently rejected before any I/O.",
    )
    parser.add_argument("--robot", choices=ROBOT_NAMES, default="nokov1")
    parser.add_argument("--experiment-id", default="stage2b_props_off")
    parser.add_argument("--trial-id", default="dryrun_001")
    parser.add_argument("--output-dir", type=Path, default=None)
    return parser.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = _parse_args(argv)
    if args.execute:
        gates = ", ".join(EXECUTION_RELEASE_GATES)
        raise SystemExit(
            "REAL PROPS-OFF EXECUTION BLOCKED before ROS/radio initialization: "
            "the reviewed runtime adapter is not implemented and the hardware "
            f"release gates are incomplete ({gates})."
        )
    config = PropsOffHarnessConfig(robot_name=args.robot)
    destination, summary = write_dry_run_evidence(
        config,
        experiment_id=args.experiment_id,
        trial_id=args.trial_id,
        output_dir=args.output_dir,
    )
    if not summary["simulation"]["passed"]:
        raise SystemExit(
            f"Props-off dry-run failed; inspect {destination / 'props_off_summary.json'}"
        )
    print(f"Props-off dry-run passed: {destination}")
    print(
        "No ROS node, radio connection, arm, FullState publish, disarm, or notify "
        "operation was performed."
    )
    print("Real props-off hardware execution remains BLOCKED.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
