#!/usr/bin/env python3
"""Reviewed ROS adapter for the Stage 2B single-aircraft props-off check.

Importing this module does not import :mod:`rclpy`, create a ROS node, connect
to a radio, or create a control publisher/client.  ROS-facing imports live in
``RclpyPropsOffRuntime.__init__``.  The state machine, preflight assessment and
runner are kept dependency-injected so their fail-closed ordering can be
tested without hardware.

This tool validates only the finite, propellers-removed hand-off.  It cannot
run B001, take off, land, broadcast a command, inject radio loss, or release
the Stage 2B flight executor.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import os
import sys
import tempfile
import threading
import time
from collections import deque
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Callable, Mapping, Optional, Protocol, Sequence

import yaml


CRAZYFLIE_TRANSPORT_ROOT = Path(__file__).resolve().parents[2]
if str(CRAZYFLIE_TRANSPORT_ROOT) not in sys.path:
    sys.path.insert(0, str(CRAZYFLIE_TRANSPORT_ROOT))

from hover_tests.identification.low_level_landing import (
    AUDITED_SUPERVISOR_KNOWN_MASK,
    NotifyResult,
    StatusSample,
)
from hover_tests.identification.props_off_harness import (
    ArmServiceResult,
    HoldReferenceEvidence,
    PropsOffDecision,
    PropsOffHarnessConfig,
    PropsOffHarnessController,
    PropsOffPhase,
    QueueDrainObservation,
    StopRequestMarker,
    arm_result_from_service_response,
    atomic_disarm_result_from_service_response,
    write_dry_run_evidence,
)
from hover_tests.recording.motor_evidence import (
    MOTOR_LOG_VARIABLES,
    MotorEvidenceMarker,
    MotorLogSample,
    MotorZeroEvidenceReport,
    load_motor_evidence_contract,
)


ROBOT_NAMES = ("nokov1", "nokov2", "nokov3")
CAN_BE_ARMED = 0x0001
IS_ARMED = 0x0002
IS_TUMBLED = 0x0020
IS_LOCKED = 0x0040
IS_CRASHED = 0x0080
BAD_SUPERVISOR_BITS = IS_TUMBLED | IS_LOCKED | IS_CRASHED
PM_STATE_BATTERY = 0

DEFAULT_CONFIG = (
    CRAZYFLIE_TRANSPORT_ROOT / "config" / "cmd_full_state_identification.yaml"
)
LIVE_EVENT_FILE = "props_off_live_events.csv"
LIVE_ACTION_FILE = "props_off_live_actions.csv"
LIVE_SUMMARY_FILE = "props_off_live_summary.json"
LIVE_LOCK_FILE = ".stage2b_props_off_validation.lock"

EXPECTED_TOPIC_TYPES = {
    "poses": "motion_capture_tracking_interfaces/msg/NamedPoseArray",
    "individual_poses": "geometry_msgs/msg/PoseStamped",
    "status": "crazyflie_interfaces/msg/Status",
    "motor_outputs": "crazyflie_interfaces/msg/LogDataGeneric",
    "connection_statistics": (
        "crazyflie_interfaces/msg/ConnectionStatisticsArray"
    ),
    "outgoing_queue_depth": "std_msgs/msg/UInt64",
    "outgoing_outstanding_count": "std_msgs/msg/UInt64",
    "cmd_full_state": "crazyflie_interfaces/msg/FullState",
    "events": "std_msgs/msg/String",
    "commands": "std_msgs/msg/String",
}
EXPECTED_SERVICE_TYPES = {
    "arm": "crazyflie_interfaces/srv/Arm",
    "send_full_state": "crazyflie_interfaces/srv/SendFullState",
    "notify_setpoints_stop": (
        "crazyflie_interfaces/srv/NotifySetpointsStop"
    ),
}
EXPECTED_FIRMWARE_AUDIT_SHA256 = (
    "0766308efccb76a42a197ec407ab632b9f11a26cc63b56b94133c529799afe7a"
)
EXPECTED_FIRMWARE_MANIFEST_SHA256 = (
    "1c1995fab5bdef1905246875bbe74297b5bb83544db978839b42eb518c5728c1"
)
EXPECTED_FIRMWARE_SUMS_SHA256 = (
    "38d594ab68fefcb49e95550cedb002c7e523e549efc94dd56a0665b3a00425d7"
)
EXPECTED_HARDWARE_UIDS = {
    "nokov1": {"cpu.id0": 2359360, "cpu.id1": 875841297, "cpu.id2": 859255350},
    "nokov2": {"cpu.id0": 2555957, "cpu.id1": 875841297, "cpu.id2": 859255350},
    "nokov3": {"cpu.id0": 2293826, "cpu.id1": 875841297, "cpu.id2": 859255350},
}

EVENT_FIELDS = ("monotonic_s", "phase", "event", "details_json")
ACTION_FIELDS = (
    "monotonic_s",
    "phase",
    "action",
    "request_id",
    "stream_sequence",
    "result_json",
)


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _atomic_json(path: Path, value: Mapping[str, Any]) -> None:
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(
        json.dumps(value, ensure_ascii=False, indent=2, default=str),
        encoding="utf-8",
    )
    temporary.replace(path)


def _mapping(value: Any, label: str) -> Mapping[str, Any]:
    if not isinstance(value, Mapping):
        raise ValueError(f"{label} must be a mapping")
    return value


def _exact(value: Any, expected: Any, label: str) -> Any:
    if type(value) is not type(expected) or value != expected:
        raise ValueError(f"{label} must be exactly {expected!r}")
    return value


def _finite(value: Any, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{label} must be finite numeric data")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{label} must be finite numeric data")
    return result


def load_props_off_policy(config: Mapping[str, Any]) -> dict[str, Any]:
    """Load the immutable live-adapter policy and cross-check shared gates."""

    policy = dict(_mapping(config.get("props_off_validation"), "props_off_validation"))
    exact_values = {
        "schema_version": 1,
        "scope": "single_aircraft_props_off_only",
        "runtime_adapter_implemented": True,
        "radio_loss_hardware_injection_enabled": False,
        "max_pose_age_s": 0.20,
        "pose_min_samples": 20,
        "max_pose_inter_sample_s": 0.05,
        "pose_max_position_deviation_m": 0.010,
        "pose_max_yaw_deviation_rad": 0.05235987755982989,
        "max_individual_pose_age_s": 0.25,
        "individual_pose_min_samples": 5,
        "max_raw_onboard_position_error_m": 0.10,
        "preflight_timeout_s": 8.0,
        "max_status_age_s": 1.5,
        "max_motor_age_s": 0.25,
        "max_queue_age_s": 0.25,
        "max_connection_stats_age_s": 1.5,
        "minimum_voltage_v": 3.8,
        "required_pm_state": "battery",
        "min_unicast_ack_rate": 0.80,
        "status_clear_samples": 2,
        "preflight_status_samples": 2,
        "queue_zero_samples": 3,
        "stream_hz": 50.0,
        "stream_sample_count": 10,
        "max_stream_lateness_periods": 2.0,
        "arm_confirmation_timeout_s": 2.5,
        "stop_disarm_timeout_s": 3.0,
        "notify_timeout_s": 1.5,
        "arm_service_timeout_s": 1.0,
        "full_state_service_timeout_s": 0.10,
        "stop_disarm_service_timeout_s": 2.5,
        "notify_service_timeout_s": 1.0,
        "spin_period_s": 0.005,
        "notify_remain_valid_ms": 100,
        "execute_confirmation_phrase": (
            "PROPS REMOVED; AIRFRAME SECURED; ONLY SELECTED AIRCRAFT "
            "POWERED; POWER CUT READY"
        ),
        "motor_stop_confirmation_phrase": (
            "MOTORS VISUALLY AND AUDIBLY STOPPED"
        ),
    }
    for name, expected in exact_values.items():
        _exact(policy.get(name), expected, f"props_off_validation.{name}")

    execute_enabled = policy.get("execute_enabled")
    if type(execute_enabled) is not bool:
        raise ValueError("props_off_validation.execute_enabled must be boolean")
    block_reason = policy.get("execute_block_reason", "")
    if not execute_enabled:
        if not isinstance(block_reason, str) or not block_reason.strip():
            raise ValueError(
                "props_off_validation.execute_block_reason must explain the "
                "hardware block when execute_enabled=false"
            )
        policy["execute_block_reason"] = block_reason.strip()

    safety = _mapping(config.get("safety"), "safety")
    _exact(
        policy["minimum_voltage_v"],
        safety.get("minimum_preflight_voltage_v"),
        "props-off and safety voltage gates",
    )
    _exact(
        policy["queue_zero_samples"],
        safety.get("queue_zero_confirm_samples"),
        "props-off and safety queue sample gates",
    )
    for policy_name, safety_name in (
        ("max_pose_age_s", "max_mocap_age_s"),
        ("max_status_age_s", "max_status_age_s"),
        ("max_queue_age_s", "queue_drain_timeout_s"),
    ):
        if float(policy[policy_name]) > float(safety[safety_name]):
            raise ValueError(
                f"props_off_validation.{policy_name} exceeds safety.{safety_name}"
            )
    _exact(
        config.get("experiment", {}).get("execute_enabled"),
        False,
        "experiment.execute_enabled (B001)",
    )
    motor = _mapping(config.get("motor_evidence"), "motor_evidence")
    _exact(
        policy["max_motor_age_s"],
        motor.get("max_sample_age_s"),
        "props-off and motor max sample ages",
    )

    audit_file = policy.get("firmware_readback_audit_file")
    manifest_file = policy.get("firmware_readback_manifest_file")
    for name, value in (
        ("firmware_readback_audit_file", audit_file),
        ("firmware_readback_manifest_file", manifest_file),
    ):
        if not isinstance(value, str) or not value.strip():
            raise ValueError(f"props_off_validation.{name} must be a path")
    _exact(
        policy.get("firmware_readback_audit_sha256"),
        EXPECTED_FIRMWARE_AUDIT_SHA256,
        "props_off_validation.firmware_readback_audit_sha256",
    )
    _exact(
        policy.get("firmware_readback_manifest_sha256"),
        EXPECTED_FIRMWARE_MANIFEST_SHA256,
        "props_off_validation.firmware_readback_manifest_sha256",
    )
    return policy


def harness_config_from_policy(
    policy: Mapping[str, Any], robot_name: str
) -> PropsOffHarnessConfig:
    return PropsOffHarnessConfig(
        robot_name=robot_name,
        stream_hz=float(policy["stream_hz"]),
        stream_sample_count=int(policy["stream_sample_count"]),
        max_stream_lateness_periods=float(
            policy["max_stream_lateness_periods"]
        ),
        preflight_timeout_s=float(policy["preflight_timeout_s"]),
        arm_confirmation_timeout_s=float(
            policy["arm_confirmation_timeout_s"]
        ),
        stop_disarm_timeout_s=float(policy["stop_disarm_timeout_s"]),
        notify_timeout_s=float(policy["notify_timeout_s"]),
        max_status_age_s=float(policy["max_status_age_s"]),
        max_motor_age_s=float(policy["max_motor_age_s"]),
        max_queue_age_s=float(policy["max_queue_age_s"]),
        max_hold_reference_age_s=float(policy["max_pose_age_s"]),
        hold_reference_min_samples=int(policy["pose_min_samples"]),
        hold_reference_max_position_deviation_m=float(
            policy["pose_max_position_deviation_m"]
        ),
        hold_reference_max_yaw_deviation_rad=float(
            policy["pose_max_yaw_deviation_rad"]
        ),
        status_clear_samples=int(policy["status_clear_samples"]),
        preflight_status_samples=int(policy["preflight_status_samples"]),
        queue_zero_samples=int(policy["queue_zero_samples"]),
    )


def _resolve_config_relative(value: str) -> Path:
    path = Path(value).expanduser()
    if not path.is_absolute():
        path = CRAZYFLIE_TRANSPORT_ROOT.parent / path
    return path.resolve()


def validate_firmware_readback_evidence(
    config: Mapping[str, Any], robot_name: str
) -> dict[str, Any]:
    """Verify the archived direct readback and selected raw artifact.

    This anchors a historical readback to the configured URI.  It deliberately
    does not claim that the currently powered physical airframe was not swapped.
    """

    if robot_name not in ROBOT_NAMES:
        raise ValueError(f"unknown robot {robot_name!r}")
    policy = load_props_off_policy(config)
    audit_path = _resolve_config_relative(policy["firmware_readback_audit_file"])
    manifest_path = _resolve_config_relative(
        policy["firmware_readback_manifest_file"]
    )
    failures: list[str] = []
    if not audit_path.is_file():
        failures.append(f"firmware audit missing: {audit_path}")
        return {"passed": False, "failures": failures}
    if _sha256(audit_path) != EXPECTED_FIRMWARE_AUDIT_SHA256:
        failures.append("firmware audit SHA256 mismatch")
    if not manifest_path.is_file():
        failures.append(f"firmware manifest missing: {manifest_path}")
        return {"passed": False, "failures": failures}
    if _sha256(manifest_path) != EXPECTED_FIRMWARE_MANIFEST_SHA256:
        failures.append("firmware manifest SHA256 mismatch")

    try:
        audit = _mapping(
            json.loads(audit_path.read_text(encoding="utf-8")),
            "firmware audit",
        )
        robot = _mapping(
            _mapping(audit.get("robots"), "firmware audit robots").get(
                robot_name
            ),
            f"firmware audit {robot_name}",
        )
        identity = _mapping(
            audit.get("firmware_identity"), "firmware identity"
        )
        authoritative = audit.get("authoritative_artifacts")
        if not isinstance(authoritative, list):
            raise ValueError("authoritative_artifacts must be a list")
        expected_uri = config["robots"][robot_name]["uri"]
        if robot.get("uri") != expected_uri:
            failures.append("firmware audit selected URI mismatch")
        controller = _mapping(
            robot.get("stabilizer.controller"), "stabilizer.controller"
        )
        modified = _mapping(robot.get("firmware.modified"), "firmware.modified")
        hardware_uid = _mapping(robot.get("hardware_uid"), "hardware_uid")
        if controller.get("value") != 1:
            failures.append("firmware audit controller is not PID=1")
        if modified.get("value") != 0:
            failures.append("firmware audit reports modified firmware")
        if dict(hardware_uid) != EXPECTED_HARDWARE_UIDS[robot_name]:
            failures.append("firmware audit hardware UID mapping mismatch")
        if identity.get("combined_revision") != "6532d3876741":
            failures.append("firmware audit revision mismatch")
        if identity.get("official_tag") != "2025.09.1":
            failures.append("firmware audit official tag mismatch")
        if identity.get("crtp_protocol_version_from_exact_source") != 10:
            failures.append("firmware audit protocol is not 10")
        if identity.get("modified") is not False:
            failures.append("firmware identity modified flag is not false")

        raw_name = robot.get("raw_file")
        raw_path = audit_path.parent / str(raw_name)
        sums_path = audit_path.parent / "SHA256SUMS"
        if "SHA256SUMS" not in authoritative or str(raw_name) not in authoritative:
            failures.append(
                "firmware audit authoritative artifacts omit SHA256SUMS or selected raw"
            )
        if not sums_path.is_file():
            failures.append("firmware SHA256SUMS is missing")
            sums_text = ""
        else:
            sums_sha = _sha256(sums_path)
            if sums_sha != EXPECTED_FIRMWARE_SUMS_SHA256:
                failures.append("firmware SHA256SUMS hash mismatch")
            sums_text = sums_path.read_text(encoding="utf-8")
            manifest_text = manifest_path.read_text(encoding="utf-8")
            if (
                f"{EXPECTED_FIRMWARE_SUMS_SHA256}  SHA256SUMS"
                not in manifest_text
            ):
                failures.append("firmware manifest does not bind SHA256SUMS")
        if not raw_path.is_file():
            failures.append("selected firmware raw readback is missing")
        else:
            if raw_path.stat().st_size != robot.get("raw_file_size_bytes"):
                failures.append("selected raw readback size mismatch")
            raw_sha = _sha256(raw_path)
            if raw_sha != robot.get("raw_file_sha256"):
                failures.append("selected raw readback SHA256 mismatch")
            if f"{raw_sha}  {raw_path.name}" not in sums_text:
                failures.append("SHA256SUMS does not bind selected raw readback")
            manifest_text = manifest_path.read_text(encoding="utf-8")
            if (
                f"{EXPECTED_FIRMWARE_AUDIT_SHA256}  {audit_path.name}"
                not in manifest_text
            ):
                failures.append(
                    "firmware manifest does not bind the approved audit"
                )
    except (KeyError, TypeError, ValueError, json.JSONDecodeError) as exc:
        failures.append(f"malformed firmware audit: {exc}")

    return {
        "passed": not failures,
        "failures": failures,
        "audit_path": str(audit_path),
        "audit_sha256": _sha256(audit_path),
        "manifest_path": str(manifest_path),
        "manifest_sha256": _sha256(manifest_path),
        "selected_robot": robot_name,
        "association_limitation": (
            "historical direct readback is associated by configured URI; "
            "current physical-airframe identity still depends on operator inventory"
        ),
    }


@dataclass(frozen=True)
class PoseObservation:
    sample_id: int
    robot_name: str
    receive_monotonic_s: float
    position: tuple[float, float, float]
    orientation_xyzw: tuple[float, float, float, float]


@dataclass(frozen=True)
class StatusObservation:
    sample_id: int
    receive_monotonic_s: float
    supervisor_info: int
    battery_voltage: float
    pm_state: int
    rssi: int
    num_rx_broadcast: int
    num_tx_broadcast: int
    num_rx_unicast: int
    num_tx_unicast: int
    latency_unicast: int


@dataclass(frozen=True)
class IndividualPoseObservation:
    sample_id: int
    receive_monotonic_s: float
    position: tuple[float, float, float]
    orientation_xyzw: tuple[float, float, float, float]


@dataclass(frozen=True)
class ConnectionObservation:
    sample_id: int
    receive_monotonic_s: float
    uris: tuple[str, ...]
    sent_count: int
    ack_count: int
    receive_count: int
    enqueued_count: int

    @property
    def ack_rate(self) -> float:
        return self.ack_count / self.sent_count if self.sent_count else 0.0


@dataclass(frozen=True)
class PreflightInputs:
    graph: Mapping[str, Any]
    topic_types: Mapping[str, Sequence[str]]
    service_types: Mapping[str, Sequence[str]]
    node_identities: Sequence[str]
    service_providers: Mapping[str, Sequence[str]]
    topic_publisher_providers: Mapping[str, Sequence[str]]
    command_subscription_providers: Sequence[str]
    recording_subscription_providers: Mapping[str, Sequence[str]]
    adapter_node_identity: str
    endpoint_inventory_error: str
    publisher_counts: Mapping[str, int]
    poses: Sequence[PoseObservation]
    individual_poses: Sequence[IndividualPoseObservation]
    statuses: Sequence[StatusObservation]
    motors: Sequence[MotorLogSample]
    queues: Sequence[QueueDrainObservation]
    connections: Sequence[ConnectionObservation]
    manifest: Mapping[str, Any]
    manifest_path: Path


@dataclass(frozen=True)
class PreflightReport:
    passed: bool
    failures: tuple[str, ...]
    hold_reference: Optional[HoldReferenceEvidence]
    status: Optional[StatusSample]
    motor: Optional[MotorLogSample]
    queue: Optional[QueueDrainObservation]
    connection: Optional[ConnectionObservation]
    details: Mapping[str, Any]


def _quaternion_yaw(q: Sequence[float]) -> float:
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _wrapped_angle(a: float, b: float) -> float:
    return abs((a - b + math.pi) % (2.0 * math.pi) - math.pi)


def build_hold_reference(
    samples: Sequence[PoseObservation],
    *,
    robot_name: str,
    now_s: float,
    policy: Mapping[str, Any],
) -> HoldReferenceEvidence:
    selected = [sample for sample in samples if sample.robot_name == robot_name]
    count = int(policy["pose_min_samples"])
    if len(selected) < count:
        raise ValueError(f"selected raw /poses has fewer than {count} samples")
    window = selected[-count:]
    ids = [sample.sample_id for sample in window]
    times = [sample.receive_monotonic_s for sample in window]
    if len(set(ids)) != count or any(b <= a for a, b in zip(times, times[1:])):
        raise ValueError("selected raw /poses samples are not distinct and ordered")
    pose_age = now_s - times[-1]
    if not 0.0 <= pose_age <= float(policy["max_pose_age_s"]):
        raise ValueError("selected raw /poses sample is stale")
    if any(
        b - a > float(policy["max_pose_inter_sample_s"])
        for a, b in zip(times, times[1:])
    ):
        raise ValueError("selected raw /poses window contains an excessive gap")
    for sample in window:
        values = (*sample.position, *sample.orientation_xyzw)
        if any(not math.isfinite(float(value)) for value in values):
            raise ValueError("selected raw /poses contains non-finite values")
        norm = math.sqrt(sum(value * value for value in sample.orientation_xyzw))
        if abs(norm - 1.0) > 1e-6:
            raise ValueError("selected raw /poses quaternion is not unit length")

    positions = [sample.position for sample in window]
    max_position = max(
        math.dist(a, b) for index, a in enumerate(positions) for b in positions[index:]
    )
    yaws = [_quaternion_yaw(sample.orientation_xyzw) for sample in window]
    max_yaw = max(
        _wrapped_angle(a, b) for index, a in enumerate(yaws) for b in yaws[index:]
    )
    valid = bool(
        max_position <= float(policy["pose_max_position_deviation_m"])
        and max_yaw <= float(policy["pose_max_yaw_deviation_rad"])
    )
    if not valid:
        raise ValueError("selected raw /poses stability window exceeds its bounds")
    latest = window[-1]
    return HoldReferenceEvidence(
        report_id=f"raw-poses-{window[0].sample_id}-{latest.sample_id}",
        robot_name=robot_name,
        latest_timestamp_s=latest.receive_monotonic_s,
        position=latest.position,
        orientation_xyzw=latest.orientation_xyzw,
        distinct_sample_count=count,
        max_position_deviation_m=max_position,
        max_yaw_deviation_rad=max_yaw,
        valid=True,
    )


def status_sample_from_observation(
    observation: StatusObservation,
    *,
    now_s: float,
    policy: Mapping[str, Any],
    allow_armed: bool,
) -> StatusSample:
    status_age = now_s - observation.receive_monotonic_s
    if not 0.0 <= status_age <= float(policy["max_status_age_s"]):
        raise ValueError("selected Status is stale")
    raw_numeric = (
        observation.battery_voltage,
        observation.rssi,
        observation.num_rx_broadcast,
        observation.num_tx_broadcast,
        observation.num_rx_unicast,
        observation.num_tx_unicast,
        observation.latency_unicast,
    )
    if all(float(value) == 0.0 for value in raw_numeric):
        raise ValueError("selected Status is an all-zero transport placeholder")
    battery = _finite(observation.battery_voltage, "Status battery_voltage")
    if battery < float(policy["minimum_voltage_v"]):
        raise ValueError("selected Status battery is below 3.8 V")
    if observation.pm_state != PM_STATE_BATTERY:
        raise ValueError("selected Status PM state is not battery")
    info = observation.supervisor_info
    if type(info) is not int or not 0 <= info <= 0xFFFF:
        raise ValueError("selected Status supervisor_info is not uint16")
    unknown = info & ~AUDITED_SUPERVISOR_KNOWN_MASK
    if unknown:
        raise ValueError(f"selected Status has unknown bits 0x{unknown:04x}")
    if not allow_armed and not info & CAN_BE_ARMED:
        raise ValueError("selected Status lacks CAN_BE_ARMED")
    if info & BAD_SUPERVISOR_BITS:
        raise ValueError("selected Status is tumbled, locked, or crashed")
    if not allow_armed and info & IS_ARMED:
        raise ValueError("selected Status was already armed")
    return StatusSample(
        sample_id=f"status-{observation.sample_id}",
        timestamp_s=observation.receive_monotonic_s,
        supervisor_info=info,
        valid=True,
    )


def assess_preflight_status_window(
    observations: Sequence[StatusObservation],
    *,
    now_s: float,
    policy: Mapping[str, Any],
) -> tuple[StatusSample, dict[str, Any]]:
    required = int(policy["preflight_status_samples"])
    if len(observations) < required:
        raise ValueError(
            f"preflight lacks {required} distinct disarmed CAN_BE_ARMED Status samples"
        )
    window = list(observations[-required:])
    if (
        len({item.sample_id for item in window}) != required
        or any(
            b.receive_monotonic_s <= a.receive_monotonic_s
            for a, b in zip(window, window[1:])
        )
    ):
        raise ValueError("preflight Status samples are not distinct and ordered")
    converted = [
        status_sample_from_observation(
            item, now_s=now_s, policy=policy, allow_armed=False
        )
        for item in window
    ]
    return converted[-1], {
        "passed": True,
        "sample_ids": [sample.sample_id for sample in converted],
        "battery_voltages": [item.battery_voltage for item in window],
        "pm_states": [item.pm_state for item in window],
    }


def assess_estimator_pose_chain(
    onboard_samples: Sequence[IndividualPoseObservation],
    raw_samples: Sequence[PoseObservation],
    *,
    now_s: float,
    robot_name: str,
    policy: Mapping[str, Any],
) -> dict[str, Any]:
    """Require fresh onboard pose to agree with the selected raw mocap window."""

    required = int(policy["individual_pose_min_samples"])
    if len(onboard_samples) < required:
        raise ValueError(
            f"selected onboard pose has fewer than {required} distinct samples"
        )
    onboard = list(onboard_samples[-required:])
    if (
        len({sample.sample_id for sample in onboard}) != required
        or any(
            b.receive_monotonic_s <= a.receive_monotonic_s
            for a, b in zip(onboard, onboard[1:])
        )
    ):
        raise ValueError("selected onboard pose samples are not distinct and ordered")
    onboard_age = now_s - onboard[-1].receive_monotonic_s
    if not 0.0 <= onboard_age <= float(policy["max_individual_pose_age_s"]):
        raise ValueError("selected onboard pose is stale")
    for sample in onboard:
        values = (*sample.position, *sample.orientation_xyzw)
        if any(not math.isfinite(float(value)) for value in values):
            raise ValueError("selected onboard pose contains non-finite values")
        norm = math.sqrt(sum(value * value for value in sample.orientation_xyzw))
        if abs(norm - 1.0) > 1e-3:
            raise ValueError("selected onboard pose quaternion is not unit length")
    raw_count = int(policy["pose_min_samples"])
    raw = [sample for sample in raw_samples if sample.robot_name == robot_name]
    if len(raw) < raw_count:
        raise ValueError("raw pose window is unavailable for estimator cross-check")
    raw = raw[-raw_count:]

    def median_position(samples: Sequence[Any]) -> tuple[float, float, float]:
        result = []
        for axis in range(3):
            values = sorted(float(sample.position[axis]) for sample in samples)
            middle = len(values) // 2
            result.append(
                values[middle]
                if len(values) % 2
                else 0.5 * (values[middle - 1] + values[middle])
            )
        return tuple(result)  # type: ignore[return-value]

    latest_error = math.dist(onboard[-1].position, raw[-1].position)
    median_error = math.dist(median_position(onboard), median_position(raw))
    maximum = float(policy["max_raw_onboard_position_error_m"])
    if latest_error > maximum or median_error > maximum:
        raise ValueError("onboard estimator pose disagrees with selected raw mocap")
    return {
        "passed": True,
        "onboard_sample_ids": [sample.sample_id for sample in onboard],
        "latest_position_error_m": latest_error,
        "median_position_error_m": median_error,
        "maximum_position_error_m": maximum,
    }


def _firmware_time_newer(current: int, previous: int) -> bool:
    delta = (int(current) - int(previous)) & 0xFFFFFFFF
    return 0 < delta < 0x80000000


def assess_preflight_motor_window(
    samples: Sequence[MotorLogSample],
    *,
    now_s: float,
    contract: Mapping[str, Any],
) -> tuple[MotorLogSample, dict[str, Any]]:
    required = int(contract["zero_confirmation_samples"])
    run: list[MotorLogSample] = []
    for sample in samples:
        exact_actual_zero = bool(
            len(sample.values) == len(MOTOR_LOG_VARIABLES)
            and all(value == 0.0 for value in sample.values[:4])
        )
        if (
            not sample.valid
            or not sample.actual_outputs_all_zero
            or not exact_actual_zero
            or sample.robot_name != contract["robot_name"]
            or sample.topic != contract["topic"]
        ):
            run = []
            continue
        if run and (
            sample.local_sequence <= run[-1].local_sequence
            or sample.receive_monotonic_sec <= run[-1].receive_monotonic_sec
            or sample.receive_monotonic_sec - run[-1].receive_monotonic_sec
            > float(contract["max_inter_sample_s"])
            or not _firmware_time_newer(
                sample.firmware_timestamp_ms, run[-1].firmware_timestamp_ms
            )
        ):
            run = []
        run.append(sample)
    if len(run) < required:
        raise ValueError("preflight lacks five consecutive actual motor-zero samples")
    latest = run[-1]
    age = now_s - latest.receive_monotonic_sec
    if not 0.0 <= age <= float(contract["max_sample_age_s"]):
        raise ValueError("preflight motor-zero window is stale")
    return latest, {
        "passed": True,
        "required_samples": required,
        "confirmed_sequences": [sample.local_sequence for sample in run[-required:]],
        "latest_age_s": age,
        "requested_values_semantics": "diagnostic_only_may_be_stale",
    }


def assess_queue_zero_window(
    samples: Sequence[QueueDrainObservation],
    *,
    now_s: float,
    robot_name: str,
    policy: Mapping[str, Any],
) -> tuple[QueueDrainObservation, dict[str, Any]]:
    required = int(policy["queue_zero_samples"])
    run: list[QueueDrainObservation] = []
    for sample in samples:
        if (
            sample.robot_name != robot_name
            or not sample.valid
            or sample.queue_depth != 0
            or sample.outstanding_count != 0
        ):
            run = []
            continue
        if run and (
            sample.sample_id == run[-1].sample_id
            or sample.timestamp_s <= run[-1].timestamp_s
        ):
            run = []
        run.append(sample)
    if len(run) < required or len({item.sample_id for item in run[-required:]}) != required:
        raise ValueError("preflight lacks three distinct queue/outstanding zeros")
    latest = run[-1]
    age = now_s - latest.timestamp_s
    if not 0.0 <= age <= float(policy["max_queue_age_s"]):
        raise ValueError("preflight queue/outstanding evidence is stale")
    return latest, {
        "passed": True,
        "confirmed_sample_ids": [str(item.sample_id) for item in run[-required:]],
        "latest_age_s": age,
    }


def assess_connection(
    samples: Sequence[ConnectionObservation],
    *,
    now_s: float,
    expected_uri: str,
    policy: Mapping[str, Any],
) -> ConnectionObservation:
    if not samples:
        raise ValueError("selected connection statistics are missing")
    latest = samples[-1]
    connection_age = now_s - latest.receive_monotonic_s
    if not 0.0 <= connection_age <= float(policy["max_connection_stats_age_s"]):
        raise ValueError("selected connection statistics are stale")
    if latest.uris != (expected_uri,):
        raise ValueError("connection statistics do not contain exactly selected URI")
    if (
        latest.sent_count <= 0
        or latest.ack_count <= 0
        or latest.ack_count > latest.sent_count
    ):
        raise ValueError("connection statistics counters are invalid")
    if latest.ack_rate < float(policy["min_unicast_ack_rate"]):
        raise ValueError(
            "selected unicast ACK rate is below configured threshold "
            f"{float(policy['min_unicast_ack_rate']):.2f}"
        )
    return latest


def required_topic_types_for_robot(
    config: Mapping[str, Any], robot_name: str
) -> dict[str, str]:
    """Return the exact message type for every selected required bag topic."""

    from hover_tests.recording.record_cmd_full_state_identification_bag import (
        required_topics_for_robot,
    )

    if robot_name not in ROBOT_NAMES:
        raise ValueError(f"unknown robot {robot_name!r}")
    topics = _mapping(config.get("topics"), "topics")
    result = {
        str(topics["poses"]): EXPECTED_TOPIC_TYPES["poses"],
        str(topics["events"]): EXPECTED_TOPIC_TYPES["events"],
        str(topics["commands"]): EXPECTED_TOPIC_TYPES["commands"],
    }
    for key in (
        "individual_poses",
        "status",
        "motor_outputs",
        "connection_statistics",
        "outgoing_queue_depth",
        "outgoing_outstanding_count",
        "cmd_full_state",
    ):
        result[str(topics[key][robot_name])] = EXPECTED_TOPIC_TYPES[key]
    required = required_topics_for_robot(config, robot_name)
    if set(result) != set(required):
        raise ValueError("topic type contract does not match required rosbag topics")
    return result


def _canonical_node_identity(node_name: Any, node_namespace: Any) -> str:
    """Return one unambiguous absolute ROS node identity."""

    name = str(node_name).strip().strip("/")
    namespace = str(node_namespace).strip()
    if not name:
        return "<invalid-node>"
    components = [part for part in namespace.split("/") if part]
    components.append(name)
    return "/" + "/".join(components)


def assess_endpoint_ownership(
    *,
    config: Mapping[str, Any],
    robot_name: str,
    node_identities: Sequence[str],
    service_providers: Mapping[str, Sequence[str]],
    topic_publisher_providers: Mapping[str, Sequence[str]],
    command_subscription_providers: Sequence[str],
    recording_subscription_providers: Mapping[str, Sequence[str]],
    adapter_node_identity: str,
    inventory_error: str = "",
    require_command_rosbag_subscription: bool = False,
) -> dict[str, Any]:
    """Prove that one audited server owns every selected control endpoint.

    ROS name/type inventories collapse providers.  This stricter inventory
    keeps endpoint identities (including duplicates), so a stale second
    server cannot receive FullState while a different server answers Arm.
    """

    if robot_name not in ROBOT_NAMES:
        raise ValueError(f"unknown robot {robot_name!r}")
    failures: list[str] = []
    server = "/crazyflie_server"
    expected_adapter = f"/stage2b_props_off_{robot_name}"
    nodes = tuple(str(value) for value in node_identities)
    if inventory_error:
        failures.append(f"endpoint graph inventory failed: {inventory_error}")
    if nodes.count(server) != 1:
        failures.append("ROS graph must contain exactly one /crazyflie_server node")
    if adapter_node_identity != expected_adapter:
        failures.append("props-off adapter node identity does not match selected robot")
    if nodes.count(expected_adapter) != 1:
        failures.append("ROS graph must contain exactly one selected props-off adapter")

    expected_services = (
        f"/{robot_name}/arm",
        f"/{robot_name}/send_full_state",
        f"/{robot_name}/notify_setpoints_stop",
    )
    if set(service_providers) != set(expected_services):
        failures.append("selected service-provider inventory is incomplete or excessive")
    for service in expected_services:
        providers = tuple(str(value) for value in service_providers.get(service, ()))
        if providers != (server,):
            failures.append(f"{service} must be provided exactly once by {server}")

    topics = _mapping(config.get("topics"), "topics")
    poses_topic = str(topics["poses"])
    server_topics = tuple(
        str(topics[key][robot_name])
        for key in (
            "individual_poses",
            "status",
            "motor_outputs",
            "connection_statistics",
            "outgoing_queue_depth",
            "outgoing_outstanding_count",
        )
    )
    adapter_topics = (str(topics["events"]), str(topics["commands"]))
    expected_publisher_topics = {poses_topic, *server_topics, *adapter_topics}
    if set(topic_publisher_providers) != expected_publisher_topics:
        failures.append("source-topic publisher inventory is incomplete or excessive")
    pose_providers = tuple(
        str(value) for value in topic_publisher_providers.get(poses_topic, ())
    )
    if len(pose_providers) != 1:
        failures.append(f"{poses_topic} must have exactly one mocap publisher")
    for topic in server_topics:
        providers = tuple(
            str(value) for value in topic_publisher_providers.get(topic, ())
        )
        if providers != (server,):
            failures.append(f"{topic} must be published exactly once by {server}")
    for topic in adapter_topics:
        providers = tuple(
            str(value) for value in topic_publisher_providers.get(topic, ())
        )
        if providers != (expected_adapter,):
            failures.append(
                f"{topic} must be published exactly once by {expected_adapter}"
            )

    command_topic = str(topics["cmd_full_state"][robot_name])
    command_subscribers = tuple(str(value) for value in command_subscription_providers)
    permitted = {server, expected_adapter, "/rosbag2_recorder"}
    rosbag_subscriber_count = command_subscribers.count("/rosbag2_recorder")
    if (
        command_subscribers.count(server) != 1
        or command_subscribers.count(expected_adapter) != 1
        or rosbag_subscriber_count not in (0, 1)
        or (require_command_rosbag_subscription and rosbag_subscriber_count != 1)
        or any(value not in permitted for value in command_subscribers)
        or len(command_subscribers) != 2 + rosbag_subscriber_count
    ):
        failures.append(
            f"{command_topic} must have exactly the audited server and adapter "
            "recorder subscribers; rosbag2 is additionally mandatory once the "
            "bounded command publisher exists"
        )

    expected_recording_topics = {str(topics["events"]), str(topics["commands"])}
    if set(recording_subscription_providers) != expected_recording_topics:
        failures.append("events/commands subscription inventory is incomplete")
    for topic in expected_recording_topics:
        providers = tuple(
            str(value)
            for value in recording_subscription_providers.get(topic, ())
        )
        if providers != ("/rosbag2_recorder",):
            failures.append(
                f"{topic} must be subscribed exactly once by /rosbag2_recorder"
            )

    return {
        "passed": not failures,
        "failures": failures,
        "server_identity": server,
        "adapter_identity": expected_adapter,
        "node_identities": list(nodes),
        "service_providers": {
            key: list(value) for key, value in service_providers.items()
        },
        "topic_publisher_providers": {
            key: list(value) for key, value in topic_publisher_providers.items()
        },
        "command_subscription_providers": list(command_subscribers),
        "command_rosbag_subscription_required": bool(
            require_command_rosbag_subscription
        ),
        "recording_subscription_providers": {
            key: list(value)
            for key, value in recording_subscription_providers.items()
        },
    }


def validate_props_off_recording_manifest(
    manifest: Mapping[str, Any],
    *,
    manifest_path: Path,
    config: Mapping[str, Any],
    config_path: Path,
    robot_name: str,
    experiment_id: str,
    trial_id: str,
    motor_contract: Mapping[str, Any],
    check_process: bool = True,
) -> dict[str, Any]:
    """Extend the common recorder handshake with identity/config binding."""

    from hover_tests.identification.cmd_full_state_identification import (
        validate_recording_manifest,
    )
    from hover_tests.recording.record_cmd_full_state_identification_bag import (
        required_topics_for_robot,
    )

    failures: list[str] = []
    common = validate_recording_manifest(
        manifest,
        experiment_id=experiment_id,
        trial_id=trial_id,
        required_topics=required_topics_for_robot(config, robot_name),
        check_process=check_process,
    )
    failures.extend(str(value) for value in common["failures"])
    if manifest.get("robot_name") != robot_name:
        failures.append("rosbag selected robot mismatch")

    props_path = Path(str(motor_contract["props_off_config_path"]))
    props = manifest.get("props_off_crazyflies_config")
    if not isinstance(props, Mapping):
        failures.append("rosbag props-off config evidence is missing")
    else:
        if props.get("robot_name") != robot_name:
            failures.append("rosbag props-off config robot mismatch")
        if props.get("source_path") != str(props_path):
            failures.append("rosbag props-off config source mismatch")
        if props.get("sha256") != _sha256(props_path):
            failures.append("rosbag props-off config SHA256 mismatch")

    manifest_motor = manifest.get("motor_evidence_contract")
    if manifest_motor != dict(motor_contract):
        failures.append("rosbag motor evidence contract mismatch")

    snapshot = manifest_path.resolve().parent / config_path.name
    if not snapshot.is_file():
        failures.append("rosbag Stage 2B config snapshot is missing")
    elif _sha256(snapshot) != _sha256(config_path.resolve()):
        failures.append("rosbag Stage 2B config snapshot differs from live config")
    return {
        "passed": not failures,
        "failures": failures,
        "common": common,
        "manifest_path": str(manifest_path.resolve()),
        "config_snapshot": str(snapshot),
    }


def evaluate_live_preflight(
    *,
    config: Mapping[str, Any],
    config_path: Path,
    policy: Mapping[str, Any],
    robot_name: str,
    experiment_id: str,
    trial_id: str,
    motor_contract: Mapping[str, Any],
    inputs: PreflightInputs,
    now_s: float,
    firmware_report: Mapping[str, Any],
    check_process: bool = True,
    graph_ready_fn: Optional[Callable[[Mapping[str, Any]], bool]] = None,
    expected_selected_command_publishers: int = 0,
) -> PreflightReport:
    """Evaluate every read-only gate; collect all currently visible failures."""

    failures: list[str] = []
    details: dict[str, Any] = {
        "firmware_readback": dict(firmware_report),
    }
    hold: Optional[HoldReferenceEvidence] = None
    status: Optional[StatusSample] = None
    motor: Optional[MotorLogSample] = None
    queue: Optional[QueueDrainObservation] = None
    connection: Optional[ConnectionObservation] = None

    if graph_ready_fn is None:
        from hover_tests.identification.cmd_full_state_identification import (
            ros_graph_ready,
        )

        graph_ready_fn = ros_graph_ready
    if not graph_ready_fn(inputs.graph):
        failures.append(
            "selected-only URI graph, server overlay, or live firmware readback failed"
        )

    required_types = required_topic_types_for_robot(config, robot_name)
    topic_failures: list[str] = []
    for topic, expected_type in required_types.items():
        actual = tuple(inputs.topic_types.get(topic, ()))
        if actual != (expected_type,):
            topic_failures.append(
                f"{topic} must expose only {expected_type}, got {list(actual)}"
            )
    failures.extend(topic_failures)
    details["topic_types"] = {
        "passed": not topic_failures,
        "required": required_types,
    }

    service_failures: list[str] = []
    for suffix, expected_type in EXPECTED_SERVICE_TYPES.items():
        service = f"/{robot_name}/{suffix}"
        actual = tuple(inputs.service_types.get(service, ()))
        if actual != (expected_type,):
            service_failures.append(
                f"{service} must expose only {expected_type}, got {list(actual)}"
            )
    failures.extend(service_failures)
    details["service_types"] = {"passed": not service_failures}

    endpoint_report = assess_endpoint_ownership(
        config=config,
        robot_name=robot_name,
        node_identities=inputs.node_identities,
        service_providers=inputs.service_providers,
        topic_publisher_providers=inputs.topic_publisher_providers,
        command_subscription_providers=inputs.command_subscription_providers,
        recording_subscription_providers=inputs.recording_subscription_providers,
        adapter_node_identity=inputs.adapter_node_identity,
        inventory_error=inputs.endpoint_inventory_error,
        require_command_rosbag_subscription=(
            int(expected_selected_command_publishers) == 1
        ),
    )
    failures.extend(endpoint_report["failures"])
    details["endpoint_ownership"] = endpoint_report

    selected_command_topic = f"/{robot_name}/cmd_full_state"
    broadcast_command_topic = "/all/cmd_full_state"
    expected_selected = int(expected_selected_command_publishers)
    publisher_failures: list[str] = []
    if inputs.publisher_counts.get(selected_command_topic, 0) != expected_selected:
        publisher_failures.append(
            f"{selected_command_topic} publisher count must be "
            f"{expected_selected}"
        )
    if inputs.publisher_counts.get(broadcast_command_topic, 0) != 0:
        publisher_failures.append(
            f"unexpected publisher exists on {broadcast_command_topic}"
        )
    failures.extend(publisher_failures)
    details["publisher_gate"] = {
        "passed": not publisher_failures,
        "counts": {
            selected_command_topic: inputs.publisher_counts.get(
                selected_command_topic, 0
            ),
            broadcast_command_topic: inputs.publisher_counts.get(
                broadcast_command_topic, 0
            ),
        },
        "expected_selected_command_publishers": expected_selected,
    }

    manifest_report = validate_props_off_recording_manifest(
        inputs.manifest,
        manifest_path=inputs.manifest_path,
        config=config,
        config_path=config_path,
        robot_name=robot_name,
        experiment_id=experiment_id,
        trial_id=trial_id,
        motor_contract=motor_contract,
        check_process=check_process,
    )
    failures.extend(manifest_report["failures"])
    details["rosbag_manifest"] = manifest_report

    if firmware_report.get("passed") is not True:
        failures.extend(
            f"firmware archive: {failure}"
            for failure in firmware_report.get("failures", ["unknown failure"])
        )

    try:
        hold = build_hold_reference(
            inputs.poses,
            robot_name=robot_name,
            now_s=now_s,
            policy=policy,
        )
        details["hold_reference"] = asdict(hold)
    except ValueError as exc:
        failures.append(str(exc))

    try:
        details["estimator_pose_chain"] = assess_estimator_pose_chain(
            inputs.individual_poses,
            inputs.poses,
            now_s=now_s,
            robot_name=robot_name,
            policy=policy,
        )
    except ValueError as exc:
        failures.append(str(exc))

    try:
        status, status_report = assess_preflight_status_window(
            inputs.statuses, now_s=now_s, policy=policy
        )
        details["status"] = {
            **status_report,
            "latest": asdict(status),
        }
    except ValueError as exc:
        failures.append(str(exc))

    try:
        motor, motor_report = assess_preflight_motor_window(
            inputs.motors,
            now_s=now_s,
            contract=motor_contract,
        )
        details["motor_zero"] = motor_report
    except ValueError as exc:
        failures.append(str(exc))

    try:
        queue, queue_report = assess_queue_zero_window(
            inputs.queues,
            now_s=now_s,
            robot_name=robot_name,
            policy=policy,
        )
        details["queue_zero"] = queue_report
    except ValueError as exc:
        failures.append(str(exc))

    try:
        connection = assess_connection(
            inputs.connections,
            now_s=now_s,
            expected_uri=str(config["robots"][robot_name]["uri"]),
            policy=policy,
        )
        details["connection"] = {
            **asdict(connection),
            "ack_rate": connection.ack_rate,
            "enqueued_count_semantics": "diagnostic_only",
        }
    except ValueError as exc:
        failures.append(str(exc))

    return PreflightReport(
        passed=not failures,
        failures=tuple(failures),
        hold_reference=hold,
        status=status,
        motor=motor,
        queue=queue,
        connection=connection,
        details=details,
    )


class EvidenceJournal:
    """Exclusive, append-only live evidence with an atomic final summary."""

    def __init__(self, output_dir: Path) -> None:
        self.output_dir = output_dir.resolve()
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.event_path = self.output_dir / LIVE_EVENT_FILE
        self.action_path = self.output_dir / LIVE_ACTION_FILE
        self.summary_path = self.output_dir / LIVE_SUMMARY_FILE
        conflicts = [
            path
            for path in (self.event_path, self.action_path, self.summary_path)
            if path.exists()
        ]
        if conflicts:
            raise FileExistsError(
                "refusing to overwrite props-off evidence: "
                + ", ".join(path.name for path in conflicts)
            )
        self._event_handle = self.event_path.open("x", newline="", encoding="utf-8")
        self._action_handle = self.action_path.open("x", newline="", encoding="utf-8")
        self._events = csv.DictWriter(self._event_handle, fieldnames=EVENT_FIELDS)
        self._actions = csv.DictWriter(self._action_handle, fieldnames=ACTION_FIELDS)
        self._events.writeheader()
        self._actions.writeheader()
        self._closed = False

    def event(
        self, now_s: float, phase: str, event: str, details: Any = None
    ) -> None:
        self._events.writerow(
            {
                "monotonic_s": now_s,
                "phase": phase,
                "event": event,
                "details_json": json.dumps(
                    details or {}, ensure_ascii=False, separators=(",", ":"), default=str
                ),
            }
        )
        self._event_handle.flush()

    def action(
        self,
        now_s: float,
        phase: str,
        action: str,
        *,
        request_id: str = "",
        stream_sequence: Optional[int] = None,
        result: Any = None,
    ) -> None:
        self._actions.writerow(
            {
                "monotonic_s": now_s,
                "phase": phase,
                "action": action,
                "request_id": request_id,
                "stream_sequence": "" if stream_sequence is None else stream_sequence,
                "result_json": json.dumps(
                    result or {}, ensure_ascii=False, separators=(",", ":"), default=str
                ),
            }
        )
        self._action_handle.flush()

    def finish(self, summary: Mapping[str, Any]) -> None:
        if self._closed:
            return
        _atomic_json(self.summary_path, summary)
        self._event_handle.close()
        self._action_handle.close()
        self._closed = True

    def close_without_summary(self) -> None:
        if not self._closed:
            self._event_handle.close()
            self._action_handle.close()
            self._closed = True


class PropsOffRuntime(Protocol):
    robot_name: str

    @property
    def flight_interfaces_created(self) -> bool: ...

    def now(self) -> float: ...
    def spin_once(self, timeout_s: float) -> None: ...
    def preflight_inputs(
        self,
        graph: Mapping[str, Any],
        manifest: Mapping[str, Any],
        manifest_path: Path,
    ) -> PreflightInputs: ...
    def refresh_graph(self) -> Mapping[str, Any]: ...
    def create_flight_interfaces(self) -> None: ...
    def bind_recording_manifest(self, manifest: Mapping[str, Any]) -> None: ...
    def rosbag_process_gate(self) -> tuple[bool, str]: ...
    def recording_subscription_gate(self) -> tuple[bool, str]: ...
    def control_publisher_gate(self) -> tuple[bool, str]: ...
    def endpoint_ownership_gate(self) -> tuple[bool, str]: ...
    def call_arm(
        self,
        arm: bool,
        timeout_s: float,
        *,
        before_call: Optional[Callable[[], None]] = None,
    ) -> Any: ...
    def call_notify(self, remain_valid_ms: int, timeout_s: float) -> Any: ...
    def publish_full_state(
        self, decision: PropsOffDecision, timeout_s: float
    ) -> Any: ...
    def close_full_state_stream(self) -> None: ...
    def latest_status(self) -> Optional[StatusObservation]: ...
    def latest_motor(self) -> Optional[MotorLogSample]: ...
    def latest_queue(self) -> Optional[QueueDrainObservation]: ...
    def mark_motor_zero_request(self, now_s: float) -> MotorEvidenceMarker: ...
    def motor_zero_report(
        self, marker: MotorEvidenceMarker, now_s: float
    ) -> MotorZeroEvidenceReport: ...
    def record_command_evidence(
        self, hold: HoldReferenceEvidence, duration_s: float
    ) -> None: ...
    def record_event(self, event: str, details: Mapping[str, Any]) -> None: ...
    def close(self) -> None: ...


class RclpyPropsOffRuntime:
    """The only class that imports ROS and owns live ROS entities."""

    def __init__(
        self,
        *,
        config: Mapping[str, Any],
        config_path: Path,
        experiment_id: str,
        trial_id: str,
        robot_name: str,
        output_dir: Path,
    ) -> None:
        # All imports are deliberately inside the constructor.  In particular,
        # --dry-run never reaches this block.
        import rclpy
        from crazyflie_interfaces.msg import (
            ConnectionStatisticsArray,
            Status,
        )
        from geometry_msgs.msg import PoseStamped
        from motion_capture_tracking_interfaces.msg import NamedPoseArray
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import UInt64

        from hover_tests.recording.stage2b_recorder import Stage2BRecorder

        self._rclpy = rclpy
        self.config = config
        self.config_path = config_path
        self.experiment_id = experiment_id
        self.trial_id = trial_id
        self.robot_name = robot_name
        self.output_dir = output_dir.resolve()
        self._owns_context = not rclpy.ok()
        if self._owns_context:
            os.environ.setdefault(
                "ROS_LOG_DIR", tempfile.mkdtemp(prefix="stage2b_props_off_ros_")
            )
            rclpy.init(args=None)
        self.node = rclpy.create_node(f"stage2b_props_off_{robot_name}")
        self._closed = False
        self._full_state_publisher = None
        self._arm_client = None
        self._send_full_state_client = None
        self._notify_client = None
        self._full_state_stream_closed = False
        self._flight_interfaces_created = False
        self._last_publish_mono: Optional[float] = None
        self._command_evidence_recorded = False
        self._recording_manifest: Optional[dict[str, Any]] = None

        self._poses: deque[PoseObservation] = deque(maxlen=500)
        self._individual_poses: deque[IndividualPoseObservation] = deque(maxlen=100)
        self._statuses: deque[StatusObservation] = deque(maxlen=100)
        self._queues: deque[QueueDrainObservation] = deque(maxlen=200)
        self._connections: deque[ConnectionObservation] = deque(maxlen=100)
        self._pose_sequence = 0
        self._individual_pose_sequence = 0
        self._status_sequence = 0
        self._queue_sequence = 0
        self._connection_sequence = 0
        self._depth_source_sequence = 0
        self._outstanding_source_sequence = 0
        self._depth_value: Optional[tuple[int, float, int]] = None
        self._outstanding_value: Optional[tuple[int, float, int]] = None
        self._last_queue_source_pair: Optional[tuple[int, int]] = None

        self.recorder = Stage2BRecorder(
            self.node,
            config,
            config_path,
            experiment_id,
            trial_id,
            robot_name,
            output_dir=self.output_dir,
        )
        topics = config["topics"]
        self._subscriptions = [
            self.node.create_subscription(
                NamedPoseArray,
                topics["poses"],
                self._poses_callback,
                qos_profile_sensor_data,
            ),
            self.node.create_subscription(
                PoseStamped,
                topics["individual_poses"][robot_name],
                self._individual_pose_callback,
                10,
            ),
            self.node.create_subscription(
                Status,
                topics["status"][robot_name],
                self._status_callback,
                10,
            ),
            self.node.create_subscription(
                UInt64,
                topics["outgoing_queue_depth"][robot_name],
                self._depth_callback,
                10,
            ),
            self.node.create_subscription(
                UInt64,
                topics["outgoing_outstanding_count"][robot_name],
                self._outstanding_callback,
                10,
            ),
            self.node.create_subscription(
                ConnectionStatisticsArray,
                topics["connection_statistics"][robot_name],
                self._connection_callback,
                10,
            ),
        ]

    def now(self) -> float:
        return time.monotonic()

    def spin_once(self, timeout_s: float) -> None:
        self._rclpy.spin_once(self.node, timeout_sec=max(0.0, float(timeout_s)))

    def _poses_callback(self, message: Any) -> None:
        now = self.now()
        for named in message.poses:
            if named.name != self.robot_name:
                continue
            self._pose_sequence += 1
            pose = named.pose
            self._poses.append(
                PoseObservation(
                    sample_id=self._pose_sequence,
                    robot_name=self.robot_name,
                    receive_monotonic_s=now,
                    position=(
                        float(pose.position.x),
                        float(pose.position.y),
                        float(pose.position.z),
                    ),
                    orientation_xyzw=(
                        float(pose.orientation.x),
                        float(pose.orientation.y),
                        float(pose.orientation.z),
                        float(pose.orientation.w),
                    ),
                )
            )
            break

    def _individual_pose_callback(self, message: Any) -> None:
        self._individual_pose_sequence += 1
        pose = message.pose
        self._individual_poses.append(
            IndividualPoseObservation(
                sample_id=self._individual_pose_sequence,
                receive_monotonic_s=self.now(),
                position=(
                    float(pose.position.x),
                    float(pose.position.y),
                    float(pose.position.z),
                ),
                orientation_xyzw=(
                    float(pose.orientation.x),
                    float(pose.orientation.y),
                    float(pose.orientation.z),
                    float(pose.orientation.w),
                ),
            )
        )

    def _status_callback(self, message: Any) -> None:
        self._status_sequence += 1
        self._statuses.append(
            StatusObservation(
                sample_id=self._status_sequence,
                receive_monotonic_s=self.now(),
                supervisor_info=int(message.supervisor_info),
                battery_voltage=float(message.battery_voltage),
                pm_state=int(message.pm_state),
                rssi=int(message.rssi),
                num_rx_broadcast=int(message.num_rx_broadcast),
                num_tx_broadcast=int(message.num_tx_broadcast),
                num_rx_unicast=int(message.num_rx_unicast),
                num_tx_unicast=int(message.num_tx_unicast),
                latency_unicast=int(message.latency_unicast),
            )
        )

    def _depth_callback(self, message: Any) -> None:
        self._depth_source_sequence += 1
        self._depth_value = (
            self._depth_source_sequence,
            self.now(),
            int(message.data),
        )
        self._maybe_append_queue()

    def _outstanding_callback(self, message: Any) -> None:
        self._outstanding_source_sequence += 1
        self._outstanding_value = (
            self._outstanding_source_sequence,
            self.now(),
            int(message.data),
        )
        self._maybe_append_queue()

    def _maybe_append_queue(self) -> None:
        if self._depth_value is None or self._outstanding_value is None:
            return
        pair = (self._depth_value[0], self._outstanding_value[0])
        if pair == self._last_queue_source_pair:
            return
        if self._last_queue_source_pair is not None and (
            pair[0] == self._last_queue_source_pair[0]
            or pair[1] == self._last_queue_source_pair[1]
        ):
            return
        if abs(self._depth_value[1] - self._outstanding_value[1]) > 0.10:
            return
        self._last_queue_source_pair = pair
        self._queue_sequence += 1
        self._queues.append(
            QueueDrainObservation(
                sample_id=f"queue-{self._queue_sequence}",
                robot_name=self.robot_name,
                timestamp_s=max(self._depth_value[1], self._outstanding_value[1]),
                queue_depth=self._depth_value[2],
                outstanding_count=self._outstanding_value[2],
                valid=True,
            )
        )

    def _connection_callback(self, message: Any) -> None:
        self._connection_sequence += 1
        stats = list(message.stats)
        uris = tuple(str(item.uri) for item in stats)
        if len(stats) == 1:
            selected = stats[0]
            sent = int(selected.sent_count)
            ack = int(selected.ack_count)
            received = int(selected.receive_count)
            enqueued = int(selected.enqueued_count)
        else:
            sent = ack = received = enqueued = 0
        self._connections.append(
            ConnectionObservation(
                sample_id=self._connection_sequence,
                receive_monotonic_s=self.now(),
                uris=uris,
                sent_count=sent,
                ack_count=ack,
                receive_count=received,
                enqueued_count=enqueued,
            )
        )

    def _publisher_infos(self, topic: str) -> list[Any]:
        return list(self.node.get_publishers_info_by_topic(topic))

    def _publisher_counts(self) -> dict[str, int]:
        return {
            topic: len(self._publisher_infos(topic))
            for topic in (
                f"/{self.robot_name}/cmd_full_state",
                "/all/cmd_full_state",
            )
        }

    @staticmethod
    def _endpoint_identity(info: Any) -> str:
        return _canonical_node_identity(info.node_name, info.node_namespace)

    def _endpoint_ownership_inventory(self) -> dict[str, Any]:
        topics = self.config["topics"]
        service_names = (
            f"/{self.robot_name}/arm",
            f"/{self.robot_name}/send_full_state",
            f"/{self.robot_name}/notify_setpoints_stop",
        )
        publisher_topics = (
            str(topics["poses"]),
            str(topics["individual_poses"][self.robot_name]),
            str(topics["status"][self.robot_name]),
            str(topics["motor_outputs"][self.robot_name]),
            str(topics["connection_statistics"][self.robot_name]),
            str(topics["outgoing_queue_depth"][self.robot_name]),
            str(topics["outgoing_outstanding_count"][self.robot_name]),
            str(topics["events"]),
            str(topics["commands"]),
        )
        result: dict[str, Any] = {
            "node_identities": [],
            "service_providers": {name: [] for name in service_names},
            "topic_publisher_providers": {
                name: [] for name in publisher_topics
            },
            "command_subscription_providers": [],
            "recording_subscription_providers": {
                str(topics["events"]): [],
                str(topics["commands"]): [],
            },
            "adapter_node_identity": _canonical_node_identity(
                self.node.get_name(), self.node.get_namespace()
            ),
            "error": "",
        }
        try:
            raw_nodes = list(self.node.get_node_names_and_namespaces())
            result["node_identities"] = [
                _canonical_node_identity(name, namespace)
                for name, namespace in raw_nodes
            ]
            for name, namespace in raw_nodes:
                provider = _canonical_node_identity(name, namespace)
                services = dict(
                    self.node.get_service_names_and_types_by_node(name, namespace)
                )
                for service in service_names:
                    if service in services:
                        result["service_providers"][service].append(provider)
            for topic in publisher_topics:
                result["topic_publisher_providers"][topic] = [
                    self._endpoint_identity(info)
                    for info in self.node.get_publishers_info_by_topic(topic)
                ]
            command_topic = str(topics["cmd_full_state"][self.robot_name])
            result["command_subscription_providers"] = [
                self._endpoint_identity(info)
                for info in self.node.get_subscriptions_info_by_topic(command_topic)
            ]
            for topic in (str(topics["events"]), str(topics["commands"])):
                result["recording_subscription_providers"][topic] = [
                    self._endpoint_identity(info)
                    for info in self.node.get_subscriptions_info_by_topic(topic)
                ]
        except BaseException as exc:
            result["error"] = repr(exc)
        return result

    def preflight_inputs(
        self,
        graph: Mapping[str, Any],
        manifest: Mapping[str, Any],
        manifest_path: Path,
    ) -> PreflightInputs:
        ownership = self._endpoint_ownership_inventory()
        return PreflightInputs(
            graph=graph,
            topic_types=dict(self.node.get_topic_names_and_types()),
            service_types=dict(self.node.get_service_names_and_types()),
            node_identities=tuple(ownership["node_identities"]),
            service_providers={
                key: tuple(value)
                for key, value in ownership["service_providers"].items()
            },
            topic_publisher_providers={
                key: tuple(value)
                for key, value in ownership["topic_publisher_providers"].items()
            },
            command_subscription_providers=tuple(
                ownership["command_subscription_providers"]
            ),
            recording_subscription_providers={
                key: tuple(value)
                for key, value in ownership[
                    "recording_subscription_providers"
                ].items()
            },
            adapter_node_identity=str(ownership["adapter_node_identity"]),
            endpoint_inventory_error=str(ownership["error"]),
            publisher_counts=self._publisher_counts(),
            poses=tuple(self._poses),
            individual_poses=tuple(self._individual_poses),
            statuses=tuple(self._statuses),
            motors=self.recorder.motor_evidence_collector.samples(),
            queues=tuple(self._queues),
            connections=tuple(self._connections),
            manifest=manifest,
            manifest_path=manifest_path,
        )

    def refresh_graph(self) -> Mapping[str, Any]:
        """Re-query the live server on this node/context after operator delay."""

        from rcl_interfaces.msg import ParameterType
        from rcl_interfaces.srv import (
            DescribeParameters,
            GetParameters,
            ListParameters,
        )

        from hover_tests.identification.cmd_full_state_identification import (
            EXPECTED_FIRMWARE_REVISION_PARTS,
            EXPECTED_STAGE2B_CPU_UIDS,
            EXPECTED_STAGE2B_ROBOT_URIS,
            EXPECTED_STAGE2B_SERVER_PARAMETERS,
            STAGE2B_ROBOT_NAMES,
            stage2b_props_off_config_paths,
        )

        props_path = stage2b_props_off_config_paths(self.config)[self.robot_name]
        result: dict[str, Any] = {
            "attempted": True,
            "selected_robot": self.robot_name,
            "semantics": "same live runtime node post-prompt parameter recheck",
            "topics": {},
            "server_parameters": {},
            "robot_inventory": {},
            "declared_robot_uri_parameters": [],
            "live_firmware_readback": {},
            "props_off_crazyflies_config": {
                "source_path": str(props_path),
                "sha256": _sha256(props_path),
                "only_robot": self.robot_name,
            },
        }
        client: Any = None
        descriptor_client: Any = None
        list_client: Any = None
        try:
            topic = f"/{self.robot_name}/cmd_full_state"
            types = list(dict(self.node.get_topic_names_and_types()).get(topic, []))
            result["topics"][self.robot_name] = {
                "topic": topic,
                "types": types,
                "present": bool(types),
                "type_matches": types == ["crazyflie_interfaces/msg/FullState"],
            }
            client = self.node.create_client(
                GetParameters, "/crazyflie_server/get_parameters"
            )
            descriptor_client = self.node.create_client(
                DescribeParameters, "/crazyflie_server/describe_parameters"
            )
            list_client = self.node.create_client(
                ListParameters, "/crazyflie_server/list_parameters"
            )
            if not client.wait_for_service(timeout_sec=0.5):
                raise RuntimeError("server GetParameters disappeared")
            if not descriptor_client.wait_for_service(timeout_sec=0.5):
                raise RuntimeError("server DescribeParameters disappeared")
            if not list_client.wait_for_service(timeout_sec=0.5):
                raise RuntimeError("server ListParameters disappeared")
            safety_names = list(EXPECTED_STAGE2B_SERVER_PARAMETERS)
            selected_uri_name = f"robots.{self.robot_name}.uri"
            firmware_names = [
                f"{self.robot_name}.params.{name}"
                for name in (
                    "stabilizer.controller",
                    "firmware.revision0",
                    "firmware.revision1",
                    "firmware.modified",
                    "cpu.id0",
                    "cpu.id1",
                    "cpu.id2",
                )
            ]
            request = GetParameters.Request()
            request.names = safety_names + [selected_uri_name] + firmware_names
            response = self._wait_future(client.call_async(request), 1.0)
            if response is None or len(response.values) != len(request.names):
                raise RuntimeError("server parameter recheck was incomplete")
            values = response.values
            descriptor_request = DescribeParameters.Request()
            descriptor_request.names = list(request.names)
            descriptor_response = self._wait_future(
                descriptor_client.call_async(descriptor_request), 1.0
            )
            if (
                descriptor_response is None
                or len(descriptor_response.descriptors) != len(request.names)
            ):
                raise RuntimeError("server parameter descriptor recheck was incomplete")
            descriptors = descriptor_response.descriptors
            list_request = ListParameters.Request()
            list_request.prefixes = ["robots"]
            list_request.depth = ListParameters.Request.DEPTH_RECURSIVE
            list_response = self._wait_future(
                list_client.call_async(list_request), 1.0
            )
            if list_response is None:
                raise RuntimeError("server robot parameter inventory recheck failed")
            declared_names = set(list_response.result.names)
            result["declared_robot_uri_parameters"] = sorted(
                name
                for name in declared_names
                if name.startswith("robots.") and name.endswith(".uri")
            )

            def scalar(value: Any) -> Any:
                if value.type == ParameterType.PARAMETER_BOOL:
                    return bool(value.bool_value)
                if value.type == ParameterType.PARAMETER_INTEGER:
                    return int(value.integer_value)
                if value.type == ParameterType.PARAMETER_DOUBLE:
                    return float(value.double_value)
                if value.type == ParameterType.PARAMETER_STRING:
                    return str(value.string_value)
                return None

            for name, value, descriptor in zip(
                safety_names,
                values[:len(safety_names)],
                descriptors[:len(safety_names)],
            ):
                actual = scalar(value)
                expected = EXPECTED_STAGE2B_SERVER_PARAMETERS[name]
                result["server_parameters"][name] = {
                    "parameter": name,
                    "expected": expected,
                    "value": actual,
                    "present": value.type != ParameterType.PARAMETER_NOT_SET,
                    "matches": type(actual) is type(expected) and actual == expected,
                    "read_only": descriptor.read_only is True,
                }
            uri_start = len(safety_names)
            uri_end = uri_start + 1
            selected_uri_value = values[uri_start]
            selected_uri_descriptor = descriptors[uri_start]
            for name in STAGE2B_ROBOT_NAMES:
                parameter_name = f"robots.{name}.uri"
                present = parameter_name in declared_names
                expected_present = name == self.robot_name
                uri = (
                    scalar(selected_uri_value)
                    if expected_present
                    and selected_uri_value.type == ParameterType.PARAMETER_STRING
                    else None
                )
                expected_uri = EXPECTED_STAGE2B_ROBOT_URIS[name] if expected_present else None
                result["robot_inventory"][name] = {
                    "parameter": parameter_name,
                    "expected_present": expected_present,
                    "present": present,
                    "expected_uri": expected_uri,
                    "uri": uri,
                    "isolation_matches": (
                        present and uri == expected_uri
                        if expected_present
                        else not present
                    ),
                    "read_only": (
                        selected_uri_descriptor.read_only is True
                        if expected_present else False
                    ),
                }
            expected_live = {
                "stabilizer.controller": 1,
                "firmware.revision0": EXPECTED_FIRMWARE_REVISION_PARTS[0],
                "firmware.revision1": EXPECTED_FIRMWARE_REVISION_PARTS[1],
                "firmware.modified": 0,
                "cpu.id0": EXPECTED_STAGE2B_CPU_UIDS[self.robot_name][0],
                "cpu.id1": EXPECTED_STAGE2B_CPU_UIDS[self.robot_name][1],
                "cpu.id2": EXPECTED_STAGE2B_CPU_UIDS[self.robot_name][2],
            }
            for parameter, value, descriptor in zip(
                firmware_names, values[uri_end:], descriptors[uri_end:]
            ):
                short = parameter.split(".params.", 1)[1]
                actual = scalar(value)
                expected = expected_live[short]
                result["live_firmware_readback"][short] = {
                    "parameter": parameter,
                    "expected": expected,
                    "value": actual,
                    "present": value.type != ParameterType.PARAMETER_NOT_SET,
                    "type_matches": value.type == ParameterType.PARAMETER_INTEGER,
                    "matches": (
                        value.type == ParameterType.PARAMETER_INTEGER
                        and actual == expected
                    ),
                    "read_only": descriptor.read_only is True,
                    "source_semantics": (
                        "same-node post-prompt immutable no-cache server-start "
                        "CRTP readback recheck"
                    ),
                }
        except BaseException as exc:
            result["error"] = repr(exc)
        finally:
            for created_client in (client, descriptor_client, list_client):
                if created_client is not None:
                    try:
                        self.node.destroy_client(created_client)
                    except BaseException:
                        pass
        return result

    def create_flight_interfaces(self) -> None:
        if self._full_state_publisher is not None:
            raise RuntimeError("flight interfaces are single-use")
        from crazyflie_interfaces.msg import FullState
        from crazyflie_interfaces.srv import (
            Arm,
            NotifySetpointsStop,
            SendFullState,
        )

        self._FullState = FullState
        self._Arm = Arm
        self._SendFullState = SendFullState
        self._NotifySetpointsStop = NotifySetpointsStop
        self._full_state_publisher = self.node.create_publisher(
            FullState,
            self.config["topics"]["cmd_full_state"][self.robot_name],
            10,
        )
        self._flight_interfaces_created = True
        self._arm_client = self.node.create_client(Arm, f"/{self.robot_name}/arm")
        self._send_full_state_client = self.node.create_client(
            SendFullState,
            f"/{self.robot_name}/send_full_state",
        )
        self._notify_client = self.node.create_client(
            NotifySetpointsStop,
            f"/{self.robot_name}/notify_setpoints_stop",
        )
        if not self._arm_client.wait_for_service(timeout_sec=0.5):
            raise RuntimeError("selected Arm service disappeared before execution")
        if not self._send_full_state_client.wait_for_service(timeout_sec=0.5):
            raise RuntimeError(
                "selected exact-ACK FullState service disappeared before execution"
            )
        if not self._notify_client.wait_for_service(timeout_sec=0.5):
            raise RuntimeError("selected notify service disappeared before execution")
        # Let DDS discover our sole selected command publisher before the gate.
        deadline = self.now() + 0.5
        while self.now() < deadline:
            self.spin_once(0.01)
            passed, _ = self.control_publisher_gate()
            if passed:
                return
        passed, reason = self.control_publisher_gate()
        if not passed:
            raise RuntimeError(reason)

    @property
    def flight_interfaces_created(self) -> bool:
        return self._flight_interfaces_created

    def bind_recording_manifest(self, manifest: Mapping[str, Any]) -> None:
        if self._recording_manifest is not None:
            raise RuntimeError("recording manifest binding is single-use")
        self._recording_manifest = dict(manifest)

    def rosbag_process_gate(self) -> tuple[bool, str]:
        if self._recording_manifest is None:
            return False, "rosbag manifest was not bound to execute runtime"
        pid = self._recording_manifest.get("process_pid")
        if type(pid) is not int or pid <= 0:
            return False, "rosbag PID is invalid"
        if pid == os.getpid():
            return False, "rosbag PID unexpectedly aliases the adapter process"
        try:
            os.kill(pid, 0)
        except (OSError, ValueError):
            return False, "rosbag process is no longer alive"
        return True, "bound rosbag process remains alive"

    def recording_subscription_gate(self) -> tuple[bool, str]:
        """Require a live subscriber for both one-shot evidence publishers."""

        event_subscriptions = int(
            self.recorder.events_publisher.get_subscription_count()
        )
        command_subscriptions = int(
            self.recorder.commands_publisher.get_subscription_count()
        )
        if event_subscriptions < 1 or command_subscriptions < 1:
            return (
                False,
                "rosbag has not matched both required events/commands publishers",
            )
        inventory = self._endpoint_ownership_inventory()
        if inventory["error"]:
            return False, f"endpoint inventory failed: {inventory['error']}"
        recording = inventory["recording_subscription_providers"]
        for topic in (
            str(self.config["topics"]["events"]),
            str(self.config["topics"]["commands"]),
        ):
            if tuple(recording.get(topic, ())) != ("/rosbag2_recorder",):
                return (
                    False,
                    f"{topic} is not subscribed exactly once by /rosbag2_recorder",
                )
        return True, "required events/commands are bound to rosbag2 recorder"

    def control_publisher_gate(self) -> tuple[bool, str]:
        selected = self._publisher_infos(f"/{self.robot_name}/cmd_full_state")
        broadcasts = self._publisher_infos("/all/cmd_full_state")
        if broadcasts:
            return False, "broadcast /all/cmd_full_state publisher appeared"
        if self._full_state_publisher is None:
            if selected:
                return False, "selected cmd_full_state has an external publisher"
            return True, "preflight publisher gate clear"
        expected_name = self.node.get_name()
        expected_namespace = self.node.get_namespace()
        if len(selected) != 1:
            return False, "selected cmd_full_state does not have exactly one publisher"
        info = selected[0]
        if info.node_name != expected_name or info.node_namespace != expected_namespace:
            return False, "selected cmd_full_state publisher is not this adapter node"
        return True, "sole adapter publisher confirmed"

    def endpoint_ownership_gate(self) -> tuple[bool, str]:
        inventory = self._endpoint_ownership_inventory()
        report = assess_endpoint_ownership(
            config=self.config,
            robot_name=self.robot_name,
            node_identities=inventory["node_identities"],
            service_providers=inventory["service_providers"],
            topic_publisher_providers=inventory["topic_publisher_providers"],
            command_subscription_providers=inventory[
                "command_subscription_providers"
            ],
            recording_subscription_providers=inventory[
                "recording_subscription_providers"
            ],
            adapter_node_identity=inventory["adapter_node_identity"],
            inventory_error=inventory["error"],
            require_command_rosbag_subscription=(
                self._full_state_publisher is not None
            ),
        )
        if report["passed"] is not True:
            return False, "; ".join(report["failures"])
        return True, "single audited server owns all selected endpoints"

    def _wait_future(self, future: Any, timeout_s: float) -> Any:
        deadline = self.now() + float(timeout_s)
        while not future.done() and self.now() < deadline:
            self.spin_once(min(0.01, max(0.0, deadline - self.now())))
        if not future.done():
            return None
        return future.result()

    def call_arm(
        self,
        arm: bool,
        timeout_s: float,
        *,
        before_call: Optional[Callable[[], None]] = None,
    ) -> Any:
        if self._arm_client is None:
            raise RuntimeError("Arm client was not created")
        request = self._Arm.Request()
        request.arm = bool(arm)
        if before_call is not None:
            before_call()
        future = self._arm_client.call_async(request)
        return self._wait_future(future, timeout_s)

    def call_notify(self, remain_valid_ms: int, timeout_s: float) -> Any:
        if self._notify_client is None:
            raise RuntimeError("notify client was not created")
        request = self._NotifySetpointsStop.Request()
        request.group_mask = 0
        request.remain_valid_millisecs = int(remain_valid_ms)
        future = self._notify_client.call_async(request)
        return self._wait_future(future, timeout_s)

    def publish_full_state(
        self, decision: PropsOffDecision, timeout_s: float
    ) -> Any:
        if self._full_state_stream_closed or self._full_state_publisher is None:
            raise RuntimeError("FullState stream is closed")
        if self._send_full_state_client is None:
            raise RuntimeError("exact-ACK FullState client was not created")
        passed, reason = self.control_publisher_gate()
        if not passed:
            raise RuntimeError(reason)
        if not decision.publish_full_state or decision.command is None:
            raise ValueError("publish decision is incomplete")
        from hover_tests.identification.full_state_message import (
            populate_full_state_message,
        )
        from hover_tests.recording.transport_experiment_recorder import (
            ros_time_seconds,
        )

        message = self._FullState()
        generation_mono = self.now()
        generation_ros = ros_time_seconds(self.node)
        populate_full_state_message(
            message,
            decision.command,
            stamp=self.node.get_clock().now().to_msg(),
            frame_id="/world",
        )
        before_mono = self.now()
        before_ros = ros_time_seconds(self.node)
        self._full_state_publisher.publish(message)
        return_mono = self.now()
        return_ros = ros_time_seconds(self.node)
        actual_dt = (
            None
            if self._last_publish_mono is None
            else before_mono - self._last_publish_mono
        )
        self._last_publish_mono = before_mono
        self.recorder.record_generated_command(
            message,
            profile_id="props_off_frozen_hold",
            segment_id="finite_props_off_hold",
            stream_sequence=int(decision.stream_sequence or 0),
            generation_ros_sec=generation_ros,
            generation_monotonic_sec=generation_mono,
            publish_before_ros_sec=before_ros,
            publish_before_monotonic_sec=before_mono,
            publish_return_ros_sec=return_ros,
            publish_return_monotonic_sec=return_mono,
            reference_dt_s=1.0 / 50.0,
            stream_target_hz=50.0,
            stream_actual_dt_s=actual_dt,
        )
        request = self._SendFullState.Request()
        request.command = message
        request.stream_sequence = int(decision.stream_sequence or 0)
        future = self._send_full_state_client.call_async(request)
        return self._wait_future(future, timeout_s)

    def close_full_state_stream(self) -> None:
        self._full_state_stream_closed = True
        if self._full_state_publisher is not None:
            self.node.destroy_publisher(self._full_state_publisher)
            self._full_state_publisher = None

    def latest_status(self) -> Optional[StatusObservation]:
        return self._statuses[-1] if self._statuses else None

    def latest_motor(self) -> Optional[MotorLogSample]:
        samples = self.recorder.motor_evidence_collector.samples()
        return samples[-1] if samples else None

    def latest_queue(self) -> Optional[QueueDrainObservation]:
        return self._queues[-1] if self._queues else None

    def mark_motor_zero_request(self, now_s: float) -> MotorEvidenceMarker:
        return self.recorder.mark_motor_zero_request(now_s)

    def motor_zero_report(
        self, marker: MotorEvidenceMarker, now_s: float
    ) -> MotorZeroEvidenceReport:
        return self.recorder.motor_zero_report(
            marker, now_monotonic_sec=now_s
        )

    def record_command_evidence(
        self, hold: HoldReferenceEvidence, duration_s: float
    ) -> None:
        if self._command_evidence_recorded:
            raise RuntimeError("props-off command evidence is single-use")
        from hover_tests.recording.transport_experiment_recorder import (
            CommandReference,
        )

        position = tuple(float(value) for value in hold.position)
        self.recorder.record_command(
            CommandReference(
                command_type="PROPS_OFF_FROZEN_FULLSTATE_HOLD",
                relative=False,
                duration_s=float(duration_s),
                send_mode="single",
                reference_scope="measured_pose_frozen_full_state",
                reference_note=(
                    "Props removed; records the bounded selected-aircraft hold "
                    "command and does not imply flight release"
                ),
            ),
            starts={self.robot_name: position},
            targets={self.robot_name: position},
            target_delta=(0.0, 0.0, 0.0),
            robot_subset=(self.robot_name,),
        )
        self._command_evidence_recorded = True

    def record_event(self, event: str, details: Mapping[str, Any]) -> None:
        self.recorder.record_event(event, details=details)

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        try:
            self.recorder.close()
        finally:
            try:
                self.node.destroy_node()
            finally:
                if self._owns_context and self._rclpy.ok():
                    self._rclpy.shutdown()


def confirm_exact_phrase(
    phrase: str,
    *,
    prompt: str,
    input_fn: Callable[[str], str] = input,
) -> bool:
    """Require an interactive exact phrase; there is intentionally no flag bypass."""

    print(prompt)
    print(f"Type exactly: {phrase}")
    try:
        entered = input_fn("> ")
    except (EOFError, KeyboardInterrupt):
        return False
    return entered == phrase


def confirm_exact_phrase_while_spinning(
    runtime: PropsOffRuntime,
    phrase: str,
    *,
    prompt: str,
    timeout_s: float,
    spin_period_s: float,
    input_fn: Callable[[str], str] = input,
) -> bool:
    """Bound an on-ground prompt while ROS safety evidence keeps flowing."""

    print(prompt)
    print(f"Type exactly within {timeout_s:.1f}s: {phrase}")
    state: dict[str, Any] = {"done": False, "value": None}

    def read() -> None:
        try:
            state["value"] = input_fn("> ")
        except (EOFError, KeyboardInterrupt):
            state["value"] = None
        finally:
            state["done"] = True

    thread = threading.Thread(target=read, name="props_off_operator_prompt", daemon=True)
    thread.start()
    deadline = runtime.now() + float(timeout_s)
    while not state["done"] and runtime.now() < deadline:
        bag_ok, bag_reason = runtime.rosbag_process_gate()
        if not bag_ok:
            raise RuntimeError(f"rosbag gate failed during inspection: {bag_reason}")
        matched, matched_reason = runtime.recording_subscription_gate()
        if not matched:
            raise RuntimeError(
                f"recording subscription gate failed during inspection: {matched_reason}"
            )
        owned, owned_reason = runtime.endpoint_ownership_gate()
        if not owned:
            raise RuntimeError(
                f"endpoint ownership failed during inspection: {owned_reason}"
            )
        runtime.spin_once(min(float(spin_period_s), max(0.0, deadline - runtime.now())))
    return bool(state["done"] and state["value"] == phrase)


def confirm_fresh_ground_windows(
    runtime: PropsOffRuntime,
    *,
    policy: Mapping[str, Any],
    boundary_s: float,
) -> dict[str, Any]:
    """Rebuild independent fresh ground windows after the physical prompt."""

    status_ids: list[Any] = []
    motor_ids: list[int] = []
    motor_firmware_times: list[int] = []
    queue_ids: list[Any] = []
    deadline = runtime.now() + float(policy["preflight_timeout_s"])
    while runtime.now() < deadline:
        bag_ok, bag_reason = runtime.rosbag_process_gate()
        if not bag_ok:
            raise RuntimeError(
                f"rosbag gate failed during ground verification: {bag_reason}"
            )
        matched, matched_reason = runtime.recording_subscription_gate()
        if not matched:
            raise RuntimeError(
                "recording subscription gate failed during ground verification: "
                f"{matched_reason}"
            )
        owned, owned_reason = runtime.endpoint_ownership_gate()
        if not owned:
            raise RuntimeError(
                "endpoint ownership failed during ground verification: "
                f"{owned_reason}"
            )
        runtime.spin_once(float(policy["spin_period_s"]))
        now = runtime.now()
        status_observation = runtime.latest_status()
        if (
            status_observation is not None
            and status_observation.receive_monotonic_s > boundary_s
        ):
            status = status_sample_from_observation(
                status_observation,
                now_s=now,
                policy=policy,
                allow_armed=True,
            )
            if status.armed:
                raise RuntimeError("armed Status reappeared after physical inspection")
            if status.sample_id not in status_ids:
                status_ids.append(status.sample_id)
        motor = runtime.latest_motor()
        if motor is not None and motor.receive_monotonic_sec > boundary_s:
            exact_zero = bool(
                motor.valid
                and motor.actual_outputs_all_zero
                and len(motor.values) == len(MOTOR_LOG_VARIABLES)
                and all(value == 0.0 for value in motor.values[:4])
            )
            if not exact_zero:
                raise RuntimeError("actual motor ratio became nonzero after inspection")
            age = now - motor.receive_monotonic_sec
            if not 0.0 <= age <= float(policy["max_motor_age_s"]):
                raise RuntimeError("post-inspection motor sample is stale/future")
            if motor.local_sequence not in motor_ids:
                if motor_ids and (
                    motor.local_sequence <= motor_ids[-1]
                    or not _firmware_time_newer(
                        motor.firmware_timestamp_ms, motor_firmware_times[-1]
                    )
                ):
                    raise RuntimeError(
                        "post-inspection motor samples are not ordered/distinct"
                    )
                motor_ids.append(motor.local_sequence)
                motor_firmware_times.append(motor.firmware_timestamp_ms)
        queue = runtime.latest_queue()
        if queue is not None and queue.timestamp_s > boundary_s:
            if queue.queue_depth != 0 or queue.outstanding_count != 0:
                raise RuntimeError("host queue became nonzero after inspection")
            age = now - queue.timestamp_s
            if not 0.0 <= age <= float(policy["max_queue_age_s"]):
                raise RuntimeError("post-inspection queue sample is stale/future")
            if queue.sample_id not in queue_ids:
                queue_ids.append(queue.sample_id)
        if (
            len(status_ids) >= int(policy["status_clear_samples"])
            and len(motor_ids) >= 5
            and len(queue_ids) >= int(policy["queue_zero_samples"])
        ):
            return {
                "passed": True,
                "boundary_s": boundary_s,
                "status_sample_ids": status_ids[-int(policy["status_clear_samples"]):],
                "motor_local_sequences": motor_ids[-5:],
                "motor_firmware_timestamps_ms": motor_firmware_times[-5:],
                "queue_sample_ids": queue_ids[-int(policy["queue_zero_samples"]):],
            }
    raise RuntimeError("fresh post-inspection ground evidence timed out")


def _preflight_inputs_after(
    inputs: PreflightInputs, boundary_s: float
) -> PreflightInputs:
    """Discard every sample captured at or before an irreversible boundary."""

    boundary = float(boundary_s)
    return PreflightInputs(
        graph=inputs.graph,
        topic_types=inputs.topic_types,
        service_types=inputs.service_types,
        node_identities=inputs.node_identities,
        service_providers=inputs.service_providers,
        topic_publisher_providers=inputs.topic_publisher_providers,
        command_subscription_providers=inputs.command_subscription_providers,
        recording_subscription_providers=inputs.recording_subscription_providers,
        adapter_node_identity=inputs.adapter_node_identity,
        endpoint_inventory_error=inputs.endpoint_inventory_error,
        publisher_counts=inputs.publisher_counts,
        poses=tuple(
            item for item in inputs.poses
            if item.receive_monotonic_s > boundary
        ),
        individual_poses=tuple(
            item for item in inputs.individual_poses
            if item.receive_monotonic_s > boundary
        ),
        statuses=tuple(
            item for item in inputs.statuses
            if item.receive_monotonic_s > boundary
        ),
        motors=tuple(
            item for item in inputs.motors
            if item.receive_monotonic_sec > boundary
        ),
        queues=tuple(
            item for item in inputs.queues if item.timestamp_s > boundary
        ),
        connections=tuple(
            item for item in inputs.connections
            if item.receive_monotonic_s > boundary
        ),
        manifest=inputs.manifest,
        manifest_path=inputs.manifest_path,
    )


def _add_preflight_failures(
    report: PreflightReport, failures: Sequence[str]
) -> PreflightReport:
    additions = tuple(str(value) for value in failures if value)
    if not additions:
        return report
    details = dict(report.details)
    details["runtime_release_gates"] = {
        "passed": False,
        "failures": list(additions),
    }
    return PreflightReport(
        passed=False,
        failures=tuple(report.failures) + additions,
        hold_reference=report.hold_reference,
        status=report.status,
        motor=report.motor,
        queue=report.queue,
        connection=report.connection,
        details=details,
    )


def collect_live_preflight(
    runtime: PropsOffRuntime,
    *,
    graph: Mapping[str, Any],
    manifest: Mapping[str, Any],
    manifest_path: Path,
    config: Mapping[str, Any],
    config_path: Path,
    policy: Mapping[str, Any],
    robot_name: str,
    experiment_id: str,
    trial_id: str,
    motor_contract: Mapping[str, Any],
    firmware_report: Mapping[str, Any],
    timeout_s: float,
    check_process: bool = True,
    graph_ready_fn: Optional[Callable[[Mapping[str, Any]], bool]] = None,
    after_monotonic_s: Optional[float] = None,
    expected_selected_command_publishers: int = 0,
) -> tuple[PreflightReport, PreflightInputs]:
    """Spin read-only entities until every simultaneous preflight gate passes."""

    deadline = runtime.now() + float(timeout_s)
    while True:
        runtime.spin_once(
            min(
                float(policy["spin_period_s"]),
                max(0.0, deadline - runtime.now()),
            )
        )
        now = runtime.now()
        inputs = runtime.preflight_inputs(graph, manifest, manifest_path)
        if after_monotonic_s is not None:
            inputs = _preflight_inputs_after(inputs, after_monotonic_s)
        report = evaluate_live_preflight(
            config=config,
            config_path=config_path,
            policy=policy,
            robot_name=robot_name,
            experiment_id=experiment_id,
            trial_id=trial_id,
            motor_contract=motor_contract,
            inputs=inputs,
            now_s=now,
            firmware_report=firmware_report,
            check_process=check_process,
            graph_ready_fn=graph_ready_fn,
            expected_selected_command_publishers=(
                expected_selected_command_publishers
            ),
        )
        runtime_failures: list[str] = []
        matched, matched_reason = runtime.recording_subscription_gate()
        if not matched:
            runtime_failures.append(
                f"recording subscription gate failed: {matched_reason}"
            )
        owned, owned_reason = runtime.endpoint_ownership_gate()
        if not owned:
            runtime_failures.append(
                f"endpoint ownership gate failed: {owned_reason}"
            )
        if expected_selected_command_publishers == 1:
            publisher_ok, publisher_reason = runtime.control_publisher_gate()
            if not publisher_ok:
                runtime_failures.append(
                    f"owned command publisher gate failed: {publisher_reason}"
                )
        report = _add_preflight_failures(report, runtime_failures)
        if report.passed or now >= deadline:
            return report, inputs


def post_prompt_revalidate_and_create_interfaces(
    runtime: PropsOffRuntime,
    *,
    manifest: Mapping[str, Any],
    manifest_path: Path,
    config: Mapping[str, Any],
    config_path: Path,
    policy: Mapping[str, Any],
    robot_name: str,
    experiment_id: str,
    trial_id: str,
    motor_contract: Mapping[str, Any],
    firmware_report: Mapping[str, Any],
    check_process: bool = True,
    graph_ready_fn: Optional[Callable[[Mapping[str, Any]], bool]] = None,
) -> tuple[Mapping[str, Any], PreflightReport, PreflightInputs]:
    """Revalidate before and after flight-interface DDS discovery."""

    graph = runtime.refresh_graph()
    report, inputs = collect_live_preflight(
        runtime,
        graph=graph,
        manifest=manifest,
        manifest_path=manifest_path,
        config=config,
        config_path=config_path,
        policy=policy,
        robot_name=robot_name,
        experiment_id=experiment_id,
        trial_id=trial_id,
        motor_contract=motor_contract,
        firmware_report=firmware_report,
        timeout_s=float(policy["preflight_timeout_s"]),
        check_process=check_process,
        graph_ready_fn=graph_ready_fn,
    )
    if not report.passed:
        return graph, report, inputs

    runtime.create_flight_interfaces()
    interface_boundary_s = runtime.now()
    graph = runtime.refresh_graph()
    report, inputs = collect_live_preflight(
        runtime,
        graph=graph,
        manifest=manifest,
        manifest_path=manifest_path,
        config=config,
        config_path=config_path,
        policy=policy,
        robot_name=robot_name,
        experiment_id=experiment_id,
        trial_id=trial_id,
        motor_contract=motor_contract,
        firmware_report=firmware_report,
        timeout_s=float(policy["preflight_timeout_s"]),
        check_process=check_process,
        graph_ready_fn=graph_ready_fn,
        after_monotonic_s=interface_boundary_s,
        expected_selected_command_publishers=1,
    )
    return graph, report, inputs


def _response_dict(response: Any) -> dict[str, Any]:
    if response is None:
        return {"response": None, "timed_out": True}
    fields = {}
    for name in (
        "accepted",
        "firmware_response_received",
        "low_level_quiesced",
        "stop_link_acked",
        "cancelled_queued_low_level_packets",
        "outgoing_queue_depth",
        "outgoing_outstanding_count",
        "link_acked",
        "message",
    ):
        if hasattr(response, name):
            fields[name] = getattr(response, name)
    return fields


def _current_runtime_evidence(
    runtime: PropsOffRuntime,
    *,
    policy: Mapping[str, Any],
    allow_armed: bool,
) -> tuple[
    Optional[StatusSample],
    Optional[MotorLogSample],
    Optional[QueueDrainObservation],
]:
    now = runtime.now()
    status_observation = runtime.latest_status()
    status = (
        None
        if status_observation is None
        else status_sample_from_observation(
            status_observation,
            now_s=now,
            policy=policy,
            allow_armed=allow_armed,
        )
    )
    return status, runtime.latest_motor(), runtime.latest_queue()


def _record_decision(journal: EvidenceJournal, now: float, decision: PropsOffDecision) -> None:
    journal.event(
        now,
        decision.phase.value,
        "HARNESS_DECISION",
        {
            "request_arm": decision.request_arm,
            "publish_full_state": decision.publish_full_state,
            "request_stop_disarm": decision.request_stop_disarm,
            "request_notify": decision.request_notify,
            "finished": decision.finished,
            "operator_intervention": decision.operator_intervention,
            "reason": decision.reason,
        },
    )


def validate_immediate_arm_boundary(
    runtime: PropsOffRuntime,
    *,
    policy: Mapping[str, Any],
    approved_inputs: PreflightInputs,
    approved_hold: HoldReferenceEvidence,
) -> dict[str, Any]:
    """Synchronously recheck physical evidence immediately before Arm(true)."""

    now = runtime.now()
    current = runtime.preflight_inputs(
        approved_inputs.graph,
        approved_inputs.manifest,
        approved_inputs.manifest_path,
    )
    failures: list[str] = []
    owned, owned_reason = runtime.endpoint_ownership_gate()
    if not owned:
        failures.append(f"endpoint ownership failed before arm: {owned_reason}")
    publisher_ok, publisher_reason = runtime.control_publisher_gate()
    if not publisher_ok:
        failures.append(f"command publisher gate failed before arm: {publisher_reason}")
    latest_hold: Optional[HoldReferenceEvidence] = None
    try:
        latest_hold = build_hold_reference(
            current.poses,
            robot_name=runtime.robot_name,
            now_s=now,
            policy=policy,
        )
        if (
            math.dist(latest_hold.position, approved_hold.position)
            > float(policy["pose_max_position_deviation_m"])
            or _wrapped_angle(
                _quaternion_yaw(latest_hold.orientation_xyzw),
                _quaternion_yaw(approved_hold.orientation_xyzw),
            ) > float(policy["pose_max_yaw_deviation_rad"])
        ):
            raise ValueError("measured hold moved after post-interface approval")
    except ValueError as exc:
        failures.append(str(exc))
    try:
        assess_estimator_pose_chain(
            current.individual_poses,
            current.poses,
            now_s=now,
            robot_name=runtime.robot_name,
            policy=policy,
        )
    except ValueError as exc:
        failures.append(str(exc))
    try:
        assess_preflight_status_window(
            current.statuses, now_s=now, policy=policy
        )
    except ValueError as exc:
        failures.append(str(exc))

    motor = runtime.latest_motor()
    if motor is None:
        failures.append("selected motor evidence disappeared before arm")
    else:
        motor_age = now - motor.receive_monotonic_sec
        if (
            not motor.valid
            or motor.robot_name != runtime.robot_name
            or len(motor.values) != len(MOTOR_LOG_VARIABLES)
            or not motor.actual_outputs_all_zero
            or any(value != 0.0 for value in motor.values[:4])
            or not 0.0 <= motor_age <= float(policy["max_motor_age_s"])
        ):
            failures.append("selected actual motor ratios are not fresh strict zero")

    queue = runtime.latest_queue()
    if queue is None:
        failures.append("selected queue evidence disappeared before arm")
    else:
        queue_age = now - queue.timestamp_s
        if (
            not queue.valid
            or queue.robot_name != runtime.robot_name
            or queue.queue_depth != 0
            or queue.outstanding_count != 0
            or not 0.0 <= queue_age <= float(policy["max_queue_age_s"])
        ):
            failures.append("selected queue/outstanding is not fresh zero")

    if approved_inputs.connections:
        expected_uri = approved_inputs.connections[-1].uris[0]
        try:
            assess_connection(
                current.connections,
                now_s=now,
                expected_uri=expected_uri,
                policy=policy,
            )
        except (IndexError, ValueError) as exc:
            failures.append(str(exc))
    else:
        failures.append("approved connection evidence is missing")

    return {
        "passed": not failures,
        "failures": failures,
        "checked_at_monotonic_s": now,
        "latest_hold_report_id": (
            latest_hold.report_id if latest_hold is not None else None
        ),
    }


def execute_props_off_sequence(
    runtime: PropsOffRuntime,
    *,
    policy: Mapping[str, Any],
    preflight_inputs: PreflightInputs,
    preflight_report: PreflightReport,
    experiment_id: str,
    trial_id: str,
    journal: EvidenceJournal,
    input_fn: Callable[[str], str] = input,
) -> dict[str, Any]:
    """Consume the pure controller with at most one post-arm Arm(false) call."""

    if not preflight_report.passed:
        raise ValueError("execute_props_off_sequence requires a passing preflight")
    if preflight_report.hold_reference is None:
        raise ValueError("passing preflight lacks a hold reference")
    config = harness_config_from_policy(policy, runtime.robot_name)
    controller = PropsOffHarnessController(
        config,
        start_time_s=runtime.now(),
        run_id=f"{experiment_id}:{trial_id}:{runtime.robot_name}",
    )
    arm_attempted = False
    stop_called = False
    physical_stop_confirmed = False
    stream_publish_count = 0
    stop_motor_marker: Optional[MotorEvidenceMarker] = None
    stop_request_marker: Optional[StopRequestMarker] = None
    pending_arm_result: Optional[ArmServiceResult] = None
    pending_stop_result = None
    pending_notify_result: Optional[NotifyResult] = None
    terminal: Optional[PropsOffDecision] = None
    failure: Optional[str] = None
    final_recording_gate_passed = False

    try:
        runtime.bind_recording_manifest(preflight_inputs.manifest)
        bag_ok, bag_reason = runtime.rosbag_process_gate()
        if not bag_ok:
            raise RuntimeError(f"pre-arm rosbag gate failed: {bag_reason}")
        matched, matched_reason = runtime.recording_subscription_gate()
        if not matched:
            raise RuntimeError(f"pre-arm recording gate failed: {matched_reason}")
        passed, reason = runtime.control_publisher_gate()
        if not passed:
            raise RuntimeError(f"pre-arm publisher gate failed: {reason}")
        owned, owned_reason = runtime.endpoint_ownership_gate()
        if not owned:
            raise RuntimeError(f"pre-arm endpoint ownership failed: {owned_reason}")

        # Replay only the already-vetted distinct preflight windows into the
        # pure controller. Hold is injected on the last cycle so it is fresh at
        # the irreversible ARM_REQUEST boundary.
        status_window = [
            status_sample_from_observation(
                item,
                now_s=runtime.now(),
                policy=policy,
                allow_armed=False,
            )
            for item in preflight_inputs.statuses[
                -int(policy["preflight_status_samples"]):
            ]
        ]
        queue_window = list(
            preflight_inputs.queues[-int(policy["queue_zero_samples"]):]
        )
        replay_count = max(len(status_window), len(queue_window))
        decision: Optional[PropsOffDecision] = None
        for index in range(replay_count):
            decision = controller.step(
                now_s=runtime.now(),
                status=status_window[index] if index < len(status_window) else None,
                motor=(preflight_report.motor if index == 0 else None),
                queue=queue_window[index] if index < len(queue_window) else None,
                hold_reference=(
                    preflight_report.hold_reference
                    if index == replay_count - 1
                    else None
                ),
            )
            _record_decision(journal, runtime.now(), decision)
        if decision is None or not decision.request_arm:
            raise RuntimeError("pure controller did not release exactly one arm request")

        # Ensure both one-shot required evidence topics are nonzero before the
        # arm call; neither operation sends a Crazyflie control packet.
        runtime.record_event(
            "PROPS_OFF_EXECUTION_GATE_PASSED",
            {
                "robot_name": runtime.robot_name,
                "experiment_id": experiment_id,
                "trial_id": trial_id,
                "bounded_full_state_samples": int(policy["stream_sample_count"]),
            },
        )
        runtime.record_command_evidence(
            preflight_report.hold_reference,
            config.stream_duration_s,
        )
        journal.action(
            runtime.now(),
            decision.phase.value,
            "RECORD_COMMAND_EVIDENCE",
            result={"commands_topic_published": True},
        )

        while True:
            now = runtime.now()
            if decision.phase in (
                PropsOffPhase.FINISHED,
                PropsOffPhase.SAFE_ABORTED,
                PropsOffPhase.STOP_UNCONFIRMED,
            ):
                if decision.phase is PropsOffPhase.FINISHED:
                    bag_ok, bag_reason = runtime.rosbag_process_gate()
                    matched, matched_reason = runtime.recording_subscription_gate()
                    owned, owned_reason = runtime.endpoint_ownership_gate()
                    publisher_ok, publisher_reason = runtime.control_publisher_gate()
                    final_recording_gate_passed = (
                        bag_ok and matched and owned and publisher_ok
                    )
                    if not final_recording_gate_passed:
                        failure = (
                            "final recording gate failed: "
                            f"process={bag_reason}; subscriptions={matched_reason}; "
                            f"endpoint_ownership={owned_reason}; "
                            f"command_publishers={publisher_reason}"
                        )
                        terminal = None
                    else:
                        terminal = decision
                else:
                    terminal = decision
                break

            bag_ok, bag_reason = runtime.rosbag_process_gate()
            if not bag_ok:
                raise RuntimeError(f"execute rosbag gate failed: {bag_reason}")
            matched, matched_reason = runtime.recording_subscription_gate()
            if not matched:
                raise RuntimeError(
                    f"execute recording gate failed: {matched_reason}"
                )
            owned, owned_reason = runtime.endpoint_ownership_gate()
            if not owned:
                raise RuntimeError(
                    f"execute endpoint ownership failed: {owned_reason}"
                )
            publisher_ok, publisher_reason = runtime.control_publisher_gate()
            if not publisher_ok:
                raise RuntimeError(
                    f"execute command publisher gate failed: {publisher_reason}"
                )

            if decision.request_arm:
                arm_boundary = validate_immediate_arm_boundary(
                    runtime,
                    policy=policy,
                    approved_inputs=preflight_inputs,
                    approved_hold=preflight_report.hold_reference,
                )
                journal.event(
                    runtime.now(),
                    decision.phase.value,
                    "IMMEDIATE_ARM_BOUNDARY",
                    arm_boundary,
                )
                if arm_boundary["passed"] is not True:
                    raise RuntimeError(
                        "immediate arm boundary failed: "
                        + "; ".join(arm_boundary["failures"])
                    )
                arm_attempted = True
                journal.action(
                    now,
                    decision.phase.value,
                    "ARM_TRUE",
                    request_id=str(decision.arm_request_id),
                )
                response = runtime.call_arm(
                    True, float(policy["arm_service_timeout_s"])
                )
                pending_arm_result = (
                    ArmServiceResult(
                        decision.arm_request_id,
                        runtime.now(),
                        False,
                        False,
                    )
                    if response is None
                    else arm_result_from_service_response(
                        decision.arm_request_id, runtime.now(), response
                    )
                )
                journal.action(
                    runtime.now(),
                    decision.phase.value,
                    "ARM_TRUE_RESULT",
                    request_id=str(decision.arm_request_id),
                    result=_response_dict(response),
                )
            elif decision.publish_full_state:
                passed, reason = runtime.control_publisher_gate()
                if not passed:
                    raise RuntimeError(
                        f"per-tick publisher gate failed: {reason}"
                    )
                response = runtime.publish_full_state(
                    decision,
                    float(policy["full_state_service_timeout_s"]),
                )
                response_sequence = (
                    getattr(response, "stream_sequence", None)
                    if response is not None
                    else None
                )
                if (
                    response is None
                    or getattr(response, "accepted", False) is not True
                    or getattr(response, "link_acked", False) is not True
                    or type(response_sequence) is not int
                    or response_sequence != int(decision.stream_sequence or 0)
                ):
                    raise RuntimeError(
                        "exact FullState link evidence failed: "
                        f"expected_sequence={decision.stream_sequence}; "
                        f"response={_response_dict(response)}"
                    )
                stream_publish_count += 1
                journal.action(
                    runtime.now(),
                    decision.phase.value,
                    "PUBLISH_FULL_STATE",
                    stream_sequence=decision.stream_sequence,
                    result={
                        "frozen_measured_hold": True,
                        "exact_link_ack": _response_dict(response),
                        "ack_scope": (
                            "unicast radio link receipt; not proof of STM32 "
                            "estimator/controller consumption"
                        ),
                    },
                )
            elif decision.request_stop_disarm:
                runtime.close_full_state_stream()

                def mark_immediately_before_call() -> None:
                    nonlocal stop_called, stop_motor_marker, stop_request_marker
                    call_time = runtime.now()
                    stop_motor_marker = runtime.mark_motor_zero_request(call_time)
                    stop_request_marker = StopRequestMarker(
                        request_id=decision.stop_disarm_request_id,
                        request_monotonic_s=call_time,
                        motor_local_sequence_at_request=(
                            stop_motor_marker.local_sequence_at_request
                        ),
                    )
                    stop_called = True

                journal.action(
                    now,
                    decision.phase.value,
                    "ATOMIC_ARM_FALSE",
                    request_id=str(decision.stop_disarm_request_id),
                )
                response = runtime.call_arm(
                    False,
                    float(policy["stop_disarm_service_timeout_s"]),
                    before_call=mark_immediately_before_call,
                )
                if stop_request_marker is None:
                    raise RuntimeError("disarm call did not capture its motor marker")
                pending_stop_result = atomic_disarm_result_from_service_response(
                    decision.stop_disarm_request_id,
                    runtime.now(),
                    response if response is not None else object(),
                )
                journal.action(
                    runtime.now(),
                    decision.phase.value,
                    "ATOMIC_ARM_FALSE_RESULT",
                    request_id=str(decision.stop_disarm_request_id),
                    result=_response_dict(response),
                )
            elif decision.request_notify:
                if not physical_stop_confirmed:
                    raise RuntimeError(
                        "notify was prevented without physical motor-stop confirmation"
                    )
                journal.action(
                    now,
                    decision.phase.value,
                    "NOTIFY_SETPOINTS_STOP",
                    request_id=str(decision.notify_request_id),
                )
                response = runtime.call_notify(
                    int(policy["notify_remain_valid_ms"]),
                    float(policy["notify_service_timeout_s"]),
                )
                pending_notify_result = NotifyResult(
                    request_id=decision.notify_request_id,
                    timestamp_s=runtime.now(),
                    accepted=(
                        response is not None
                        and getattr(response, "accepted", False) is True
                    ),
                    link_acked=(
                        response is not None
                        and getattr(response, "link_acked", False) is True
                    ),
                    message=(
                        getattr(response, "message", "")
                        if response is not None
                        and isinstance(getattr(response, "message", ""), str)
                        else ""
                    ),
                )
                journal.action(
                    runtime.now(),
                    decision.phase.value,
                    "NOTIFY_SETPOINTS_STOP_RESULT",
                    request_id=str(decision.notify_request_id),
                    result=_response_dict(response),
                )

            if (
                decision.phase is PropsOffPhase.PRIORITY_CLEANUP
                and not decision.request_notify
                and not physical_stop_confirmed
            ):
                physical_stop_confirmed = confirm_exact_phrase_while_spinning(
                    runtime,
                    str(policy["motor_stop_confirmation_phrase"]),
                    prompt=(
                        "Automatic disarm, two fresh armed-clear Status samples, "
                        "five actual motor-ratio zeros, and three host queue zeros "
                        "are confirmed. Visually and audibly inspect the secured "
                        "propellers-off aircraft before priority cleanup."
                    ),
                    timeout_s=float(policy["preflight_timeout_s"]),
                    spin_period_s=float(policy["spin_period_s"]),
                    input_fn=input_fn,
                )
                journal.event(
                    runtime.now(),
                    decision.phase.value,
                    "OPERATOR_PHYSICAL_STOP_CONFIRMATION",
                    {"confirmed": physical_stop_confirmed},
                )
                if not physical_stop_confirmed:
                    raise RuntimeError(
                        "operator did not confirm physical motor stop"
                    )
                confirmation_boundary = runtime.now()
                ground_report = confirm_fresh_ground_windows(
                    runtime,
                    policy=policy,
                    boundary_s=confirmation_boundary,
                )
                journal.event(
                    runtime.now(),
                    decision.phase.value,
                    "POST_INSPECTION_GROUND_WINDOWS",
                    ground_report,
                )

            runtime.spin_once(float(policy["spin_period_s"]))
            status, motor, queue = _current_runtime_evidence(
                runtime, policy=policy, allow_armed=True
            )
            motor_report = (
                None
                if stop_motor_marker is None
                else runtime.motor_zero_report(stop_motor_marker, runtime.now())
            )
            decision = controller.step(
                now_s=runtime.now(),
                status=status,
                motor=motor,
                queue=queue,
                stop_request_marker=stop_request_marker,
                motor_zero_report=motor_report,
                arm_result=pending_arm_result,
                stop_disarm_result=pending_stop_result,
                notify_result=pending_notify_result,
            )
            pending_arm_result = None
            pending_stop_result = None
            pending_notify_result = None
            stop_request_marker = None
            _record_decision(journal, runtime.now(), decision)
    except BaseException as exc:
        primary_failure = f"{type(exc).__name__}: {exc}"
        cleanup_failures: list[str] = []
        try:
            runtime.close_full_state_stream()
        except BaseException as close_exc:
            cleanup_failures.append(
                f"stream close failed: {type(close_exc).__name__}: {close_exc}"
            )
        try:
            journal.event(
                runtime.now(),
                "STOP_UNCONFIRMED" if arm_attempted else "SAFE_ABORTED",
                "FAIL_CLOSED_EXCEPTION",
                {"error": primary_failure},
            )
        except BaseException as journal_exc:
            cleanup_failures.append(
                f"failure journal write failed: {type(journal_exc).__name__}: "
                f"{journal_exc}"
            )
        if arm_attempted and not stop_called:
            def cleanup_boundary() -> None:
                nonlocal stop_called
                # Latch the single cleanup attempt before any evidence helper
                # that might itself fail.  Marker failure must not prevent the
                # actual Arm(false) service call.
                stop_called = True
                try:
                    runtime.mark_motor_zero_request(runtime.now())
                except BaseException as marker_exc:
                    cleanup_failures.append(
                        "cleanup marker failed: "
                        f"{type(marker_exc).__name__}: {marker_exc}"
                    )

            try:
                response = runtime.call_arm(
                    False,
                    float(policy["stop_disarm_service_timeout_s"]),
                    before_call=cleanup_boundary,
                )
                try:
                    journal.action(
                        runtime.now(),
                        "STOP_UNCONFIRMED",
                        "EXCEPTION_ATOMIC_ARM_FALSE_RESULT",
                        result=_response_dict(response),
                    )
                except BaseException as journal_exc:
                    cleanup_failures.append(
                        "cleanup result journal failed: "
                        f"{type(journal_exc).__name__}: {journal_exc}"
                    )
            except BaseException as cleanup_exc:
                cleanup_failures.append(
                    f"fallback disarm failed: {type(cleanup_exc).__name__}: "
                    f"{cleanup_exc}"
                )
                try:
                    journal.event(
                        runtime.now(),
                        "STOP_UNCONFIRMED",
                        "EXCEPTION_DISARM_CALL_FAILED",
                        {"error": repr(cleanup_exc)},
                    )
                except BaseException as journal_exc:
                    cleanup_failures.append(
                        "cleanup failure journal failed: "
                        f"{type(journal_exc).__name__}: {journal_exc}"
                    )
        failure = " | ".join([primary_failure, *cleanup_failures])

    phase = (
        terminal.phase.value
        if terminal is not None
        else ("STOP_UNCONFIRMED" if arm_attempted else "SAFE_ABORTED")
    )
    passed = bool(
        terminal is not None
        and terminal.phase is PropsOffPhase.FINISHED
        and terminal.finished
        and stream_publish_count == int(policy["stream_sample_count"])
        and physical_stop_confirmed
        and final_recording_gate_passed
    )
    return {
        "passed": passed,
        "final_phase": phase,
        "failure": failure,
        "stream_publish_count": stream_publish_count,
        "arm_attempted": arm_attempted,
        "atomic_disarm_call_count": int(stop_called),
        "physical_motor_stop_confirmed": physical_stop_confirmed,
        "notify_completed": bool(
            terminal is not None and terminal.phase is PropsOffPhase.FINISHED
        ),
        "final_recording_gate_passed": final_recording_gate_passed,
        "required_operator_action": (
            "none; leave aircraft disarmed and disconnect battery"
            if passed
            else (
                "IMMEDIATELY DISCONNECT THE SELECTED AIRCRAFT BATTERY; "
                "do not rely on radio recovery"
                if arm_attempted
                else "do not arm; correct preflight failure"
            )
        ),
    }


class TrialRunLock:
    def __init__(self, trial_root: Path) -> None:
        self.path = trial_root.resolve() / LIVE_LOCK_FILE
        self.owner = f"pid={os.getpid()} started={time.time_ns()}\n"

    def __enter__(self) -> "TrialRunLock":
        try:
            descriptor = os.open(
                self.path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600
            )
        except FileExistsError as exc:
            raise FileExistsError(
                f"another props-off adapter owns {self.path}"
            ) from exc
        with os.fdopen(descriptor, "w", encoding="utf-8") as stream:
            stream.write(self.owner)
            stream.flush()
            os.fsync(stream.fileno())
        return self

    def __exit__(self, exc_type: Any, exc: Any, traceback: Any) -> None:
        try:
            if self.path.read_text(encoding="utf-8") == self.owner:
                self.path.unlink()
        except FileNotFoundError:
            pass


def _parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Stage 2B single-aircraft props-off validation. This is not B001 "
            "and has no takeoff, landing, broadcast, or radio-loss path."
        )
    )
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        "--dry-run",
        action="store_true",
        help="Pure offline harness simulation (default; no ROS imports or I/O).",
    )
    mode.add_argument(
        "--preflight-only",
        action="store_true",
        help=(
            "Live read-only proof; never creates FullState publisher or Arm/notify client."
        ),
    )
    mode.add_argument(
        "--execute",
        action="store_true",
        help="Run only the bounded propellers-off validation after exact prompts.",
    )
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--robot", choices=ROBOT_NAMES, default="nokov1")
    parser.add_argument("--experiment-id", default="stage2b_props_off_001")
    parser.add_argument("--trial-id", default="preflight_001")
    parser.add_argument("--rosbag-manifest", type=Path, default=None)
    parser.add_argument("--output-dir", type=Path, default=None)
    return parser.parse_args(argv)


def _load_yaml(path: Path) -> dict[str, Any]:
    resolved = path.expanduser().resolve()
    content = yaml.safe_load(resolved.read_text(encoding="utf-8"))
    if not isinstance(content, dict):
        raise ValueError(f"invalid YAML mapping: {resolved}")
    return content


def _live_static_validation(
    config: Mapping[str, Any], config_path: Path, robot_name: str
) -> tuple[dict[str, Any], dict[str, Any]]:
    from hover_tests.identification.cmd_full_state_identification import (
        validate_config,
        validate_stage2b_props_off_configs,
        validate_stage2b_server_safety_overlay,
    )

    validate_config(config)
    validate_stage2b_props_off_configs(config)
    validate_stage2b_server_safety_overlay(config)
    policy = load_props_off_policy(config)
    motor_contract = load_motor_evidence_contract(config, robot_name)
    required_topic_types_for_robot(config, robot_name)
    firmware_report = validate_firmware_readback_evidence(config, robot_name)
    if not firmware_report["passed"]:
        raise ValueError(
            "firmware readback archive failed: "
            + "; ".join(firmware_report["failures"])
        )
    return policy, {"motor_contract": motor_contract, "firmware": firmware_report}


def _read_manifest(path: Optional[Path]) -> tuple[Path, dict[str, Any]]:
    if path is None:
        raise ValueError("--rosbag-manifest is required for live preflight/execute")
    resolved = path.expanduser().resolve()
    content = json.loads(resolved.read_text(encoding="utf-8"))
    if not isinstance(content, dict):
        raise ValueError("rosbag manifest must be a JSON mapping")
    return resolved, content


def main(
    argv: Optional[Sequence[str]] = None,
    *,
    runtime_factory: Callable[..., PropsOffRuntime] = RclpyPropsOffRuntime,
    input_fn: Callable[[str], str] = input,
) -> int:
    args = _parse_args(argv)
    config_path = args.config.expanduser().resolve()
    config = _load_yaml(config_path)
    policy = load_props_off_policy(config)
    harness_config = harness_config_from_policy(policy, args.robot)

    if not args.preflight_only and not args.execute:
        destination, summary = write_dry_run_evidence(
            harness_config,
            experiment_id=args.experiment_id,
            trial_id=args.trial_id,
            output_dir=args.output_dir,
        )
        passed = summary["simulation"]["passed"] is True
        print(
            f"Props-off offline dry-run {'PASSED' if passed else 'FAILED'}: "
            f"{destination}"
        )
        print(
            "No ROS node, radio, publisher, client, arm, disarm, or notify "
            "operation was created. B001 remains blocked."
        )
        return 0 if passed else 2

    # This incident latch is intentionally checked before graph inspection,
    # ROS imports, runtime construction, radio access, or evidence-directory
    # mutation.  Read-only preflight remains available while hardware execute
    # is locked.
    if args.execute and policy["execute_enabled"] is not True:
        print(
            "Props-off hardware execute is BLOCKED: "
            + str(policy["execute_block_reason"])
        )
        print("No ROS node, radio connection, publisher, or arm client was created.")
        return 2

    policy, static = _live_static_validation(config, config_path, args.robot)
    manifest_path, manifest = _read_manifest(args.rosbag_manifest)
    trial_root = manifest_path.parent.resolve()
    if args.output_dir is not None and args.output_dir.expanduser().resolve() != trial_root:
        raise ValueError(
            "live props-off output must be the rosbag manifest trial directory"
        )

    from hover_tests.identification.cmd_full_state_identification import (
        inspect_ros_graph,
    )

    # This helper is read-only and destroys its audit node before runtime setup.
    graph = inspect_ros_graph(config, args.robot)
    runtime: Optional[PropsOffRuntime] = None
    journal: Optional[EvidenceJournal] = None
    summary: dict[str, Any] = {
        "schema_version": 1,
        "scope": "single_aircraft_props_off_only",
        "b001_released": False,
        "mode": "execute" if args.execute else "preflight_only",
        "robot_name": args.robot,
        "experiment_id": args.experiment_id,
        "trial_id": args.trial_id,
        "config_path": str(config_path),
        "manifest_path": str(manifest_path),
        "graph": graph,
        "firmware_evidence": static["firmware"],
    }
    exit_code = 2
    with TrialRunLock(trial_root):
        journal = EvidenceJournal(trial_root)
        try:
            runtime = runtime_factory(
                config=config,
                config_path=config_path,
                experiment_id=args.experiment_id,
                trial_id=args.trial_id,
                robot_name=args.robot,
                output_dir=trial_root,
            )
            report, inputs = collect_live_preflight(
                runtime,
                graph=graph,
                manifest=manifest,
                manifest_path=manifest_path,
                config=config,
                config_path=config_path,
                policy=policy,
                robot_name=args.robot,
                experiment_id=args.experiment_id,
                trial_id=args.trial_id,
                motor_contract=static["motor_contract"],
                firmware_report=static["firmware"],
                timeout_s=float(policy["preflight_timeout_s"]),
            )
            summary["preflight"] = {
                "passed": report.passed,
                "failures": list(report.failures),
                "details": report.details,
            }
            journal.event(
                runtime.now(),
                "PRECHECK",
                "LIVE_PREFLIGHT_RESULT",
                summary["preflight"],
            )
            if not report.passed:
                summary["passed"] = False
                summary["final_phase"] = "SAFE_ABORTED"
                summary["required_operator_action"] = (
                    "do not arm; correct every preflight failure"
                )
            elif args.preflight_only:
                if report.hold_reference is None:
                    raise RuntimeError(
                        "passing read-only preflight lacks a hold reference"
                    )
                runtime.record_event(
                    "PROPS_OFF_PREFLIGHT_ONLY_PASSED",
                    {
                        "robot_name": args.robot,
                        "no_control_interfaces_created": True,
                    },
                )
                runtime.record_command_evidence(
                    report.hold_reference, harness_config.stream_duration_s
                )
                summary["passed"] = True
                summary["final_phase"] = "PREFLIGHT_ONLY_PASSED"
                summary["flight_interfaces_created"] = False
                summary["arm_service_called"] = False
                summary["note"] = (
                    "read-only preflight passed; start a fresh trial/rosbag before execute"
                )
                exit_code = 0
            else:
                confirmed = confirm_exact_phrase(
                    str(policy["execute_confirmation_phrase"]),
                    prompt=(
                        f"PROPS-OFF ONLY for {args.robot}: remove every propeller, "
                        "mechanically secure the airframe, power only the selected "
                        "aircraft, and keep one hand ready to disconnect its battery."
                    ),
                    input_fn=input_fn,
                )
                journal.event(
                    runtime.now(),
                    "PRECHECK",
                    "OPERATOR_EXECUTE_CONFIRMATION",
                    {"confirmed": confirmed},
                )
                if not confirmed:
                    summary["passed"] = False
                    summary["final_phase"] = "SAFE_ABORTED"
                    summary["required_operator_action"] = "no arm was attempted"
                else:
                    # The prompt can take arbitrarily long. Rebuild every fresh
                    # window and re-query server/URI/firmware values on this
                    # runtime node/context, still before any flight entity exists.
                    graph, report, inputs = (
                        post_prompt_revalidate_and_create_interfaces(
                            runtime,
                            manifest=manifest,
                            manifest_path=manifest_path,
                            config=config,
                            config_path=config_path,
                            policy=policy,
                            robot_name=args.robot,
                            experiment_id=args.experiment_id,
                            trial_id=args.trial_id,
                            motor_contract=static["motor_contract"],
                            firmware_report=static["firmware"],
                        )
                    )
                    summary["post_prompt_graph"] = graph
                    summary["flight_interfaces_created"] = bool(
                        getattr(runtime, "flight_interfaces_created", False)
                    )
                    summary["post_prompt_preflight"] = {
                        "passed": report.passed,
                        "failures": list(report.failures),
                        "details": report.details,
                    }
                    if not report.passed:
                        summary["passed"] = False
                        summary["final_phase"] = "SAFE_ABORTED"
                        summary["required_operator_action"] = (
                            "no arm was attempted; preflight became invalid"
                        )
                    else:
                        sequence_summary = execute_props_off_sequence(
                            runtime,
                            policy=policy,
                            preflight_inputs=inputs,
                            preflight_report=report,
                            experiment_id=args.experiment_id,
                            trial_id=args.trial_id,
                            journal=journal,
                            input_fn=input_fn,
                        )
                        summary.update(sequence_summary)
                        exit_code = 0 if sequence_summary["passed"] else 3
        except BaseException as exc:
            flight_interfaces_created = bool(
                runtime is not None
                and getattr(runtime, "flight_interfaces_created", False)
            )
            summary.update(
                {
                    "passed": False,
                    "final_phase": (
                        "STOP_UNCONFIRMED"
                        if args.execute and flight_interfaces_created
                        else "SAFE_ABORTED"
                    ),
                    "unhandled_error": f"{type(exc).__name__}: {exc}",
                    "required_operator_action": (
                        "IMMEDIATELY DISCONNECT THE SELECTED AIRCRAFT BATTERY"
                        if args.execute and flight_interfaces_created
                        else "do not arm"
                    ),
                    "flight_interfaces_created": flight_interfaces_created,
                }
            )
            exit_code = 3 if args.execute else 2
        finally:
            close_error = None
            flight_interfaces_created = bool(
                runtime is not None
                and getattr(runtime, "flight_interfaces_created", False)
            )
            if runtime is not None:
                try:
                    runtime.close()
                except BaseException as exc:
                    close_error = repr(exc)
                    summary["passed"] = False
                    summary["recorder_close_error"] = close_error
                    exit_code = max(exit_code, 3 if args.execute else 2)
            summary["completed_at_unix_s"] = time.time()
            summary["evidence_semantics"] = {
                "motor_actual_zero": (
                    "firmware-to-driver ratio zero; not physical RPM/current"
                ),
                "live_firmware": (
                    "ROS parameters came from this isolated server startup's direct "
                    "CRTP query-all readback; the static manifest anchors approved UID/source"
                ),
                "broadcast_control": "never used; /all control is disabled",
                "radio_loss_injection": "not implemented or executed in this run",
            }
            try:
                journal.finish(summary)
            except BaseException as exc:
                summary["passed"] = False
                summary["evidence_write_error"] = repr(exc)
                summary["required_operator_action"] = (
                    "IMMEDIATELY DISCONNECT THE SELECTED AIRCRAFT BATTERY"
                    if args.execute and flight_interfaces_created
                    else "do not arm; evidence finalization failed"
                )
                exit_code = max(exit_code, 3 if args.execute else 2)
                try:
                    journal.close_without_summary()
                except BaseException:
                    pass
                print(
                    f"ERROR: props-off evidence finalization failed: {exc!r}",
                    file=sys.stderr,
                )
                print(summary["required_operator_action"], file=sys.stderr)

    print(f"Props-off evidence: {trial_root / LIVE_SUMMARY_FILE}")
    if summary.get("passed"):
        print("Props-off validation passed. This does not release B001.")
    else:
        print(summary.get("required_operator_action", "Props-off validation failed."))
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
