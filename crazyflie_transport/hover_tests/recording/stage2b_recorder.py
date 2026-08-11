#!/usr/bin/env python3
"""Stage 2B command-stream extensions for the transport recorder.

Raw ROS messages and Status samples are never filtered here.  Placeholder or
otherwise invalid Status samples are identified by the offline analysis so the
original evidence remains available.
"""

from __future__ import annotations

import json
import math
import time
from pathlib import Path
from typing import Any, Iterable, Mapping, Optional

from crazyflie_interfaces.msg import FullState, LogDataGeneric

from hover_tests.recording.transport_experiment_recorder import (
    ROBOT_NAMES,
    TransportExperimentRecorder,
    ros_time_seconds,
    stamp_seconds,
)
from hover_tests.recording.motor_evidence import (
    MOTOR_LOG_VARIABLES,
    MotorEvidenceCollector,
    MotorEvidenceMarker,
    MotorZeroEvidenceReport,
    load_motor_evidence_contract,
)


FULL_STATE_COMMAND_FIELDS = (
    "experiment_id", "trial_id", "robot_name", "logical_id", "uri",
    "profile_id", "segment_id", "stream_sequence", "phase",
    "generation_ros_sec", "generation_monotonic_sec",
    "publish_before_ros_sec", "publish_before_monotonic_sec",
    "publish_return_ros_sec", "publish_return_monotonic_sec",
    "publish_call_elapsed_s", "header_stamp_sec", "frame_id",
    "position_x", "position_y", "position_z",
    "orientation_qx", "orientation_qy", "orientation_qz", "orientation_qw",
    "velocity_x", "velocity_y", "velocity_z",
    "angular_velocity_x", "angular_velocity_y", "angular_velocity_z",
    "acceleration_x", "acceleration_y", "acceleration_z",
    "reference_dt_s", "stream_target_hz", "stream_actual_dt_s",
    "stream_jitter_s",
)


CMD_FULL_STATE_TOPIC_FIELDS = (
    "experiment_id", "trial_id", "robot_name", "logical_id", "uri", "phase",
    "topic", "receive_ros_sec", "receive_monotonic_sec", "header_stamp_sec",
    "frame_id", "position_x", "position_y", "position_z",
    "orientation_qx", "orientation_qy", "orientation_qz", "orientation_qw",
    "velocity_x", "velocity_y", "velocity_z",
    "angular_velocity_x", "angular_velocity_y", "angular_velocity_z",
    "acceleration_x", "acceleration_y", "acceleration_z",
)


MOTOR_OUTPUT_FIELDS = (
    "experiment_id", "trial_id", "robot_name", "phase", "topic",
    "receive_ros_sec", "receive_monotonic_sec", "firmware_timestamp_ms",
    "local_sequence", "value_count",
    "motor_m1", "motor_m2", "motor_m3", "motor_m4",
    "motor_m1req", "motor_m2req", "motor_m3req", "motor_m4req",
    "valid", "actual_outputs_all_zero", "requested_outputs_all_zero",
    "error", "variables_in_value_order",
)


STAGE2B_STREAM_FIELDS = {
    "full_state_commands": FULL_STATE_COMMAND_FIELDS,
    "cmd_full_state_topic": CMD_FULL_STATE_TOPIC_FIELDS,
    "motor_outputs": MOTOR_OUTPUT_FIELDS,
}

CRTP_SCALED_INT16_LIMIT = 32.767


def validate_full_state_message(
    message: FullState,
    *,
    quaternion_norm_tolerance: float = 1e-3,
) -> None:
    """Reject values the local callback/CRTP encoder does not validate safely."""

    values = full_state_values(message)
    numeric_keys = tuple(key for key in values if key not in ("frame_id",))
    for key in numeric_keys:
        value = float(values[key])
        if not math.isfinite(value):
            raise ValueError(f"FullState {key} must be finite")
    for prefix in ("position", "velocity", "acceleration", "angular_velocity"):
        for axis in ("x", "y", "z"):
            key = f"{prefix}_{axis}"
            if abs(float(values[key])) > CRTP_SCALED_INT16_LIMIT:
                raise ValueError(
                    f"FullState {key} exceeds CRTP int16 milliscale range"
                )
    quaternion = tuple(
        float(values[f"orientation_q{axis}"]) for axis in ("x", "y", "z", "w")
    )
    norm = math.sqrt(sum(value * value for value in quaternion))
    if abs(norm - 1.0) > float(quaternion_norm_tolerance):
        raise ValueError(f"FullState quaternion norm {norm:.6f} is not unit length")


def full_state_values(message: FullState) -> dict[str, Any]:
    """Copy a FullState message into primitive values for asynchronous writing."""

    return {
        "header_stamp_sec": stamp_seconds(message.header.stamp),
        "frame_id": message.header.frame_id,
        "position_x": message.pose.position.x,
        "position_y": message.pose.position.y,
        "position_z": message.pose.position.z,
        "orientation_qx": message.pose.orientation.x,
        "orientation_qy": message.pose.orientation.y,
        "orientation_qz": message.pose.orientation.z,
        "orientation_qw": message.pose.orientation.w,
        "velocity_x": message.twist.linear.x,
        "velocity_y": message.twist.linear.y,
        "velocity_z": message.twist.linear.z,
        "angular_velocity_x": message.twist.angular.x,
        "angular_velocity_y": message.twist.angular.y,
        "angular_velocity_z": message.twist.angular.z,
        "acceleration_x": message.acc.x,
        "acceleration_y": message.acc.y,
        "acceleration_z": message.acc.z,
    }


def reference_sample_to_full_state(
    sample: Any,
    *,
    header_stamp_sec: float,
    frame_id: str = "world",
) -> FullState:
    """Map one pure reference sample into the exact ROS message schema."""

    if not math.isfinite(float(header_stamp_sec)) or header_stamp_sec < 0.0:
        raise ValueError("header_stamp_sec must be a finite non-negative value")
    message = FullState()
    seconds = int(math.floor(header_stamp_sec))
    nanoseconds = int(round((float(header_stamp_sec) - seconds) * 1e9))
    if nanoseconds >= 1_000_000_000:
        seconds += 1
        nanoseconds -= 1_000_000_000
    message.header.stamp.sec = seconds
    message.header.stamp.nanosec = nanoseconds
    message.header.frame_id = str(frame_id)
    message.pose.position.x, message.pose.position.y, message.pose.position.z = sample.position
    (
        message.pose.orientation.x,
        message.pose.orientation.y,
        message.pose.orientation.z,
        message.pose.orientation.w,
    ) = sample.orientation
    message.twist.linear.x, message.twist.linear.y, message.twist.linear.z = sample.velocity
    (
        message.twist.angular.x,
        message.twist.angular.y,
        message.twist.angular.z,
    ) = sample.angular_velocity
    message.acc.x, message.acc.y, message.acc.z = sample.acceleration
    validate_full_state_message(message)
    return message


class Stage2BRecorder(TransportExperimentRecorder):
    """Transport recorder plus generated/observed FullState streams."""

    def __init__(
        self,
        node,
        config: Mapping[str, Any],
        config_path: Path,
        experiment_id: str,
        trial_id: str,
        robot_name: str,
        output_dir: Optional[Path] = None,
    ) -> None:
        if robot_name not in ROBOT_NAMES:
            raise ValueError(f"Unknown Stage 2B robot: {robot_name}")
        self.robot_name = robot_name
        # Validate the fixed generic-log value order before any output files or
        # ROS subscriptions are created. Only the selected aircraft is bound.
        self.motor_evidence_contract = load_motor_evidence_contract(
            config, robot_name
        )
        self.motor_evidence_collector = MotorEvidenceCollector(
            self.motor_evidence_contract
        )
        super().__init__(
            node,
            config,
            config_path,
            experiment_id,
            trial_id,
            "cmd_full_state_identification",
            output_dir,
            extra_stream_fields=STAGE2B_STREAM_FIELDS,
            allow_existing_output_dir=True,
            config_snapshot_name="cmd_full_state_identification.yaml",
            # The companion rosbag recorder already snapshots the audited
            # selected-only Stage 2B YAML.  Copying the generic three-aircraft
            # YAML here would create contradictory identity evidence.
            write_generic_crazyflies_snapshot=False,
        )
        topics = config["topics"]["cmd_full_state"]
        self._cmd_full_state_subscriptions = []
        for name in ROBOT_NAMES:
            self._cmd_full_state_subscriptions.append(
                node.create_subscription(
                    FullState,
                    topics[name],
                    lambda message, selected=name: self._cmd_full_state_callback(
                        selected, message
                    ),
                    10,
                )
            )
        self._motor_output_subscription = node.create_subscription(
            LogDataGeneric,
            self.motor_evidence_contract["topic"],
            self._motor_output_callback,
            10,
        )
        self._update_stage2b_metadata()

    def record_generated_command(
        self,
        message: FullState,
        *,
        profile_id: str,
        segment_id: str,
        stream_sequence: int,
        generation_ros_sec: float,
        generation_monotonic_sec: float,
        publish_before_ros_sec: float,
        publish_before_monotonic_sec: float,
        publish_return_ros_sec: float,
        publish_return_monotonic_sec: float,
        reference_dt_s: float,
        stream_target_hz: float,
        stream_actual_dt_s: Optional[float],
    ) -> None:
        validate_full_state_message(message)
        row = {
            "experiment_id": self.experiment_id,
            "trial_id": self.trial_id,
            "robot_name": self.robot_name,
            "logical_id": self.config["robots"][self.robot_name]["logical_id"],
            "uri": self.config["robots"][self.robot_name]["uri"],
            "profile_id": profile_id,
            "segment_id": segment_id,
            "stream_sequence": int(stream_sequence),
            "phase": self.phase,
            "generation_ros_sec": generation_ros_sec,
            "generation_monotonic_sec": generation_monotonic_sec,
            "publish_before_ros_sec": publish_before_ros_sec,
            "publish_before_monotonic_sec": publish_before_monotonic_sec,
            "publish_return_ros_sec": publish_return_ros_sec,
            "publish_return_monotonic_sec": publish_return_monotonic_sec,
            "publish_call_elapsed_s": (
                publish_return_monotonic_sec - publish_before_monotonic_sec
            ),
            "reference_dt_s": reference_dt_s,
            "stream_target_hz": stream_target_hz,
            "stream_actual_dt_s": stream_actual_dt_s,
            "stream_jitter_s": (
                stream_actual_dt_s - 1.0 / stream_target_hz
                if stream_actual_dt_s is not None else None
            ),
            **full_state_values(message),
        }
        self.writer.enqueue("full_state_commands", row)

    def _cmd_full_state_callback(self, name: str, message: FullState) -> None:
        now_ros = ros_time_seconds(self.node)
        now_mono = time.monotonic()
        row = {
            "experiment_id": self.experiment_id,
            "trial_id": self.trial_id,
            "robot_name": name,
            "logical_id": self.config["robots"][name]["logical_id"],
            "uri": self.config["robots"][name]["uri"],
            "phase": self.phase,
            "topic": self.config["topics"]["cmd_full_state"][name],
            "receive_ros_sec": now_ros,
            "receive_monotonic_sec": now_mono,
            **full_state_values(message),
        }
        self._callback_counts[f"{name}_cmd_full_state"] += 1
        self.writer.enqueue("cmd_full_state_topic", row)

    def _motor_output_callback(self, message: LogDataGeneric) -> None:
        now_ros = ros_time_seconds(self.node)
        now_mono = time.monotonic()
        sample = self.motor_evidence_collector.append_values(
            firmware_timestamp_ms=message.timestamp,
            values=message.values,
            receive_ros_sec=now_ros,
            receive_monotonic_sec=now_mono,
        )
        values = list(sample.values)
        named_values = {
            variable.replace(".", "_"): (
                values[index] if index < len(values) else None
            )
            for index, variable in enumerate(MOTOR_LOG_VARIABLES)
        }
        row = {
            "experiment_id": self.experiment_id,
            "trial_id": self.trial_id,
            "robot_name": self.robot_name,
            "phase": self.phase,
            "topic": self.motor_evidence_contract["topic"],
            "receive_ros_sec": sample.receive_ros_sec,
            "receive_monotonic_sec": sample.receive_monotonic_sec,
            "firmware_timestamp_ms": sample.firmware_timestamp_ms,
            "local_sequence": sample.local_sequence,
            "value_count": len(sample.values),
            "valid": sample.valid,
            "actual_outputs_all_zero": sample.actual_outputs_all_zero,
            "requested_outputs_all_zero": sample.requested_outputs_all_zero,
            "error": sample.error,
            "variables_in_value_order": list(MOTOR_LOG_VARIABLES),
            **named_values,
        }
        self._callback_counts[f"{self.robot_name}_motor_outputs"] += 1
        self.writer.enqueue("motor_outputs", row)

    def mark_motor_zero_request(
        self, request_monotonic_sec: Optional[float] = None
    ) -> MotorEvidenceMarker:
        """Mark the stop/disarm request boundary for a fresh zero window."""

        return self.motor_evidence_collector.mark_request(
            request_monotonic_sec=request_monotonic_sec
        )

    def motor_zero_report(
        self,
        marker: MotorEvidenceMarker,
        *,
        now_monotonic_sec: Optional[float] = None,
    ) -> MotorZeroEvidenceReport:
        """Return a fail-closed selected-aircraft actual-output verdict."""

        return self.motor_evidence_collector.zero_report(
            marker, now_monotonic_sec=now_monotonic_sec
        )

    def _update_stage2b_metadata(self) -> None:
        path = self.output_dir / "metadata.json"
        metadata = json.loads(path.read_text(encoding="utf-8"))
        metadata.update({
            "selected_robot": self.robot_name,
            "command_observation_semantics": (
                "ROS subscriber receive time is not firmware receive time"
            ),
            "status_recording_policy": (
                "raw samples retained; all-zero placeholders are flagged and excluded "
                "only by offline analysis"
            ),
            "firmware_reference_logging_enabled": False,
            "props_off_motor_logging": self.motor_evidence_contract,
            "props_off_motor_zero_semantics": (
                "pass gate uses only motor.m1..m4; motor.m1req..m4req are "
                "recorded diagnostics and may remain stale after disarm"
            ),
        })
        path.write_text(
            json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf-8"
        )


def self_test_rows(
    robot_name: str,
    config: Mapping[str, Any],
    samples: Iterable[Any],
) -> list[dict[str, Any]]:
    """Build deterministic dry-run rows without importing or starting Crazyswarm."""

    robot = config["robots"][robot_name]
    target_hz = float(config["stream"]["identification_single_hz"])
    rows = []
    for sample in samples:
        message = reference_sample_to_full_state(
            sample, header_stamp_sec=sample.time_s, frame_id="world"
        )
        actual_dt = (
            None if int(sample.stream_sequence) == 0 else sample.reference_dt_s
        )
        rows.append({
            "experiment_id": "dry_run",
            "trial_id": "recorder_self_test",
            "robot_name": robot_name,
            "logical_id": robot["logical_id"],
            "uri": robot["uri"],
            "profile_id": "dry_run_profile",
            "segment_id": sample.segment_id,
            "stream_sequence": sample.stream_sequence,
            "phase": sample.phase,
            "generation_ros_sec": sample.time_s,
            "generation_monotonic_sec": sample.time_s,
            "publish_before_ros_sec": sample.time_s,
            "publish_before_monotonic_sec": sample.time_s,
            "publish_return_ros_sec": sample.time_s,
            "publish_return_monotonic_sec": sample.time_s,
            "publish_call_elapsed_s": 0.0,
            "reference_dt_s": sample.reference_dt_s,
            "stream_target_hz": target_hz,
            "stream_actual_dt_s": actual_dt,
            "stream_jitter_s": (
                actual_dt - 1.0 / target_hz if actual_dt is not None else None
            ),
            **full_state_values(message),
        })
    return rows
