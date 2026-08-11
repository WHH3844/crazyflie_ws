#!/usr/bin/env python3
"""Non-blocking ROS/CSV recorder shared by transport flight experiments.

High-rate callbacks only copy primitive message fields and enqueue rows.  A
dedicated worker batches CSV writes and flushes at a configurable interval.
Event and command topics use ``std_msgs/msg/String`` containing JSON so that
the measurement layer does not require firmware or custom interface changes.
"""

from __future__ import annotations

import csv
import json
import queue
import shutil
import subprocess
import threading
import time
from collections import defaultdict
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any, Callable, Iterable, Mapping, Optional

import yaml
from crazyflie_interfaces.msg import Status
try:
    # The historical observer package was removed.  Keep timing capture when
    # its interface is installed, but do not make ordinary experiment logging
    # depend on a stale build/install artifact.
    from crazyflie_transport_interfaces.msg import TimingStats
except ImportError:  # clean workspaces intentionally have no custom interface
    TimingStats = None
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped
from motion_capture_tracking_interfaces.msg import NamedPoseArray
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String


RECORDER_VERSION = "1.2.0"
ROBOT_NAMES = ("nokov1", "nokov2", "nokov3")


PHASES = (
    "PRE_TAKEOFF",
    "TAKEOFF",
    "PRE_HOVER",
    "FORWARD_COMMAND",
    "FORWARD_MOTION",
    "GOAL_HOVER",
    "RETURN_COMMAND",
    "RETURN_MOTION",
    "FINAL_HOVER",
    "PRE_FULLSTATE_HOVER",
    "FULLSTATE_WARMUP",
    "PROFILE_HOLD_BEFORE",
    "PROFILE_RAMP_UP",
    "PROFILE_CONSTANT",
    "PROFILE_RAMP_DOWN",
    "PROFILE_HOLD_AFTER",
    "RECOVERY_HOLD",
    "LOW_LEVEL_DESCENT",
    "TOUCHDOWN_VERIFY",
    "STOP_DISARM",
    "GROUND_VERIFY",
    "PRIORITY_CLEANUP",
    # Historical Stage 2A/early Stage 2B phases remain readable.
    "EXIT_LOW_LEVEL",
    "LAND",
    "FINISHED",
    "ABORTED",
)


EVENT_FIELDS = (
    "ros_time_sec", "monotonic_time_sec", "experiment_id", "trial_id",
    "command_sequence", "phase", "event_type", "command_type", "relative",
    "target_dx", "target_dy", "target_dz", "command_duration_s",
    "command_call_before_ros_sec", "command_call_before_monotonic_sec",
    "command_return_ros_sec", "command_return_monotonic_sec",
    "command_call_elapsed_s", "details",
)

COMMAND_FIELDS = (
    "ros_time_sec", "monotonic_time_sec", "experiment_id", "trial_id",
    "command_sequence", "send_order", "phase", "command_type", "logical_id",
    "robot_name", "uri", "send_mode", "relative", "start_x", "start_y",
    "start_z", "target_x", "target_y", "target_z", "target_dx", "target_dy",
    "target_dz", "duration_s", "yaw_rad", "group_mask", "trajectory_id",
    "timescale", "reverse", "reference_scope", "reference_note",
    "trajectory_coefficients",
)

POSES_FIELDS = tuple(
    [
        "ros_time_sec", "monotonic_time_sec", "experiment_id", "trial_id",
        "phase", "header_time_sec", "header_frame_id", "header_dt_s",
        "receive_dt_s", "callback_execution_s", "all_names", "extra_poses",
    ]
    + [
        f"{name}_{field}"
        for name in ROBOT_NAMES
        for field in ("present", "x", "y", "z", "qx", "qy", "qz", "qw")
    ]
    + [
        "payload_present", "payload_x", "payload_y", "payload_z",
        "payload_qx", "payload_qy", "payload_qz", "payload_qw",
    ]
)

INDIVIDUAL_POSE_FIELDS = (
    "ros_time_sec", "monotonic_time_sec", "experiment_id", "trial_id",
    "phase", "robot_name", "topic", "header_time_sec", "header_frame_id",
    "message_age_s", "receive_dt_s", "receive_frequency_hz",
    "callback_execution_s", "x", "y", "z", "qx", "qy", "qz", "qw",
)

STATUS_FIELDS = (
    "ros_time_sec", "monotonic_time_sec", "experiment_id", "trial_id",
    "phase", "robot_name", "topic", "header_time_sec", "header_frame_id",
    "message_age_s", "receive_dt_s", "receive_frequency_hz",
    "callback_execution_s", "battery_voltage", "pm_state", "supervisor_info",
    "rssi", "num_rx_broadcast", "num_tx_broadcast", "num_rx_unicast",
    "num_tx_unicast", "latency_unicast_ms",
)

TIMING_FIELDS = (
    "ros_time_sec", "monotonic_time_sec", "experiment_id", "trial_id",
    "phase", "header_time_sec", "header_frame_id", "node_name",
    "callback_count", "callback_budget_ms", "mean_ms", "max_ms", "p95_ms",
    "p99_ms", "overrun_count", "publish_rate_hz", "input_age_ms",
    "callback_execution_s",
)

DIAGNOSTIC_FIELDS = (
    "ros_time_sec", "monotonic_time_sec", "experiment_id", "trial_id",
    "phase", "header_time_sec", "header_frame_id", "status_index", "level",
    "name", "message", "hardware_id", "values", "callback_execution_s",
)

QUEUE_STATS_FIELDS = (
    "ros_time_sec", "monotonic_time_sec", "experiment_id", "trial_id",
    "phase", "queue_size", "queue_capacity", "enqueued_total",
    "written_total", "drop_count_total", "drop_counts", "writer_error",
)


STREAM_FIELDS = {
    "events": EVENT_FIELDS,
    "commands": COMMAND_FIELDS,
    "poses": POSES_FIELDS,
    "individual_poses": INDIVIDUAL_POSE_FIELDS,
    "status": STATUS_FIELDS,
    "timing": TIMING_FIELDS,
    "diagnostics": DIAGNOSTIC_FIELDS,
    "queue_stats": QUEUE_STATS_FIELDS,
}


def load_experiment_config(path: Path | str) -> dict[str, Any]:
    config_path = Path(path).expanduser().resolve()
    with config_path.open("r", encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    if not isinstance(config, dict):
        raise ValueError(f"Invalid experiment YAML: {config_path}")
    return config


def default_config_path() -> Path:
    return Path(__file__).resolve().parents[2] / "config" / "baseline_experiment.yaml"


def default_experiment_id(prefix: str) -> str:
    return f"{prefix}_{datetime.now().strftime('%Y%m%d_%H%M%S')}"


def ros_time_seconds(node) -> float:
    return node.get_clock().now().nanoseconds * 1e-9


def stamp_seconds(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _json_default(value: Any) -> Any:
    if hasattr(value, "item"):
        return value.item()
    return str(value)


def _csv_value(value: Any) -> Any:
    if isinstance(value, (dict, list, tuple)):
        return json.dumps(value, ensure_ascii=False, separators=(",", ":"), default=_json_default)
    if value is None:
        return ""
    return value


class AsyncCSVWriter:
    """Bounded queue plus independent batched CSV writer."""

    _SENTINEL = object()

    def __init__(
        self,
        output_dir: Path,
        stream_fields: Mapping[str, Iterable[str]],
        queue_capacity: int,
        batch_size: int,
        flush_interval_s: float,
    ) -> None:
        self.output_dir = output_dir
        self.stream_fields = {name: tuple(fields) for name, fields in stream_fields.items()}
        self.queue: queue.Queue = queue.Queue(maxsize=int(queue_capacity))
        self.queue_capacity = int(queue_capacity)
        self.batch_size = int(batch_size)
        self.flush_interval_s = float(flush_interval_s)
        self._lock = threading.Lock()
        self.drop_counts: defaultdict[str, int] = defaultdict(int)
        self.enqueued_total = 0
        self.written_total = 0
        self.error: Optional[str] = None
        self._closed = False
        self._thread = threading.Thread(target=self._run, name="transport_csv_writer", daemon=True)
        self._thread.start()

    @property
    def drop_count_total(self) -> int:
        with self._lock:
            return int(sum(self.drop_counts.values()))

    def enqueue(self, stream: str, row: Mapping[str, Any]) -> bool:
        if self._closed:
            return False
        try:
            self.queue.put_nowait((stream, dict(row)))
            with self._lock:
                self.enqueued_total += 1
            return True
        except queue.Full:
            with self._lock:
                self.drop_counts[stream] += 1
            return False

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return {
                "queue_size": self.queue.qsize(),
                "queue_capacity": self.queue_capacity,
                "enqueued_total": self.enqueued_total,
                "written_total": self.written_total,
                "drop_count_total": sum(self.drop_counts.values()),
                "drop_counts": dict(self.drop_counts),
                "writer_error": self.error or "",
            }

    def close(self, timeout_s: float = 20.0) -> None:
        if self._closed:
            return
        self._closed = True
        deadline = time.monotonic() + timeout_s
        while True:
            try:
                self.queue.put(self._SENTINEL, timeout=0.1)
                break
            except queue.Full:
                if time.monotonic() >= deadline:
                    raise RuntimeError("Timed out while closing transport CSV queue")
        self._thread.join(max(0.0, deadline - time.monotonic()))
        if self._thread.is_alive():
            raise RuntimeError("Transport CSV writer did not stop cleanly")
        if self.error:
            raise RuntimeError(f"Transport CSV writer failed: {self.error}")

    def _run(self) -> None:
        handles: dict[str, Any] = {}
        writers: dict[str, csv.DictWriter] = {}
        buffers: defaultdict[str, list[dict[str, Any]]] = defaultdict(list)
        last_flush = time.monotonic()
        try:
            for stream, fields in self.stream_fields.items():
                handle = (self.output_dir / f"{stream}.csv").open(
                    "w", newline="", encoding="utf-8"
                )
                writer = csv.DictWriter(handle, fieldnames=fields, extrasaction="ignore")
                writer.writeheader()
                handles[stream] = handle
                writers[stream] = writer

            stopping = False
            while not stopping:
                timeout = max(0.01, self.flush_interval_s - (time.monotonic() - last_flush))
                try:
                    item = self.queue.get(timeout=timeout)
                except queue.Empty:
                    item = None

                if item is self._SENTINEL:
                    stopping = True
                    self.queue.task_done()
                elif item is not None:
                    stream, row = item
                    buffers[stream].append({key: _csv_value(value) for key, value in row.items()})
                    self.queue.task_done()

                buffered_count = sum(len(rows) for rows in buffers.values())
                flush_due = time.monotonic() - last_flush >= self.flush_interval_s
                if buffered_count >= self.batch_size or flush_due or stopping:
                    wrote = 0
                    for stream, rows in buffers.items():
                        if rows:
                            writers[stream].writerows(rows)
                            wrote += len(rows)
                            rows.clear()
                    if flush_due or stopping:
                        for handle in handles.values():
                            handle.flush()
                        last_flush = time.monotonic()
                    with self._lock:
                        self.written_total += wrote
        except Exception as exc:  # propagated by close()
            with self._lock:
                self.error = repr(exc)
        finally:
            for handle in handles.values():
                try:
                    handle.flush()
                    handle.close()
                except Exception:
                    pass


@dataclass(frozen=True)
class CommandReference:
    command_type: str
    relative: bool
    duration_s: float
    yaw_rad: float = 0.0
    group_mask: int = 0
    send_mode: str = "broadcast"
    trajectory_id: Optional[int] = None
    timescale: Optional[float] = None
    reverse: Optional[bool] = None
    reference_scope: str = "endpoints_and_duration_only"
    reference_note: str = (
        "Firmware internal instantaneous setpoint is not recorded; this row preserves "
        "the command start, endpoint and duration only."
    )
    trajectory_coefficients: Optional[Mapping[str, Any]] = None


class TransportExperimentRecorder:
    """ROS subscriptions, event publishers and asynchronous experiment files."""

    def __init__(
        self,
        node,
        config: Mapping[str, Any],
        config_path: Path,
        experiment_id: str,
        trial_id: str,
        experiment_kind: str,
        output_dir: Optional[Path] = None,
        *,
        extra_stream_fields: Optional[Mapping[str, Iterable[str]]] = None,
        allow_existing_output_dir: bool = False,
        config_snapshot_name: str = "baseline_experiment.yaml",
        write_generic_crazyflies_snapshot: bool = True,
    ) -> None:
        self.node = node
        self.config = dict(config)
        self.config_path = Path(config_path).resolve()
        self.experiment_id = str(experiment_id)
        self.trial_id = str(trial_id)
        self.experiment_kind = str(experiment_kind)
        self.config_snapshot_name = str(config_snapshot_name)
        self.write_generic_crazyflies_snapshot = bool(
            write_generic_crazyflies_snapshot
        )
        self.phase = "PRE_TAKEOFF"
        self.command_sequence = 0
        self._phase_lock = threading.Lock()
        self._last_poses_header: Optional[float] = None
        self._last_poses_receive: Optional[float] = None
        self._last_individual_receive: dict[str, float] = {}
        self._last_status_receive: dict[str, float] = {}
        self._callback_counts: defaultdict[str, int] = defaultdict(int)

        recording_cfg = config["recording"]
        if output_dir is None:
            root = Path(recording_cfg["output_root"])
            if not root.is_absolute():
                root = Path(__file__).resolve().parents[2] / root
            output_dir = root / self.experiment_id / self.trial_id
        self.output_dir = Path(output_dir).expanduser().resolve()
        stream_fields = dict(STREAM_FIELDS)
        for stream, fields in dict(extra_stream_fields or {}).items():
            if stream in stream_fields:
                raise ValueError(f"Duplicate recorder stream: {stream}")
            stream_fields[str(stream)] = tuple(fields)
        if allow_existing_output_dir:
            self.output_dir.mkdir(parents=True, exist_ok=True)
            conflicts = [
                self.output_dir / f"{stream}.csv"
                for stream in stream_fields
                if (self.output_dir / f"{stream}.csv").exists()
            ]
            conflicts.extend(
                path for path in (
                    self.output_dir / "metadata.json",
                    self.output_dir / "recorder_summary.json",
                ) if path.exists()
            )
            if conflicts:
                names = ", ".join(sorted(path.name for path in conflicts))
                raise FileExistsError(
                    f"Trial output already contains recorder data: {names}"
                )
        else:
            self.output_dir.mkdir(parents=True, exist_ok=False)

        self.writer = AsyncCSVWriter(
            self.output_dir,
            stream_fields,
            queue_capacity=int(recording_cfg["queue_capacity"]),
            batch_size=int(recording_cfg["batch_size"]),
            flush_interval_s=float(recording_cfg["flush_interval_s"]),
        )

        topics = config["topics"]
        self.events_publisher = node.create_publisher(String, topics["events"], 10)
        self.commands_publisher = node.create_publisher(String, topics["commands"], 10)
        self._subscriptions = [
            node.create_subscription(
                NamedPoseArray, topics["poses"], self._poses_callback, qos_profile_sensor_data
            ),
            node.create_subscription(
                DiagnosticArray, topics["diagnostics"], self._diagnostics_callback, 10
            ),
        ]
        if TimingStats is not None:
            self._subscriptions.append(
                node.create_subscription(
                    TimingStats, topics["timing"], self._timing_callback, 10
                )
            )
        for robot_name in ROBOT_NAMES:
            self._subscriptions.append(
                node.create_subscription(
                    PoseStamped,
                    topics["individual_poses"][robot_name],
                    lambda msg, name=robot_name: self._individual_pose_callback(name, msg),
                    10,
                )
            )
            self._subscriptions.append(
                node.create_subscription(
                    Status,
                    topics["status"][robot_name],
                    lambda msg, name=robot_name: self._status_callback(name, msg),
                    10,
                )
            )

        stats_period = float(recording_cfg["queue_stats_period_s"])
        self._stats_timer = node.create_timer(stats_period, self._queue_stats_callback)
        self._write_metadata()
        self.record_event("RECORDER_STARTED", details={"version": RECORDER_VERSION})

    def _base(self) -> dict[str, Any]:
        return {
            "ros_time_sec": ros_time_seconds(self.node),
            "monotonic_time_sec": time.monotonic(),
            "experiment_id": self.experiment_id,
            "trial_id": self.trial_id,
            "phase": self.phase,
        }

    def set_phase(self, phase: str, details: Optional[Mapping[str, Any]] = None) -> None:
        if phase not in PHASES:
            raise ValueError(f"Unknown experiment phase: {phase}")
        with self._phase_lock:
            previous = self.phase
            self.phase = phase
        self.record_event(
            "PHASE_CHANGED",
            details={"previous_phase": previous, "new_phase": phase, **dict(details or {})},
        )

    def next_command_sequence(self) -> int:
        self.command_sequence += 1
        return self.command_sequence

    def record_event(
        self,
        event_type: str,
        command_type: str = "",
        relative: Optional[bool] = None,
        target_delta: Optional[Iterable[float]] = None,
        command_duration_s: Optional[float] = None,
        command_sequence: Optional[int] = None,
        before_ros: Optional[float] = None,
        before_monotonic: Optional[float] = None,
        return_ros: Optional[float] = None,
        return_monotonic: Optional[float] = None,
        details: Optional[Mapping[str, Any] | str] = None,
    ) -> dict[str, Any]:
        delta = list(target_delta or (None, None, None))
        row = {
            **self._base(),
            "command_sequence": self.command_sequence if command_sequence is None else command_sequence,
            "event_type": event_type,
            "command_type": command_type,
            "relative": relative,
            "target_dx": delta[0],
            "target_dy": delta[1],
            "target_dz": delta[2],
            "command_duration_s": command_duration_s,
            "command_call_before_ros_sec": before_ros,
            "command_call_before_monotonic_sec": before_monotonic,
            "command_return_ros_sec": return_ros,
            "command_return_monotonic_sec": return_monotonic,
            "command_call_elapsed_s": (
                return_monotonic - before_monotonic
                if return_monotonic is not None and before_monotonic is not None
                else None
            ),
            "details": details or {},
        }
        self.writer.enqueue("events", row)
        message = String()
        message.data = json.dumps(row, ensure_ascii=False, separators=(",", ":"), default=_json_default)
        self.events_publisher.publish(message)
        return row

    def timed_call(
        self,
        command_type: str,
        callback: Callable[[], Any],
        *,
        relative: Optional[bool] = None,
        target_delta: Optional[Iterable[float]] = None,
        duration_s: Optional[float] = None,
        command_sequence: Optional[int] = None,
        details: Optional[Mapping[str, Any]] = None,
    ) -> Any:
        sequence = self.command_sequence if command_sequence is None else command_sequence
        before_ros = ros_time_seconds(self.node)
        before_mono = time.monotonic()
        self.record_event(
            "COMMAND_CALL_BEGIN", command_type, relative, target_delta, duration_s,
            sequence, before_ros, before_mono, details=details,
        )
        try:
            result = callback()
        except Exception as exc:
            return_ros = ros_time_seconds(self.node)
            return_mono = time.monotonic()
            self.record_event(
                "COMMAND_CALL_EXCEPTION", command_type, relative, target_delta, duration_s,
                sequence, before_ros, before_mono, return_ros, return_mono,
                details={**dict(details or {}), "exception": repr(exc)},
            )
            raise
        return_ros = ros_time_seconds(self.node)
        return_mono = time.monotonic()
        self.record_event(
            "COMMAND_CALL_RETURN", command_type, relative, target_delta, duration_s,
            sequence, before_ros, before_mono, return_ros, return_mono,
            details={
                **dict(details or {}),
                "return_semantics": "python_api_return_not_firmware_motion_completion",
            },
        )
        return result

    def record_command(
        self,
        reference: CommandReference,
        starts: Mapping[str, Iterable[float]],
        targets: Mapping[str, Iterable[float]],
        target_delta: Iterable[float],
        *,
        command_sequence: Optional[int] = None,
        send_order: Optional[int] = None,
        robot_subset: Optional[Iterable[str]] = None,
    ) -> int:
        sequence = command_sequence or self.next_command_sequence()
        robots_cfg = self.config["robots"]
        names = tuple(robot_subset or ROBOT_NAMES)
        now_ros = ros_time_seconds(self.node)
        now_mono = time.monotonic()
        delta = tuple(float(v) for v in target_delta)
        for index, name in enumerate(names, start=1):
            start = tuple(float(v) for v in starts[name])
            target = tuple(float(v) for v in targets[name])
            row = {
                "ros_time_sec": now_ros,
                "monotonic_time_sec": now_mono,
                "experiment_id": self.experiment_id,
                "trial_id": self.trial_id,
                "command_sequence": sequence,
                "send_order": (
                    send_order
                    if send_order is not None
                    else (1 if reference.send_mode == "broadcast" else index)
                ),
                "phase": self.phase,
                "command_type": reference.command_type,
                "logical_id": robots_cfg[name]["logical_id"],
                "robot_name": name,
                "uri": robots_cfg[name]["uri"],
                "send_mode": reference.send_mode,
                "relative": reference.relative,
                "start_x": start[0], "start_y": start[1], "start_z": start[2],
                "target_x": target[0], "target_y": target[1], "target_z": target[2],
                "target_dx": delta[0], "target_dy": delta[1], "target_dz": delta[2],
                "duration_s": reference.duration_s,
                "yaw_rad": reference.yaw_rad,
                "group_mask": reference.group_mask,
                "trajectory_id": reference.trajectory_id,
                "timescale": reference.timescale,
                "reverse": reference.reverse,
                "reference_scope": reference.reference_scope,
                "reference_note": reference.reference_note,
                "trajectory_coefficients": reference.trajectory_coefficients or {},
            }
            self.writer.enqueue("commands", row)
            message = String()
            message.data = json.dumps(row, ensure_ascii=False, separators=(",", ":"), default=_json_default)
            self.commands_publisher.publish(message)
        return sequence

    def record_preflight_battery_snapshot(
        self, crazyflies: Mapping[str, Any]
    ) -> dict[str, dict[str, Any]]:
        """Record one preflight battery/PM snapshot without applying a threshold."""

        snapshot: dict[str, dict[str, Any]] = {}
        for name, cf in crazyflies.items():
            status = cf.get_status()
            if not status:
                raise RuntimeError(f"{name} 尚未收到 /status，无法记录起飞前电压")
            snapshot[name] = {
                "battery_voltage": float(status["battery"]),
                "pm_state": int(status["pm_state"]),
            }
        self.record_event(
            "PREFLIGHT_BATTERY_SNAPSHOT",
            details={
                "policy": "record_once_before_flight_no_voltage_or_pm_state_abort",
                "robots": snapshot,
            },
        )
        return snapshot

    def close(self) -> None:
        self._queue_stats_callback()
        inventory = {
            "captured_at_ros_sec": ros_time_seconds(self.node),
            "expected_topics": self.config["topics"],
            "actual_topics_and_types": dict(self.node.get_topic_names_and_types()),
            "callback_counts": dict(self._callback_counts),
        }
        with (self.output_dir / "topic_inventory.json").open("w", encoding="utf-8") as stream:
            json.dump(inventory, stream, ensure_ascii=False, indent=2)
        self.writer.close()
        final_stats = self.writer.snapshot()
        final_stats.update({
            "closed_at_ros_sec": ros_time_seconds(self.node),
            "closed_at_monotonic_sec": time.monotonic(),
            "callback_counts": dict(self._callback_counts),
        })
        with (self.output_dir / "recorder_summary.json").open("w", encoding="utf-8") as stream:
            json.dump(final_stats, stream, ensure_ascii=False, indent=2)

    def _poses_callback(self, message: NamedPoseArray) -> None:
        callback_start = time.perf_counter()
        receive_mono = time.monotonic()
        receive_ros = ros_time_seconds(self.node)
        header_time = stamp_seconds(message.header.stamp)
        by_name = {named.name: named.pose for named in message.poses}
        row: dict[str, Any] = {
            **self._base(),
            "ros_time_sec": receive_ros,
            "monotonic_time_sec": receive_mono,
            "header_time_sec": header_time,
            "header_frame_id": message.header.frame_id,
            "header_dt_s": (
                header_time - self._last_poses_header if self._last_poses_header is not None else None
            ),
            "receive_dt_s": (
                receive_mono - self._last_poses_receive if self._last_poses_receive is not None else None
            ),
            "all_names": [named.name for named in message.poses],
            "extra_poses": {
                named.name: {
                    "x": named.pose.position.x, "y": named.pose.position.y,
                    "z": named.pose.position.z, "qx": named.pose.orientation.x,
                    "qy": named.pose.orientation.y, "qz": named.pose.orientation.z,
                    "qw": named.pose.orientation.w,
                }
                for named in message.poses if named.name not in ROBOT_NAMES
            },
        }
        self._last_poses_header = header_time
        self._last_poses_receive = receive_mono
        for name in ROBOT_NAMES:
            pose = by_name.get(name)
            row[f"{name}_present"] = int(pose is not None)
            for field in ("x", "y", "z", "qx", "qy", "qz", "qw"):
                row[f"{name}_{field}"] = None
            if pose is not None:
                row.update({
                    f"{name}_x": pose.position.x, f"{name}_y": pose.position.y,
                    f"{name}_z": pose.position.z, f"{name}_qx": pose.orientation.x,
                    f"{name}_qy": pose.orientation.y, f"{name}_qz": pose.orientation.z,
                    f"{name}_qw": pose.orientation.w,
                })
        payload = by_name.get("payload")
        row["payload_present"] = int(payload is not None)
        for field in ("x", "y", "z", "qx", "qy", "qz", "qw"):
            row[f"payload_{field}"] = None
        if payload is not None:
            row.update({
                "payload_x": payload.position.x,
                "payload_y": payload.position.y,
                "payload_z": payload.position.z,
                "payload_qx": payload.orientation.x,
                "payload_qy": payload.orientation.y,
                "payload_qz": payload.orientation.z,
                "payload_qw": payload.orientation.w,
            })
        row["callback_execution_s"] = time.perf_counter() - callback_start
        self._callback_counts["poses"] += 1
        self.writer.enqueue("poses", row)

    def _individual_pose_callback(self, name: str, message: PoseStamped) -> None:
        callback_start = time.perf_counter()
        now_mono = time.monotonic()
        now_ros = ros_time_seconds(self.node)
        header_time = stamp_seconds(message.header.stamp)
        previous = self._last_individual_receive.get(name)
        receive_dt = now_mono - previous if previous is not None else None
        self._last_individual_receive[name] = now_mono
        pose = message.pose
        row = {
            **self._base(), "ros_time_sec": now_ros, "monotonic_time_sec": now_mono,
            "robot_name": name, "topic": self.config["topics"]["individual_poses"][name],
            "header_time_sec": header_time, "header_frame_id": message.header.frame_id,
            "message_age_s": now_ros - header_time, "receive_dt_s": receive_dt,
            "receive_frequency_hz": 1.0 / receive_dt if receive_dt and receive_dt > 0 else None,
            "x": pose.position.x, "y": pose.position.y, "z": pose.position.z,
            "qx": pose.orientation.x, "qy": pose.orientation.y,
            "qz": pose.orientation.z, "qw": pose.orientation.w,
        }
        row["callback_execution_s"] = time.perf_counter() - callback_start
        self._callback_counts[f"{name}_pose"] += 1
        self.writer.enqueue("individual_poses", row)

    def _status_callback(self, name: str, message: Status) -> None:
        callback_start = time.perf_counter()
        now_mono = time.monotonic()
        now_ros = ros_time_seconds(self.node)
        header_time = stamp_seconds(message.header.stamp)
        previous = self._last_status_receive.get(name)
        receive_dt = now_mono - previous if previous is not None else None
        self._last_status_receive[name] = now_mono
        row = {
            **self._base(), "ros_time_sec": now_ros, "monotonic_time_sec": now_mono,
            "robot_name": name, "topic": self.config["topics"]["status"][name],
            "header_time_sec": header_time, "header_frame_id": message.header.frame_id,
            "message_age_s": now_ros - header_time, "receive_dt_s": receive_dt,
            "receive_frequency_hz": 1.0 / receive_dt if receive_dt and receive_dt > 0 else None,
            "battery_voltage": message.battery_voltage, "pm_state": message.pm_state,
            "supervisor_info": message.supervisor_info, "rssi": message.rssi,
            "num_rx_broadcast": message.num_rx_broadcast,
            "num_tx_broadcast": message.num_tx_broadcast,
            "num_rx_unicast": message.num_rx_unicast,
            "num_tx_unicast": message.num_tx_unicast,
            "latency_unicast_ms": message.latency_unicast,
        }
        row["callback_execution_s"] = time.perf_counter() - callback_start
        self._callback_counts[f"{name}_status"] += 1
        self.writer.enqueue("status", row)

    def _timing_callback(self, message: TimingStats) -> None:
        callback_start = time.perf_counter()
        row = {
            **self._base(), "header_time_sec": stamp_seconds(message.header.stamp),
            "header_frame_id": message.header.frame_id, "node_name": message.node_name,
            "callback_count": message.callback_count,
            "callback_budget_ms": message.callback_budget_ms, "mean_ms": message.mean_ms,
            "max_ms": message.max_ms, "p95_ms": message.p95_ms, "p99_ms": message.p99_ms,
            "overrun_count": message.overrun_count, "publish_rate_hz": message.publish_rate_hz,
            "input_age_ms": message.input_age_ms,
        }
        row["callback_execution_s"] = time.perf_counter() - callback_start
        self._callback_counts["timing"] += 1
        self.writer.enqueue("timing", row)

    def _diagnostics_callback(self, message: DiagnosticArray) -> None:
        callback_start = time.perf_counter()
        common = {
            **self._base(), "header_time_sec": stamp_seconds(message.header.stamp),
            "header_frame_id": message.header.frame_id,
        }
        copied = []
        for index, status in enumerate(message.status):
            copied.append({
                **common, "status_index": index, "level": status.level, "name": status.name,
                "message": status.message, "hardware_id": status.hardware_id,
                "values": {item.key: item.value for item in status.values},
            })
        elapsed = time.perf_counter() - callback_start
        for row in copied:
            row["callback_execution_s"] = elapsed
            self.writer.enqueue("diagnostics", row)
        self._callback_counts["diagnostics"] += 1

    def _queue_stats_callback(self) -> None:
        self.writer.enqueue("queue_stats", {**self._base(), **self.writer.snapshot()})

    @staticmethod
    def _copy_snapshot_consistently(source: Path, destination: Path) -> None:
        """Create a snapshot once; never replace evidence from a peer recorder."""

        if destination.exists():
            if not destination.is_file() or destination.read_bytes() != source.read_bytes():
                raise FileExistsError(
                    f"Existing recorder snapshot differs: {destination}"
                )
            return
        shutil.copy2(source, destination)

    def _write_metadata(self) -> None:
        self._copy_snapshot_consistently(
            self.config_path, self.output_dir / self.config_snapshot_name
        )
        repo_root = Path(__file__).resolve().parents[3]
        crazyflies = repo_root / "crazyflie" / "config" / "crazyflies.yaml"
        if self.write_generic_crazyflies_snapshot and crazyflies.exists():
            self._copy_snapshot_consistently(
                crazyflies, self.output_dir / "crazyflies.yaml"
            )
        commit = "unknown"
        status = "unavailable"
        try:
            commit = subprocess.check_output(
                ["git", "-C", str(repo_root), "rev-parse", "HEAD"], text=True
            ).strip()
            status = subprocess.check_output(
                ["git", "-C", str(repo_root), "status", "--short"], text=True
            )
        except (OSError, subprocess.CalledProcessError):
            pass
        metadata = {
            "recorder_version": RECORDER_VERSION,
            "experiment_id": self.experiment_id,
            "trial_id": self.trial_id,
            "experiment_kind": self.experiment_kind,
            "config_snapshot": self.config_snapshot_name,
            "generic_crazyflies_snapshot_written": (
                self.write_generic_crazyflies_snapshot
            ),
            "created_at": datetime.now().astimezone().isoformat(),
            "git_commit": commit,
            "git_status": status,
            "robots": self.config["robots"],
            "status_fields_verified_from": (
                "crazyflie_interfaces/msg/Status and crazyflie_server.cpp"
            ),
            "firmware_reference_logging": self.config["firmware_reference_logging"],
        }
        with (self.output_dir / "metadata.json").open("w", encoding="utf-8") as stream:
            json.dump(metadata, stream, ensure_ascii=False, indent=2)
        self._audit_firmware_toc(repo_root)

    def _audit_firmware_toc(self, repo_root: Path) -> None:
        firmware_cfg = self.config["firmware_reference_logging"]
        toc_path = repo_root / firmware_cfg["verified_toc_file"]
        available = set()
        if toc_path.exists():
            with toc_path.open("r", encoding="utf-8", newline="") as stream:
                for row in csv.DictReader(stream):
                    available.add(f"{row['group']}.{row['name']}")
            shutil.copy2(toc_path, self.output_dir / toc_path.name)
        required = set(firmware_cfg["verified_fields"])
        audit = {
            "toc_source": str(toc_path),
            "toc_exists": toc_path.exists(),
            "verified_log_toc_crc": firmware_cfg["verified_log_toc_crc"],
            "requested_fields": sorted(required),
            "present_fields": sorted(required.intersection(available)),
            "missing_fields": sorted(required.difference(available)),
            "logging_enabled_by_experiment": bool(firmware_cfg["enabled"]),
            "proposal_only_frequency_hz": firmware_cfg["proposed_frequency_hz"],
            "bandwidth_approval_required": firmware_cfg["require_radio_bandwidth_approval"],
        }
        with (self.output_dir / "firmware_toc_audit.json").open("w", encoding="utf-8") as stream:
            json.dump(audit, stream, ensure_ascii=False, indent=2)


def operator_confirmation(prompt: str, time_helper, expected: str = "FLY") -> bool:
    """Read operator input in a worker while the main thread keeps spinning ROS."""

    response_queue: queue.Queue[str] = queue.Queue(maxsize=1)

    def _read() -> None:
        try:
            response_queue.put(input(prompt).strip())
        except EOFError:
            response_queue.put("")

    thread = threading.Thread(target=_read, name="operator_confirmation", daemon=True)
    thread.start()
    while thread.is_alive():
        time_helper.sleep(0.05)
    try:
        return response_queue.get_nowait() == expected
    except queue.Empty:
        return False


def copy_positions(mocap, robot_names: Iterable[str] = ROBOT_NAMES) -> dict[str, tuple[float, ...]]:
    return {name: tuple(float(value) for value in mocap.positions[name]) for name in robot_names}


def offset_targets(
    starts: Mapping[str, Iterable[float]], delta: Iterable[float]
) -> dict[str, tuple[float, float, float]]:
    d = tuple(float(value) for value in delta)
    return {
        name: tuple(float(start[axis]) + d[axis] for axis in range(3))
        for name, start in starts.items()
    }
