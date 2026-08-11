"""Compact non-blocking CSV logger for the payload-PD experiment."""

from __future__ import annotations

import csv
import json
import queue
import shutil
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Any, Mapping, Optional


EVENT_FIELDS = (
    "ros_time_sec",
    "monotonic_time_sec",
    "phase",
    "event",
    "details",
)

STATUS_FIELDS = (
    "ros_time_sec",
    "monotonic_time_sec",
    "phase",
    "robot_name",
    "battery_voltage",
    "pm_state",
    "supervisor",
    "rssi",
    "num_rx_broadcast",
    "num_tx_broadcast",
    "num_rx_unicast",
    "num_tx_unicast",
)


def _pose_fields(body_names) -> tuple[str, ...]:
    return tuple(
        [
            "ros_time_sec",
            "monotonic_time_sec",
            "phase",
            "header_time_sec",
            "header_frame_id",
            "all_names",
        ]
        + [
            f"{name}_{field}"
            for name in body_names
            for field in ("present", "x", "y", "z", "qx", "qy", "qz", "qw")
        ]
    )


def _control_fields(robot_names) -> tuple[str, ...]:
    return tuple(
        [
            "ros_time_sec",
            "monotonic_time_sec",
            "phase",
            "elapsed_s",
            "dt_s",
            "trajectory_progress",
            "desired_payload_x",
            "desired_payload_y",
            "desired_payload_z",
            "actual_payload_x",
            "actual_payload_y",
            "actual_payload_z",
            "desired_payload_vx",
            "desired_payload_vy",
            "desired_payload_vz",
            "actual_payload_vx",
            "actual_payload_vy",
            "actual_payload_vz",
            "actual_payload_wx",
            "actual_payload_wy",
            "actual_payload_wz",
            "payload_error_x",
            "payload_error_y",
            "payload_error_z",
            "tilt_error_x",
            "tilt_error_y",
            "tilt_angle_deg",
            "common_x",
            "common_y",
            "common_z",
        ]
        + [f"{name}_differential_z" for name in robot_names]
        + [
            f"{name}_{field}"
            for name in robot_names
            for field in (
                "actual_x",
                "actual_y",
                "actual_z",
                "target_x",
                "target_y",
                "target_z",
                "yaw",
            )
        ]
    )


def next_run_directory(
    output_root: Path,
    experiment_id: Optional[str],
    trial_id: Optional[str],
) -> tuple[Path, str, str]:
    root = Path(output_root).expanduser().resolve()
    selected_experiment = experiment_id or datetime.now().strftime("payload_pd_%Y%m%d")
    experiment_dir = root / selected_experiment
    if trial_id is None:
        index = 1
        while (experiment_dir / f"trial_{index:03d}").exists():
            index += 1
        selected_trial = f"trial_{index:03d}"
    else:
        selected_trial = str(trial_id)
    run_dir = experiment_dir / selected_trial
    run_dir.mkdir(parents=True, exist_ok=False)
    return run_dir, selected_experiment, selected_trial


class FlightRecorder:
    _SENTINEL = object()

    def __init__(
        self,
        node,
        output_dir: Path,
        experiment_id: str,
        trial_id: str,
        robot_names,
        payload_name: str,
        config_path: Path,
        config: Mapping[str, Any],
        queue_capacity: int = 20000,
    ) -> None:
        self.node = node
        self.output_dir = Path(output_dir).resolve()
        self.experiment_id = str(experiment_id)
        self.trial_id = str(trial_id)
        self.robot_names = tuple(robot_names)
        self.body_names = self.robot_names + (str(payload_name),)
        self.phase = "PRE_TAKEOFF"
        self._queue: queue.Queue = queue.Queue(maxsize=int(queue_capacity))
        self._closed = False
        self.drop_count = 0
        self.writer_error = ""
        self._stream_fields = {
            "events": EVENT_FIELDS,
            "status": STATUS_FIELDS,
            "poses": _pose_fields(self.body_names),
            "control": _control_fields(self.robot_names),
        }
        metadata = {
            "experiment_id": self.experiment_id,
            "trial_id": self.trial_id,
            "created_at": datetime.now().astimezone().isoformat(),
            "controller": "bounded_payload_position_and_tilt_PD",
            "battery_policy": "record_and_warn_only_no_voltage_abort",
            "robot_names": self.robot_names,
            "payload_name": payload_name,
            "config": config,
        }
        with (self.output_dir / "metadata.json").open("w", encoding="utf-8") as stream:
            json.dump(metadata, stream, ensure_ascii=False, indent=2)
        shutil.copy2(config_path, self.output_dir / Path(config_path).name)
        self._thread = threading.Thread(
            target=self._run, name="payload_pd_csv_writer", daemon=True
        )
        self._thread.start()
        self.event("RECORDER_STARTED")

    def ros_time(self) -> float:
        return self.node.get_clock().now().nanoseconds * 1.0e-9

    def set_phase(self, phase: str) -> None:
        previous = self.phase
        self.phase = str(phase)
        self.event("PHASE_CHANGED", {"previous": previous, "current": self.phase})

    def event(self, event: str, details: Optional[Mapping[str, Any]] = None) -> None:
        self._enqueue(
            "events",
            {
                "ros_time_sec": self.ros_time(),
                "monotonic_time_sec": time.monotonic(),
                "phase": self.phase,
                "event": event,
                "details": dict(details or {}),
            },
        )

    def record_frame(self, frame) -> None:
        row: dict[str, Any] = {
            "ros_time_sec": frame.receive_time_s,
            "monotonic_time_sec": time.monotonic(),
            "phase": self.phase,
            "header_time_sec": frame.header_time_s,
            "header_frame_id": frame.frame_id,
            "all_names": frame.names,
        }
        for name in self.body_names:
            sample = frame.poses.get(name)
            row[f"{name}_present"] = int(sample is not None)
            for field in ("x", "y", "z", "qx", "qy", "qz", "qw"):
                row[f"{name}_{field}"] = None
            if sample is not None:
                row.update(
                    {
                        f"{name}_x": sample.position_m[0],
                        f"{name}_y": sample.position_m[1],
                        f"{name}_z": sample.position_m[2],
                        f"{name}_qx": sample.quaternion_xyzw[0],
                        f"{name}_qy": sample.quaternion_xyzw[1],
                        f"{name}_qz": sample.quaternion_xyzw[2],
                        f"{name}_qw": sample.quaternion_xyzw[3],
                    }
                )
        self._enqueue("poses", row)

    def record_status(self, robot_name: str, status: Mapping[str, Any]) -> None:
        self._enqueue(
            "status",
            {
                "ros_time_sec": self.ros_time(),
                "monotonic_time_sec": time.monotonic(),
                "phase": self.phase,
                "robot_name": robot_name,
                "battery_voltage": status.get("battery"),
                "pm_state": status.get("pm_state"),
                "supervisor": status.get("supervisor"),
                "rssi": status.get("rssi"),
                "num_rx_broadcast": status.get("num_rx_broadcast"),
                "num_tx_broadcast": status.get("num_tx_broadcast"),
                "num_rx_unicast": status.get("num_rx_unicast"),
                "num_tx_unicast": status.get("num_tx_unicast"),
            },
        )

    def record_control(self, row: Mapping[str, Any]) -> None:
        self._enqueue(
            "control",
            {
                "ros_time_sec": self.ros_time(),
                "monotonic_time_sec": time.monotonic(),
                "phase": self.phase,
                **dict(row),
            },
        )

    def health_issue(self) -> str:
        if self.writer_error:
            return f"CSV 写入线程报错：{self.writer_error}"
        if not self._closed and not self._thread.is_alive():
            return "CSV 写入线程已意外停止"
        if self.drop_count:
            return f"CSV 队列已丢弃 {self.drop_count} 条记录"
        return ""

    def close(self) -> None:
        if self._closed:
            return
        self.event(
            "RECORDER_STOPPING",
            {"drop_count": self.drop_count, "writer_error": self.writer_error},
        )
        self._closed = True
        sentinel_enqueued = False
        if self._thread.is_alive():
            try:
                self._queue.put(self._SENTINEL, timeout=2.0)
                sentinel_enqueued = True
            except queue.Full:
                if not self.writer_error:
                    self.writer_error = "关闭时 CSV 队列持续满 2s"
        if sentinel_enqueued:
            self._thread.join(timeout=20.0)
        summary = {
            "closed_at": datetime.now().astimezone().isoformat(),
            "drop_count": self.drop_count,
            "writer_error": self.writer_error,
            "writer_stopped": not self._thread.is_alive(),
        }
        with (self.output_dir / "recorder_summary.json").open(
            "w", encoding="utf-8"
        ) as stream:
            json.dump(summary, stream, ensure_ascii=False, indent=2)
        if self._thread.is_alive():
            raise RuntimeError("CSV 写入线程未能停止")
        if self.writer_error:
            raise RuntimeError(f"CSV 写入失败：{self.writer_error}")

    def _enqueue(self, stream: str, row: Mapping[str, Any]) -> None:
        if self._closed:
            return
        try:
            self._queue.put_nowait((stream, dict(row)))
        except queue.Full:
            self.drop_count += 1

    @staticmethod
    def _csv_value(value):
        if value is None:
            return ""
        if isinstance(value, (dict, list, tuple)):
            return json.dumps(value, ensure_ascii=False, separators=(",", ":"))
        if hasattr(value, "item"):
            return value.item()
        return value

    def _run(self) -> None:
        handles = {}
        writers = {}
        try:
            for stream, fields in self._stream_fields.items():
                handle = (self.output_dir / f"{stream}.csv").open(
                    "w", newline="", encoding="utf-8"
                )
                writer = csv.DictWriter(handle, fieldnames=fields, extrasaction="ignore")
                writer.writeheader()
                handles[stream] = handle
                writers[stream] = writer
            pending = 0
            last_flush = time.monotonic()
            while True:
                item = self._queue.get()
                if item is self._SENTINEL:
                    self._queue.task_done()
                    break
                stream, row = item
                writers[stream].writerow(
                    {key: self._csv_value(value) for key, value in row.items()}
                )
                pending += 1
                self._queue.task_done()
                if pending >= 256 or time.monotonic() - last_flush >= 1.0:
                    for handle in handles.values():
                        handle.flush()
                    pending = 0
                    last_flush = time.monotonic()
        except Exception as error:
            self.writer_error = repr(error)
        finally:
            for handle in handles.values():
                try:
                    handle.flush()
                    handle.close()
                except Exception:
                    pass
