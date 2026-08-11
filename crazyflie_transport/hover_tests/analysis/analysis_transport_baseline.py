#!/usr/bin/env python3
"""Offline dynamics/communication analysis for transport calibration trials.

Input is either a recorder output directory or synchronized CSV files exported
from a rosbag into the same schema.  Position is smoothed first, velocity uses
the actual timestamp vector, velocity is smoothed again, and acceleration is
computed from filtered velocity.  Raw input CSV files are never modified.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
from collections import defaultdict
from pathlib import Path
from typing import Any, Iterable, Mapping, Optional

os.environ.setdefault("MPLBACKEND", "Agg")

import matplotlib.pyplot as plt
import numpy as np
import yaml
from scipy.signal import savgol_filter


ROBOT_NAMES = ("nokov1", "nokov2", "nokov3")
PAIR_NAMES = (("nokov1", "nokov2"), ("nokov1", "nokov3"), ("nokov2", "nokov3"))
MOTION_PHASES = ("FORWARD_MOTION", "RETURN_MOTION")
STATUS_PLACEHOLDER_ZERO_FIELDS = (
    "battery_voltage",
    "rssi",
    "num_rx_broadcast",
    "num_tx_broadcast",
    "num_rx_unicast",
    "num_tx_unicast",
    "latency_unicast_ms",
)
STATUS_PLACEHOLDER_REASON = (
    "battery_voltage, rssi, all radio counters, and latency_unicast_ms are all zero"
)


def _read_csv(path: Path) -> list[dict[str, str]]:
    if not path.exists():
        return []
    with path.open("r", encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def _number(value: Any, default: float = math.nan) -> float:
    try:
        if value is None or str(value).strip() == "":
            return default
        return float(value)
    except (TypeError, ValueError):
        return default


def _integer(value: Any, default: int = 0) -> int:
    try:
        return int(float(value))
    except (TypeError, ValueError):
        return default


def _is_zero_status_placeholder(row: Mapping[str, Any]) -> bool:
    """Identify only the obvious all-zero Status burst seen in trial_009.

    ``pm_state`` and ``supervisor_info`` are deliberately not part of this
    predicate: zero is a valid PM state, and the recorded placeholder burst
    retained a non-zero raw supervisor bitfield.  Missing/non-numeric fields do
    not qualify, which keeps older partial Status schemas usable.
    """

    values = [_number(row.get(field)) for field in STATUS_PLACEHOLDER_ZERO_FIELDS]
    return all(math.isfinite(value) for value in values) and all(
        abs(value) <= 1.0e-12 for value in values
    )


def _finite_or_none(value: Any) -> Any:
    if isinstance(value, np.generic):
        value = value.item()
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {key: _finite_or_none(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_finite_or_none(item) for item in value]
    return value


def _percentile(values: np.ndarray, percentile: float) -> float:
    finite = np.asarray(values, dtype=float)
    finite = finite[np.isfinite(finite)]
    return float(np.percentile(finite, percentile)) if finite.size else math.nan


def _effective_savgol_window(length: int, requested: int, polyorder: int) -> int:
    window = min(int(requested), length if length % 2 else length - 1)
    minimum = polyorder + 2 if (polyorder + 2) % 2 else polyorder + 3
    if window < minimum:
        return 0
    return window


def _interpolate_columns(time_s: np.ndarray, values: np.ndarray) -> np.ndarray:
    result = np.asarray(values, dtype=float).copy()
    for axis in range(result.shape[1]):
        valid = np.isfinite(result[:, axis]) & np.isfinite(time_s)
        if np.count_nonzero(valid) < 2:
            continue
        result[:, axis] = np.interp(time_s, time_s[valid], result[valid, axis])
    return result


def filter_kinematics(
    time_s: np.ndarray,
    raw_position: np.ndarray,
    requested_window: int,
    polyorder: int,
) -> dict[str, Any]:
    position = _interpolate_columns(time_s, raw_position)
    window = _effective_savgol_window(len(time_s), requested_window, polyorder)
    if window:
        position_filtered = savgol_filter(
            position, window_length=window, polyorder=polyorder, axis=0, mode="interp"
        )
    else:
        position_filtered = position.copy()
    velocity = np.gradient(position_filtered, time_s, axis=0, edge_order=1)
    if window:
        velocity_filtered = savgol_filter(
            velocity, window_length=window, polyorder=polyorder, axis=0, mode="interp"
        )
    else:
        velocity_filtered = velocity
    acceleration = np.gradient(velocity_filtered, time_s, axis=0, edge_order=1)
    return {
        "position_raw": raw_position,
        "position_filtered": position_filtered,
        "velocity_filtered": velocity_filtered,
        "acceleration": acceleration,
        "speed": np.linalg.norm(velocity_filtered, axis=1),
        "acceleration_magnitude": np.linalg.norm(acceleration, axis=1),
        "effective_window_length": window,
        "polyorder": polyorder,
        "derivative_timebase": "actual_header_time_sec",
        "acceleration_source": "gradient_of_filtered_velocity_not_raw_position_second_difference",
    }


def _sustained_frame_start(mask: np.ndarray, consecutive: int, start_index: int = 0) -> Optional[int]:
    consecutive = max(1, int(consecutive))
    count = 0
    for index in range(max(0, start_index), len(mask)):
        count = count + 1 if bool(mask[index]) else 0
        if count >= consecutive:
            return index - consecutive + 1
    return None


def _sustained_time_start(
    time_s: np.ndarray, mask: np.ndarray, hold_time_s: float, start_index: int = 0
) -> Optional[int]:
    begin = None
    for index in range(max(0, start_index), len(mask)):
        if bool(mask[index]):
            if begin is None:
                begin = index
            if time_s[index] - time_s[begin] >= hold_time_s:
                return begin
        else:
            begin = None
    return None


def _metric(
    rows: list[dict[str, Any]],
    category: str,
    entity: str,
    segment: str,
    name: str,
    value: Any,
    unit: str,
    definition: str,
) -> None:
    rows.append({
        "category": category,
        "entity": entity,
        "segment": segment,
        "metric": name,
        "value": _finite_or_none(value),
        "unit": unit,
        "definition": definition,
    })


def _write_csv(path: Path, rows: list[Mapping[str, Any]], fieldnames: Iterable[str]) -> None:
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(fieldnames), extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)


def load_pose_dataset(
    rows: list[dict[str, str]], minimum_samples: int, minimum_header_fraction: float
) -> dict[str, Any]:
    if len(rows) < minimum_samples:
        raise ValueError(
            f"poses.csv contains fewer than configured minimum {minimum_samples} samples"
        )
    header_time = np.array([_number(row.get("header_time_sec")) for row in rows])
    receive_mono = np.array([_number(row.get("monotonic_time_sec")) for row in rows])
    valid_header = np.isfinite(header_time)
    if np.count_nonzero(valid_header) < len(rows) * minimum_header_fraction:
        raise ValueError("poses.csv does not contain a usable Header timestamp")
    keep = np.ones(len(rows), dtype=bool)
    keep[1:] = np.diff(header_time) > 0.0
    rows = [row for index, row in enumerate(rows) if keep[index]]
    header_time = header_time[keep]
    receive_mono = receive_mono[keep]
    phases = np.array([row.get("phase", "") for row in rows], dtype=object)
    positions = {}
    presence = {}
    for name in ROBOT_NAMES:
        positions[name] = np.column_stack([
            np.array([_number(row.get(f"{name}_{axis}")) for row in rows])
            for axis in "xyz"
        ])
        presence[name] = np.array([
            _integer(row.get(f"{name}_present"), int(np.all(np.isfinite(positions[name][i]))))
            for i, row in enumerate(rows)
        ], dtype=bool)
        positions[name][~presence[name]] = np.nan
    centroid = np.mean(np.stack([positions[name] for name in ROBOT_NAMES]), axis=0)
    all_present = np.logical_and.reduce([presence[name] for name in ROBOT_NAMES])
    centroid[~all_present] = np.nan
    return {
        "rows": rows,
        "time": header_time,
        "time_relative": header_time - header_time[0],
        "receive_monotonic": receive_mono,
        "phase": phases,
        "positions": positions,
        "presence": presence,
        "all_present": all_present,
        "centroid": centroid,
    }


def command_events(events: list[dict[str, str]]) -> dict[str, dict[str, Any]]:
    result = {}
    for row in events:
        if row.get("event_type") != "COMMAND_CALL_BEGIN":
            continue
        phase = row.get("phase", "")
        command_type = row.get("command_type", "")
        if phase not in ("FORWARD_COMMAND", "RETURN_COMMAND"):
            continue
        if command_type not in ("goTo", "startTrajectory"):
            continue
        result[phase] = {
            "phase": phase,
            "command_type": command_type,
            "monotonic_time": _number(row.get("command_call_before_monotonic_sec")),
            "ros_time": _number(row.get("command_call_before_ros_sec")),
            "duration": _number(row.get("command_duration_s")),
            "sequence": _integer(row.get("command_sequence")),
            "delta": np.array([
                _number(row.get("target_dx"), 0.0),
                _number(row.get("target_dy"), 0.0),
                _number(row.get("target_dz"), 0.0),
            ]),
        }
    return result


def command_references(commands: list[dict[str, str]]) -> dict[str, dict[str, dict[str, Any]]]:
    references: defaultdict[str, dict[str, dict[str, Any]]] = defaultdict(dict)
    for row in commands:
        phase = row.get("phase", "")
        if phase not in ("FORWARD_COMMAND", "RETURN_COMMAND"):
            continue
        name = row.get("robot_name", "")
        if name not in ROBOT_NAMES:
            continue
        references[phase][name] = {
            "start": np.array([_number(row.get(f"start_{axis}")) for axis in "xyz"]),
            "target": np.array([_number(row.get(f"target_{axis}")) for axis in "xyz"]),
            "delta": np.array([_number(row.get(f"target_d{axis}"), 0.0) for axis in "xyz"]),
            "duration": _number(row.get("duration_s")),
            "relative": row.get("relative", ""),
            "reference_scope": row.get("reference_scope", ""),
        }
    return dict(references)


def analyze(
    input_dir: Path,
    config_path: Path,
    output_dir: Path,
    poses_path: Optional[Path] = None,
    status_path: Optional[Path] = None,
    events_path: Optional[Path] = None,
    commands_path: Optional[Path] = None,
    excluded_phases: Iterable[str] = (),
) -> dict[str, Any]:
    config = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    analysis_cfg = config["analysis"]
    poses_rows = _read_csv(poses_path or input_dir / "poses.csv")
    status_rows = _read_csv(status_path or input_dir / "status.csv")
    valid_status_rows = [row for row in status_rows if not _is_zero_status_placeholder(row)]
    invalid_status_rows = [row for row in status_rows if _is_zero_status_placeholder(row)]
    events_rows = _read_csv(events_path or input_dir / "events.csv")
    commands_rows = _read_csv(commands_path or input_dir / "commands.csv")
    queue_rows = _read_csv(input_dir / "queue_stats.csv")
    excluded_phase_set = {
        str(phase).strip() for phase in excluded_phases if str(phase).strip()
    }
    if excluded_phase_set:
        poses_rows = [
            row for row in poses_rows
            if row.get("phase", "") not in excluded_phase_set
        ]
        status_rows = [
            row for row in status_rows
            if row.get("phase", "") not in excluded_phase_set
        ]
        valid_status_rows = [
            row for row in status_rows if not _is_zero_status_placeholder(row)
        ]
        invalid_status_rows = [
            row for row in status_rows if _is_zero_status_placeholder(row)
        ]
        events_rows = [
            row for row in events_rows
            if row.get("phase", "") not in excluded_phase_set
        ]
        commands_rows = [
            row for row in commands_rows
            if row.get("phase", "") not in excluded_phase_set
        ]
        queue_rows = [
            row for row in queue_rows
            if row.get("phase", "") not in excluded_phase_set
        ]
    recorder_summary_path = input_dir / "recorder_summary.json"
    recorder_summary = (
        json.loads(recorder_summary_path.read_text(encoding="utf-8"))
        if recorder_summary_path.exists() else {}
    )

    output_dir.mkdir(parents=True, exist_ok=False)
    dataset = load_pose_dataset(
        poses_rows,
        int(analysis_cfg["minimum_pose_samples"]),
        float(analysis_cfg["minimum_valid_header_fraction"]),
    )
    time_s = dataset["time"]
    time_rel = dataset["time_relative"]
    phase = dataset["phase"]
    entities_position = {**dataset["positions"], "centroid": dataset["centroid"]}
    kinematics = {
        entity: filter_kinematics(
            time_s,
            position,
            int(analysis_cfg["savgol_window_length"]),
            int(analysis_cfg["savgol_polyorder"]),
        )
        for entity, position in entities_position.items()
    }
    filter_metadata = {
        "method": "Savitzky-Golay position smoothing; true-time gradient; "
                  "Savitzky-Golay velocity smoothing; true-time gradient",
        "requested_window_length": int(analysis_cfg["savgol_window_length"]),
        "polyorder": int(analysis_cfg["savgol_polyorder"]),
        "effective_window_length": kinematics["centroid"]["effective_window_length"],
        "timestamp_field": "poses.header_time_sec",
        "velocity_derivative": "numpy.gradient(position_filtered, actual_header_time)",
        "acceleration_derivative": "numpy.gradient(velocity_filtered, actual_header_time)",
        "raw_position_second_difference_used": False,
    }
    (output_dir / "filter_parameters.json").write_text(
        json.dumps(filter_metadata, ensure_ascii=False, indent=2), encoding="utf-8"
    )

    metrics: list[dict[str, Any]] = []
    anomalies: list[dict[str, Any]] = []
    summary: dict[str, Any] = {
        "input_directory": str(input_dir),
        "excluded_phases": sorted(excluded_phase_set),
        "raw_csv_modified": False,
        "validity": {
            "delay_valid_for_actuator_identification": False,
            "delay_valid_for_cmd_full_state_identification": False,
            "reason": (
                "This Stage 2A analyzer measures threshold timing under high-level "
                "goTo/uploadTrajectory/startTrajectory motion. It does not observe a "
                "direct continuous FullState command-to-motion response."
            ),
        },
        "filter": filter_metadata,
        "time_and_communication": {},
        "response_delay": {},
        "motion_performance": {},
        "formation": {},
        "battery": {},
        "unavailable": [],
    }

    # A. Time and communication.
    dt = np.diff(time_s)
    positive_dt = dt[np.isfinite(dt) & (dt > 0.0)]
    dt_summary = {
        "mean_frequency_hz": float(1.0 / np.mean(positive_dt)),
        "dt_std_s": float(np.std(positive_dt)),
        "dt_p50_s": _percentile(positive_dt, 50),
        "dt_p95_s": _percentile(positive_dt, 95),
        "dt_p99_s": _percentile(positive_dt, 99),
        "dt_max_s": float(np.max(positive_dt)),
    }
    for threshold_ms in analysis_cfg["dt_gap_thresholds_ms"]:
        count = int(np.count_nonzero(positive_dt > float(threshold_ms) / 1000.0))
        dt_summary[f"count_gt_{threshold_ms:g}_ms"] = count
    summary["time_and_communication"]["poses"] = dt_summary
    for key, value in dt_summary.items():
        unit = "Hz" if "frequency" in key else ("count" if "count" in key else "s")
        _metric(metrics, "time", "/poses", "all", key, value, unit,
                "Computed from consecutive /poses Header timestamps.")

    largest_threshold = max(float(value) for value in analysis_cfg["dt_gap_thresholds_ms"])
    for index, gap in enumerate(dt, start=1):
        if gap * 1000.0 > min(float(v) for v in analysis_cfg["dt_gap_thresholds_ms"]):
            severity = "ERROR" if gap * 1000.0 > largest_threshold else "WARN"
            anomalies.append({
                "time_sec": time_rel[index], "category": "dt_gap", "severity": severity,
                "entity": "/poses", "value": gap * 1000.0,
                "threshold": min(float(v) for v in analysis_cfg["dt_gap_thresholds_ms"]),
                "description": "Inter-frame /poses Header timestamp gap (ms).",
            })

    callback_elapsed = np.array([_number(row.get("callback_execution_s")) for row in poses_rows])
    summary["time_and_communication"]["poses_callback_execution"] = {
        "p95_s": _percentile(callback_elapsed, 95),
        "max_s": _percentile(callback_elapsed, 100),
    }

    command_elapsed = np.array([
        _number(row.get("command_call_elapsed_s"))
        for row in events_rows if row.get("event_type") == "COMMAND_CALL_RETURN"
    ])
    summary["time_and_communication"]["command_call_elapsed_s"] = {
        "count": int(np.count_nonzero(np.isfinite(command_elapsed))),
        "mean": float(np.nanmean(command_elapsed)) if np.any(np.isfinite(command_elapsed)) else None,
        "p95": _percentile(command_elapsed, 95),
        "max": _percentile(command_elapsed, 100),
    }
    for row in events_rows:
        if row.get("event_type") == "COMMAND_CALL_RETURN":
            _metric(
                metrics, "command_timing", row.get("command_type", ""), row.get("phase", ""),
                "python_call_elapsed", _number(row.get("command_call_elapsed_s")), "s",
                "Python API invocation return minus invocation begin; not firmware completion latency.",
            )

    status_summary = {}
    wireless_fields = (
        "rssi", "num_rx_broadcast", "num_tx_broadcast", "num_rx_unicast",
        "num_tx_unicast", "latency_unicast_ms",
    )
    for name in ROBOT_NAMES:
        raw_rows = [row for row in status_rows if row.get("robot_name") == name]
        rows = [row for row in valid_status_rows if row.get("robot_name") == name]
        invalid_rows = [row for row in invalid_status_rows if row.get("robot_name") == name]
        mono = np.array([_number(row.get("monotonic_time_sec")) for row in rows])
        status_dt = np.diff(mono)
        status_dt = status_dt[np.isfinite(status_dt) & (status_dt > 0)]
        status_summary[name] = {
            "sample_count": len(raw_rows),
            "raw_sample_count": len(raw_rows),
            "valid_sample_count": len(rows),
            "invalid_count": len(invalid_rows),
            "invalid_reason": STATUS_PLACEHOLDER_REASON if invalid_rows else None,
            "mean_frequency_hz": float(1.0 / np.mean(status_dt)) if status_dt.size else None,
            "message_age_p95_s": _percentile(
                np.array([_number(row.get("message_age_s")) for row in rows]), 95
            ),
            "wireless_fields": list(wireless_fields),
        }
        _metric(
            metrics,
            "communication",
            name,
            "all",
            "status_zero_placeholder_count",
            len(invalid_rows),
            "count",
            "Rows retained in the source CSV but excluded from derived Status statistics: "
            + STATUS_PLACEHOLDER_REASON + ".",
        )
        if invalid_rows:
            first_invalid_time = _number(invalid_rows[0].get("monotonic_time_sec"))
            time_origin = _number(dataset["receive_monotonic"][0])
            anomaly_time = (
                first_invalid_time - time_origin
                if math.isfinite(first_invalid_time) and math.isfinite(time_origin)
                else None
            )
            anomalies.append({
                "time_sec": anomaly_time,
                "category": "status_zero_placeholder",
                "severity": "WARN",
                "entity": name,
                "value": len(invalid_rows),
                "threshold": 0,
                "description": (
                    "Raw rows were preserved but excluded from Status timing, wireless, "
                    "and battery statistics because " + STATUS_PLACEHOLDER_REASON + "."
                ),
            })
        stale_threshold = float(analysis_cfg["status_stale_threshold_s"])
        for row in rows:
            age = _number(row.get("message_age_s"))
            if math.isfinite(age) and age > stale_threshold:
                anomalies.append({
                    "time_sec": (
                        _number(row.get("monotonic_time_sec"))
                        - dataset["receive_monotonic"][0]
                    ),
                    "category": "stale_status",
                    "severity": "ERROR",
                    "entity": name,
                    "value": age,
                    "threshold": stale_threshold,
                    "description": "Status message age exceeded the configured limit (s).",
                })
        _metric(metrics, "communication", name, "all", "status_mean_frequency",
                status_summary[name]["mean_frequency_hz"], "Hz",
                "Inverse mean interval between received Status messages.")
        for field in wireless_fields:
            values = np.array([_number(row.get(field)) for row in rows])
            if values.size:
                _metric(metrics, "wireless", name, "all", f"{field}_mean",
                        float(np.nanmean(values)), "raw",
                        "Preserved directly from crazyflie_interfaces/msg/Status.")
    summary["time_and_communication"]["status"] = status_summary
    summary["time_and_communication"]["status_placeholder_filter"] = {
        "raw_sample_count": len(status_rows),
        "valid_sample_count": len(valid_status_rows),
        "invalid_count": len(invalid_status_rows),
        "invalid_reason": STATUS_PLACEHOLDER_REASON if invalid_status_rows else None,
        "zero_fields": list(STATUS_PLACEHOLDER_ZERO_FIELDS),
        "source_csv_modified": False,
    }
    summary["time_and_communication"]["wireless_fields_available_in_message"] = list(wireless_fields)

    drop_total = int(recorder_summary.get("drop_count_total", 0))
    if not recorder_summary and queue_rows:
        drop_total = _integer(queue_rows[-1].get("drop_count_total"))
    summary["time_and_communication"]["queue_drop_count"] = drop_total
    _metric(metrics, "logging", "async_csv_queue", "all", "drop_count", drop_total, "count",
            "Total bounded logging queue rows rejected because the queue was full.")
    if drop_total > int(analysis_cfg["queue_drop_anomaly_threshold"]):
        anomalies.append({
            "time_sec": time_rel[-1], "category": "logging_drop", "severity": "ERROR",
            "entity": "async_csv_queue", "value": drop_total,
            "threshold": int(analysis_cfg["queue_drop_anomaly_threshold"]),
            "description": "Non-zero asynchronous CSV queue drop count.",
        })

    for name in ROBOT_NAMES:
        missing_indices = np.where(~dataset["presence"][name])[0]
        for index in missing_indices:
            anomalies.append({
                "time_sec": time_rel[index], "category": "missing_rigid_body",
                "severity": "ERROR", "entity": name, "value": 0, "threshold": 1,
                "description": f"{name} was absent from this /poses frame.",
            })

    # B/C. Response delay and motion performance.
    event_commands = command_events(events_rows)
    references = command_references(commands_rows)
    segment_specs = (
        ("FORWARD_COMMAND", "FORWARD_MOTION", "outbound", "GOAL_HOVER"),
        ("RETURN_COMMAND", "RETURN_MOTION", "return", "FINAL_HOVER"),
    )
    response_delays: defaultdict[str, dict[str, float]] = defaultdict(dict)
    segment_metrics: defaultdict[str, dict[str, dict[str, float]]] = defaultdict(dict)
    motion_threshold = float(analysis_cfg["motion_start_speed_mps"])
    motion_frames = int(analysis_cfg["motion_start_consecutive_frames"])
    stopped_threshold = float(analysis_cfg["stopped_speed_mps"])
    settle_tolerance = float(analysis_cfg["position_settle_tolerance_m"])
    settle_hold = float(analysis_cfg["settle_hold_time_s"])
    response_margin = float(analysis_cfg["response_search_margin_s"])

    for command_phase, motion_phase, segment_name, hover_phase in segment_specs:
        event = event_commands.get(command_phase)
        if event is None:
            summary["unavailable"].append(f"{segment_name}: command event unavailable")
            continue
        motion_mask = phase == motion_phase
        analysis_mask = (dataset["receive_monotonic"] >= event["monotonic_time"]) & (
            dataset["receive_monotonic"]
            <= event["monotonic_time"] + event["duration"] + settle_hold + response_margin
        )
        analysis_indices = np.where(analysis_mask)[0]
        if not analysis_indices.size:
            continue
        start_search_index = int(analysis_indices[0])
        for entity in (*ROBOT_NAMES, "centroid"):
            kin = kinematics[entity]
            speed = kin["speed"]
            acceleration_magnitude = kin["acceleration_magnitude"]
            start_index = _sustained_frame_start(
                (speed > motion_threshold) & analysis_mask,
                motion_frames,
                start_search_index,
            )
            response_delay = (
                dataset["receive_monotonic"][start_index] - event["monotonic_time"]
                if start_index is not None else math.nan
            )
            response_delays[segment_name][entity] = response_delay

            segment_indices = np.where(motion_mask)[0]
            if not segment_indices.size:
                continue
            segment_speed = speed[segment_indices]
            segment_acceleration = acceleration_magnitude[segment_indices]
            peak_local = int(np.nanargmax(segment_speed))
            peak_index = int(segment_indices[peak_local])
            stop_index = _sustained_time_start(
                time_s,
                (speed < stopped_threshold) & analysis_mask,
                settle_hold,
                peak_index,
            )

            reference = references.get(command_phase, {}).get(entity)
            if entity == "centroid":
                robot_refs = list(references.get(command_phase, {}).values())
                if robot_refs:
                    reference = {
                        "start": np.mean([item["start"] for item in robot_refs], axis=0),
                        "target": np.mean([item["target"] for item in robot_refs], axis=0),
                        "delta": np.mean([item["delta"] for item in robot_refs], axis=0),
                    }
            position = kin["position_filtered"]
            overshoot = lateral_rmse = settle_time = endpoint_error = math.nan
            if reference is not None:
                delta_xy = reference["delta"][:2]
                distance_xy = float(np.linalg.norm(delta_xy))
                direction_xy = delta_xy / distance_xy if distance_xy > 1e-9 else np.array([1.0, 0.0])
                relative_xy = position[segment_indices, :2] - reference["start"][:2]
                progress = relative_xy @ direction_xy
                overshoot = max(0.0, float(np.nanmax(progress) - distance_xy))
                lateral = relative_xy - progress[:, None] * direction_xy[None, :]
                lateral_rmse = float(np.sqrt(np.nanmean(np.sum(lateral**2, axis=1))))
                settle_condition = (
                    np.linalg.norm(position - reference["target"], axis=1) <= settle_tolerance
                ) & (speed < stopped_threshold) & analysis_mask
                settle_index = _sustained_time_start(
                    time_s, settle_condition, settle_hold, peak_index
                )
                settle_time = (
                    dataset["receive_monotonic"][settle_index] - event["monotonic_time"]
                    if settle_index is not None else math.nan
                )
                hover_indices = np.where(phase == hover_phase)[0]
                if hover_indices.size:
                    endpoint_error = float(
                        np.linalg.norm(position[hover_indices[-1], :2] - reference["target"][:2])
                    )

            result = {
                "response_delay_s": response_delay,
                "max_speed_mps": float(np.nanmax(segment_speed)),
                "p95_speed_mps": _percentile(segment_speed, 95),
                "peak_acceleration_mps2": float(np.nanmax(segment_acceleration)),
                "p95_acceleration_mps2": _percentile(segment_acceleration, 95),
                "acceleration_time_s": (
                    time_s[peak_index] - time_s[start_index]
                    if start_index is not None else math.nan
                ),
                "deceleration_time_s": (
                    time_s[stop_index] - time_s[peak_index]
                    if stop_index is not None else math.nan
                ),
                "stop_time_from_command_s": (
                    dataset["receive_monotonic"][stop_index] - event["monotonic_time"]
                    if stop_index is not None else math.nan
                ),
                "overshoot_m": overshoot,
                "settling_time_from_command_s": settle_time,
                "endpoint_error_m": endpoint_error,
                "lateral_path_rmse_m": lateral_rmse,
            }
            segment_metrics[segment_name][entity] = result
            units = {
                "response_delay_s": "s", "max_speed_mps": "m/s", "p95_speed_mps": "m/s",
                "peak_acceleration_mps2": "m/s^2", "p95_acceleration_mps2": "m/s^2",
                "acceleration_time_s": "s", "deceleration_time_s": "s",
                "stop_time_from_command_s": "s", "overshoot_m": "m",
                "settling_time_from_command_s": "s", "endpoint_error_m": "m",
                "lateral_path_rmse_m": "m",
            }
            for metric_name, value in result.items():
                _metric(
                    metrics, "motion", entity, segment_name, metric_name, value,
                    units[metric_name],
                    "See CALIBRATION_ANALYSIS.md for the exact threshold and timing definition.",
                )

    summary["response_delay"] = dict(response_delays)
    summary["motion_performance"] = dict(segment_metrics)

    # Endpoint errors and outbound/return overlap.
    overlay_rmse = {}
    if "outbound" in segment_metrics and "return" in segment_metrics:
        overlay_minimum = int(analysis_cfg["overlay_minimum_samples"])
        overlay_points = int(analysis_cfg["overlay_resample_points"])
        for entity in (*ROBOT_NAMES, "centroid"):
            outbound_idx = np.where(phase == "FORWARD_MOTION")[0]
            return_idx = np.where(phase == "RETURN_MOTION")[0]
            if outbound_idx.size < overlay_minimum or return_idx.size < overlay_minimum:
                continue
            out = kinematics[entity]["position_filtered"][outbound_idx, :2]
            ret = kinematics[entity]["position_filtered"][return_idx, :2][::-1]
            progress = np.linspace(0.0, 1.0, overlay_points)
            out_interp = np.column_stack([
                np.interp(progress, np.linspace(0.0, 1.0, len(out)), out[:, axis])
                for axis in range(2)
            ])
            ret_interp = np.column_stack([
                np.interp(progress, np.linspace(0.0, 1.0, len(ret)), ret[:, axis])
                for axis in range(2)
            ])
            overlay_rmse[entity] = float(
                np.sqrt(np.mean(np.sum((out_interp - ret_interp) ** 2, axis=1)))
            )
            _metric(metrics, "motion", entity, "round_trip", "outbound_return_overlay_rmse",
                    overlay_rmse[entity], "m",
                    f"XY RMSE after normalizing outbound and reversed return paths to {overlay_points} samples.")
    else:
        summary["unavailable"].append("outbound_return_overlay_rmse: no return segment")
    summary["motion_performance"]["outbound_return_overlay_rmse_m"] = overlay_rmse

    # Explicit start-return and goal endpoint errors.
    for name in (*ROBOT_NAMES, "centroid"):
        if "outbound" in segment_metrics and name in segment_metrics["outbound"]:
            _metric(metrics, "endpoint", name, "outbound", "goal_error",
                    segment_metrics["outbound"][name]["endpoint_error_m"], "m",
                    "XY error at the final sample of GOAL_HOVER relative to the recorded command endpoint.")
        if "return" in segment_metrics and name in segment_metrics["return"]:
            value = segment_metrics["return"][name]["endpoint_error_m"]
            _metric(metrics, "endpoint", name, "return", "start_return_error", value, "m",
                    "XY error at the final sample of FINAL_HOVER relative to the recorded return endpoint.")

    # D. Formation and pairwise performance.
    pre_hover_idx = np.where(phase == "PRE_HOVER")[0]
    reference_minimum = int(analysis_cfg["formation_reference_minimum_samples"])
    reference_idx = (
        pre_hover_idx[-max(reference_minimum, len(pre_hover_idx) // 3):]
        if pre_hover_idx.size
        else np.arange(min(reference_minimum, len(time_s)))
    )
    ref_offsets = {
        name: np.nanmedian(
            kinematics[name]["position_filtered"][reference_idx]
            - kinematics["centroid"]["position_filtered"][reference_idx], axis=0
        )
        for name in ROBOT_NAMES
    }
    shape_errors = {}
    for name in ROBOT_NAMES:
        offset = (
            kinematics[name]["position_filtered"]
            - kinematics["centroid"]["position_filtered"]
        )
        shape_errors[name] = np.linalg.norm(offset - ref_offsets[name], axis=1)
    formation_error = np.sqrt(np.mean(np.column_stack([
        shape_errors[name] ** 2 for name in ROBOT_NAMES
    ]), axis=1))
    pairwise = {}
    for first, second in PAIR_NAMES:
        label = f"{first}-{second}"
        pairwise[label] = np.linalg.norm(
            kinematics[first]["position_filtered"]
            - kinematics[second]["position_filtered"], axis=1
        )
    min_pairwise = min(float(np.nanmin(values)) for values in pairwise.values())
    summary["formation"] = {
        "shape_error_rms_m": float(np.sqrt(np.nanmean(formation_error**2))),
        "shape_error_max_m": float(np.nanmax(formation_error)),
        "minimum_pairwise_distance_m": min_pairwise,
        "pairwise_nominal_m": {
            label: float(np.nanmedian(values[reference_idx])) for label, values in pairwise.items()
        },
    }
    _metric(metrics, "formation", "formation", "all", "shape_error_rms",
            summary["formation"]["shape_error_rms_m"], "m",
            "RMS across three deviations from each pre-hover centroid-relative 3D offset.")
    _metric(metrics, "formation", "formation", "all", "minimum_pairwise_distance",
            min_pairwise, "m", "Minimum filtered 3D distance over all three vehicle pairs.")
    threshold_distance = float(analysis_cfg["minimum_pairwise_distance_m"])
    for label, values in pairwise.items():
        for index in np.where(values < threshold_distance)[0]:
            anomalies.append({
                "time_sec": time_rel[index], "category": "pairwise_distance",
                "severity": "ERROR", "entity": label, "value": values[index],
                "threshold": threshold_distance,
                "description": "Filtered pairwise distance below configured minimum.",
            })

    differences = {}
    for segment in ("outbound", "return"):
        if segment not in segment_metrics:
            continue
        per_robot = segment_metrics[segment]
        fields = {
            "response_delay_difference_s": "response_delay_s",
            "maximum_speed_difference_mps": "max_speed_mps",
            "peak_acceleration_difference_mps2": "peak_acceleration_mps2",
            "overshoot_difference_m": "overshoot_m",
            "settling_time_difference_s": "settling_time_from_command_s",
        }
        differences[segment] = {}
        for output_name, source_name in fields.items():
            values = np.array([
                per_robot[name].get(source_name, math.nan) for name in ROBOT_NAMES
            ])
            finite = values[np.isfinite(values)]
            difference = float(np.max(finite) - np.min(finite)) if finite.size else math.nan
            differences[segment][output_name] = difference
            _metric(metrics, "formation", "three_vehicle_spread", segment,
                    output_name, difference,
                    "s" if output_name.endswith("_s") else
                    ("m/s" if "speed" in output_name else
                     ("m/s^2" if "acceleration" in output_name else "m")),
                    "Maximum minus minimum across nokov1/nokov2/nokov3.")
    summary["formation"]["vehicle_metric_differences"] = differences

    # E. Battery.
    for name in ROBOT_NAMES:
        rows = [row for row in valid_status_rows if row.get("robot_name") == name]
        voltage = np.array([_number(row.get("battery_voltage")) for row in rows])
        voltage = voltage[np.isfinite(voltage)]
        battery = {
            "start_voltage_v": float(voltage[0]) if voltage.size else None,
            "minimum_voltage_v": float(np.min(voltage)) if voltage.size else None,
            "end_voltage_v": float(voltage[-1]) if voltage.size else None,
            "voltage_drop_v": float(voltage[0] - voltage[-1]) if voltage.size else None,
        }
        summary["battery"][name] = battery
        for metric_name, value in battery.items():
            _metric(metrics, "battery", name, "all", metric_name, value, "V",
                    "Derived from Status.battery_voltage after excluding obvious all-zero placeholders.")
    voltage_range_metrics = {
        "start_voltage_range_v": "start_voltage_v",
        "minimum_voltage_range_v": "minimum_voltage_v",
        "end_voltage_range_v": "end_voltage_v",
    }
    three_vehicle_ranges = []
    for output_name, source_name in voltage_range_metrics.items():
        values = [
            summary["battery"].get(name, {}).get(source_name)
            for name in ROBOT_NAMES
        ]
        finite = [value for value in values if value is not None]
        value_range = float(max(finite) - min(finite)) if finite else None
        summary["battery"][output_name] = value_range
        if value_range is not None:
            three_vehicle_ranges.append(value_range)
        _metric(
            metrics,
            "battery",
            "three_vehicle_spread",
            "all",
            output_name,
            value_range,
            "V",
            f"Maximum minus minimum {source_name} across nokov1/nokov2/nokov3.",
        )
    summary["battery"]["maximum_three_vehicle_voltage_difference_v"] = (
        float(max(three_vehicle_ranges)) if three_vehicle_ranges else None
    )

    # F. Files and figures.
    _plot_command_timeline(output_dir, time_rel, phase, events_rows, dataset)
    _plot_position(output_dir, time_rel, kinematics)
    _plot_scalar_series(output_dir / "velocity.png", time_rel, kinematics, "speed",
                        "Speed (m/s)", "Filtered speed")
    _plot_scalar_series(output_dir / "acceleration.png", time_rel, kinematics,
                        "acceleration_magnitude", "Acceleration (m/s²)",
                        "Acceleration from filtered velocity")
    _plot_response_delay(output_dir, response_delays)
    _plot_formation_error(output_dir, time_rel, formation_error, shape_errors)
    _plot_pairwise(output_dir, time_rel, pairwise, threshold_distance)
    _plot_battery(output_dir, valid_status_rows)
    _plot_dt_jitter(output_dir, time_rel[1:], positive_dt, analysis_cfg)
    _plot_overlay(output_dir, kinematics, phase)

    summary = _finite_or_none(summary)
    (output_dir / "summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    _write_csv(
        output_dir / "metrics.csv", metrics,
        ("category", "entity", "segment", "metric", "value", "unit", "definition"),
    )
    _write_csv(
        output_dir / "anomalies.csv", anomalies,
        ("time_sec", "category", "severity", "entity", "value", "threshold", "description"),
    )
    return summary


def _phase_spans(time_rel: np.ndarray, phase: np.ndarray):
    if not len(time_rel):
        return []
    spans = []
    start = 0
    for index in range(1, len(phase) + 1):
        if index == len(phase) or phase[index] != phase[start]:
            spans.append((str(phase[start]), float(time_rel[start]), float(time_rel[index - 1])))
            start = index
    return spans


def _plot_command_timeline(output_dir, time_rel, phase, events_rows, dataset):
    colors = {
        "PRE_TAKEOFF": "#bbbbbb", "TAKEOFF": "#66c2a5", "PRE_HOVER": "#8da0cb",
        "FORWARD_COMMAND": "#fc8d62", "FORWARD_MOTION": "#e78ac3",
        "GOAL_HOVER": "#a6d854", "RETURN_COMMAND": "#ffd92f",
        "RETURN_MOTION": "#e5c494", "FINAL_HOVER": "#b3b3b3",
        "LAND": "#80b1d3", "FINISHED": "#4daf4a", "ABORTED": "#e41a1c",
    }
    fig, axis = plt.subplots(figsize=(10, 2.8), constrained_layout=True)
    for phase_name, start, end in _phase_spans(time_rel, phase):
        axis.barh(0, max(end - start, 1e-3), left=start, height=0.45,
                  color=colors.get(phase_name, "#cccccc"), label=phase_name)
        if end - start > 0.4:
            axis.text((start + end) / 2, 0, phase_name, ha="center", va="center",
                      fontsize=7, rotation=20)
    first_mono = dataset["receive_monotonic"][0]
    for row in events_rows:
        if row.get("event_type") == "COMMAND_CALL_BEGIN":
            command_t = _number(row.get("command_call_before_monotonic_sec")) - first_mono
            axis.axvline(command_t, color="black", lw=0.8, ls="--")
    axis.set_yticks([])
    axis.set_xlabel("Time from first /poses frame (s)")
    axis.set_title("Experiment phase and command timeline")
    fig.savefig(output_dir / "command_timeline.png", dpi=300)
    plt.close(fig)


def _plot_position(output_dir, time_rel, kinematics):
    fig, axes = plt.subplots(3, 1, figsize=(9, 7), sharex=True, constrained_layout=True)
    for entity, style in (("nokov1", "-"), ("nokov2", "-"), ("nokov3", "-"), ("centroid", "--")):
        for axis_index, axis_name in enumerate("XYZ"):
            axes[axis_index].plot(
                time_rel, kinematics[entity]["position_filtered"][:, axis_index],
                style, lw=1.0 if entity != "centroid" else 1.6, label=entity,
            )
            if entity != "centroid":
                axes[axis_index].plot(
                    time_rel, kinematics[entity]["position_raw"][:, axis_index],
                    color=axes[axis_index].lines[-1].get_color(), alpha=0.15, lw=0.4,
                )
            axes[axis_index].set_ylabel(f"{axis_name} (m)")
            axes[axis_index].grid(alpha=0.25)
    axes[0].legend(ncol=4, fontsize=8)
    axes[-1].set_xlabel("Time (s)")
    fig.suptitle("Raw and Savitzky-Golay filtered position")
    fig.savefig(output_dir / "position_xyz.png", dpi=300)
    plt.close(fig)


def _plot_scalar_series(path, time_rel, kinematics, field, ylabel, title):
    fig, axis = plt.subplots(figsize=(9, 4), constrained_layout=True)
    for entity in (*ROBOT_NAMES, "centroid"):
        axis.plot(time_rel, kinematics[entity][field],
                  ls="--" if entity == "centroid" else "-", label=entity)
    axis.set_xlabel("Time (s)")
    axis.set_ylabel(ylabel)
    axis.set_title(title)
    axis.grid(alpha=0.25)
    axis.legend(ncol=4, fontsize=8)
    fig.savefig(path, dpi=300)
    plt.close(fig)


def _plot_response_delay(output_dir, response_delays):
    fig, axis = plt.subplots(figsize=(7, 4), constrained_layout=True)
    segments = [name for name in ("outbound", "return") if name in response_delays]
    x = np.arange(len(ROBOT_NAMES) + 1)
    width = 0.35
    for index, segment in enumerate(segments):
        values = [response_delays[segment].get(name, math.nan) for name in (*ROBOT_NAMES, "centroid")]
        axis.bar(x + (index - (len(segments) - 1) / 2) * width, values, width, label=segment)
    axis.set_xticks(x, (*ROBOT_NAMES, "centroid"))
    axis.set_ylabel("Response delay (s)")
    axis.set_title("Command-to-motion response delay")
    axis.grid(axis="y", alpha=0.25)
    if segments:
        axis.legend()
    fig.savefig(output_dir / "response_delay.png", dpi=300)
    plt.close(fig)


def _plot_formation_error(output_dir, time_rel, formation_error, shape_errors):
    fig, axis = plt.subplots(figsize=(9, 4), constrained_layout=True)
    axis.plot(time_rel, formation_error, color="black", lw=1.5, label="formation RMS")
    for name in ROBOT_NAMES:
        axis.plot(time_rel, shape_errors[name], lw=0.8, label=name)
    axis.set_xlabel("Time (s)")
    axis.set_ylabel("Shape error (m)")
    axis.set_title("Centroid-relative formation shape error")
    axis.grid(alpha=0.25)
    axis.legend(ncol=4, fontsize=8)
    fig.savefig(output_dir / "formation_error.png", dpi=300)
    plt.close(fig)


def _plot_pairwise(output_dir, time_rel, pairwise, threshold):
    fig, axis = plt.subplots(figsize=(9, 4), constrained_layout=True)
    for label, values in pairwise.items():
        axis.plot(time_rel, values, label=label)
    axis.axhline(threshold, color="red", ls="--", lw=1, label="configured minimum")
    axis.set_xlabel("Time (s)")
    axis.set_ylabel("3D distance (m)")
    axis.set_title("Pairwise vehicle distances")
    axis.grid(alpha=0.25)
    axis.legend(fontsize=8)
    fig.savefig(output_dir / "pairwise_distance.png", dpi=300)
    plt.close(fig)


def _plot_battery(output_dir, status_rows):
    fig, axis = plt.subplots(figsize=(9, 4), constrained_layout=True)
    starts = []
    for name in ROBOT_NAMES:
        rows = [row for row in status_rows if row.get("robot_name") == name]
        if not rows:
            continue
        time_mono = np.array([_number(row.get("monotonic_time_sec")) for row in rows])
        starts.append(time_mono[0])
    origin = min(starts) if starts else 0.0
    for name in ROBOT_NAMES:
        rows = [row for row in status_rows if row.get("robot_name") == name]
        time_mono = np.array([_number(row.get("monotonic_time_sec")) for row in rows])
        voltage = np.array([_number(row.get("battery_voltage")) for row in rows])
        if len(rows):
            axis.plot(time_mono - origin, voltage, marker="o", ms=2.5, label=name)
    axis.set_xlabel("Time from first Status sample (s)")
    axis.set_ylabel("Battery voltage (V)")
    axis.set_title("Battery voltage (all-zero Status placeholders excluded)")
    axis.grid(alpha=0.25)
    axis.legend(fontsize=8)
    fig.savefig(output_dir / "battery_voltage.png", dpi=300)
    plt.close(fig)


def _plot_dt_jitter(output_dir, time_rel, dt, analysis_cfg):
    count = min(len(time_rel), len(dt))
    fig, axes = plt.subplots(2, 1, figsize=(9, 6), constrained_layout=True)
    axes[0].plot(time_rel[:count], dt[:count] * 1000.0, lw=0.7)
    for threshold in analysis_cfg["dt_gap_thresholds_ms"]:
        axes[0].axhline(float(threshold), ls="--", lw=0.8, label=f"{threshold:g} ms")
    axes[0].set_xlabel("Time (s)")
    axes[0].set_ylabel("dt (ms)")
    axes[0].set_title("/poses inter-frame timing")
    axes[0].legend(fontsize=8)
    axes[0].grid(alpha=0.25)
    axes[1].hist(dt * 1000.0, bins=60, color="#4c72b0")
    axes[1].set_xlabel("dt (ms)")
    axes[1].set_ylabel("Count")
    axes[1].set_title("dt distribution")
    fig.savefig(output_dir / "dt_jitter.png", dpi=300)
    plt.close(fig)


def _plot_overlay(output_dir, kinematics, phase):
    fig, axis = plt.subplots(figsize=(7, 5), constrained_layout=True)
    outbound = np.where(phase == "FORWARD_MOTION")[0]
    returned = np.where(phase == "RETURN_MOTION")[0]
    if outbound.size and returned.size:
        for name in (*ROBOT_NAMES, "centroid"):
            pos = kinematics[name]["position_filtered"]
            axis.plot(pos[outbound, 0], pos[outbound, 1], lw=1.1, label=f"{name} outbound")
            axis.plot(pos[returned, 0], pos[returned, 1], lw=0.9, ls="--",
                      label=f"{name} return")
    else:
        axis.text(0.5, 0.5, "Return segment unavailable for this one-way trial",
                  transform=axis.transAxes, ha="center", va="center")
    axis.set_xlabel("World X (m)")
    axis.set_ylabel("World Y (m)")
    axis.set_title("Outbound and return trajectory overlay")
    axis.grid(alpha=0.25)
    if outbound.size and returned.size:
        axis.legend(ncol=2, fontsize=7)
    axis.axis("equal")
    fig.savefig(output_dir / "outbound_return_overlay.png", dpi=300)
    plt.close(fig)


def _parse_args():
    parser = argparse.ArgumentParser(
        description="Analyze transport recorder CSV files or equivalent synchronized rosbag CSV export."
    )
    parser.add_argument("input", type=Path, help="Recorder directory or directory containing exported CSVs.")
    parser.add_argument("--config", type=Path, default=None)
    parser.add_argument("--output-dir", type=Path, default=None)
    parser.add_argument("--poses-csv", type=Path, default=None)
    parser.add_argument("--status-csv", type=Path, default=None)
    parser.add_argument("--events-csv", type=Path, default=None)
    parser.add_argument("--commands-csv", type=Path, default=None)
    parser.add_argument(
        "--exclude-phase",
        action="append",
        default=[],
        help=(
            "Exclude all rows carrying this phase before analysis and plotting; "
            "repeat the option to exclude multiple phases. Raw CSV files are unchanged."
        ),
    )
    return parser.parse_args()


def main() -> None:
    args = _parse_args()
    input_path = args.input.expanduser().resolve()
    input_dir = input_path.parent if input_path.is_file() else input_path
    config_path = args.config
    if config_path is None:
        candidate = input_dir / "baseline_experiment.yaml"
        config_path = (
            candidate
            if candidate.exists()
            else Path(__file__).resolve().parents[2]
            / "config"
            / "baseline_experiment.yaml"
        )
    config_path = config_path.expanduser().resolve()
    output_dir = (
        args.output_dir.expanduser().resolve()
        if args.output_dir is not None else input_dir / "analysis"
    )
    summary = analyze(
        input_dir,
        config_path,
        output_dir,
        poses_path=(args.poses_csv.expanduser().resolve() if args.poses_csv else (input_path if input_path.is_file() else None)),
        status_path=args.status_csv.expanduser().resolve() if args.status_csv else None,
        events_path=args.events_csv.expanduser().resolve() if args.events_csv else None,
        commands_path=args.commands_csv.expanduser().resolve() if args.commands_csv else None,
        excluded_phases=args.exclude_phase,
    )
    print(f"Analysis complete: {output_dir}")
    poses_summary = summary["time_and_communication"]["poses"]
    print(f"/poses mean rate: {poses_summary['mean_frequency_hz']:.3f} Hz")
    print(f"/poses p99 dt: {poses_summary['dt_p99_s'] * 1000.0:.3f} ms")
    print(f"logging queue drops: {summary['time_and_communication']['queue_drop_count']}")


if __name__ == "__main__":
    main()
