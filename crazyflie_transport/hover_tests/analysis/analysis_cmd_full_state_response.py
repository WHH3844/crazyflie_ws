#!/usr/bin/env python3
"""Offline Stage 2B ``cmd_full_state`` response identification.

The module intentionally has no ROS imports.  It consumes the CSV files written
by the Stage 2B recorder (or equivalent CSV exports), preserves missing-data
semantics, and never treats host publish/subscriber timestamps as firmware
receive timestamps.

Two models are reported:

* a delayed first-order velocity response, and
* an ``equivalent empirical outer-loop response model``.

The latter is an input/output fit; its coefficients are not firmware PID gains.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
from pathlib import Path
from typing import Any, Iterable, Mapping, Optional, Sequence

os.environ.setdefault("MPLBACKEND", "Agg")

import matplotlib.pyplot as plt
import numpy as np
import yaml
from scipy.optimize import least_squares
from scipy.signal import savgol_filter


AXES = ("x", "y", "z")
FULL_STATE_NUMERIC_FIELDS = (
    "header_stamp_sec",
    "position_x", "position_y", "position_z",
    "orientation_qx", "orientation_qy", "orientation_qz", "orientation_qw",
    "velocity_x", "velocity_y", "velocity_z",
    "angular_velocity_x", "angular_velocity_y", "angular_velocity_z",
    "acceleration_x", "acceleration_y", "acceleration_z",
)
STATUS_NUMERIC_FIELDS = (
    "battery_voltage", "pm_state", "supervisor_info", "rssi",
    "num_rx_broadcast", "num_tx_broadcast", "num_rx_unicast",
    "num_tx_unicast", "latency_unicast_ms",
)
STATUS_PLACEHOLDER_FIELDS = (
    "battery_voltage", "rssi", "num_rx_broadcast", "num_tx_broadcast",
    "num_rx_unicast", "num_tx_unicast", "latency_unicast_ms",
)
AUDITED_FIRMWARE_RELEASE = "2025.09.1"
AUDITED_FIRMWARE_REVISION = "6532d3876741"
STATUS_MSG_SUPERVISOR_MASK = 0x007F
AUDITED_FIRMWARE_SUPERVISOR_EXTENSION_BITS = {
    "crashed": 0x0080,
    "high_level_active": 0x0100,
    "trajectory_finished": 0x0200,
    "high_level_disabled": 0x0400,
}
AUDITED_FIRMWARE_SUPERVISOR_MASK = (
    STATUS_MSG_SUPERVISOR_MASK
    | sum(AUDITED_FIRMWARE_SUPERVISOR_EXTENSION_BITS.values())
)
OUTPUT_PLOTS = (
    "command_vs_actual_velocity.png",
    "command_vs_actual_position.png",
    "command_vs_actual_acceleration.png",
    "response_onset.png",
    "cross_correlation.png",
    "model_fit_velocity.png",
    "model_fit_acceleration.png",
    "residuals.png",
    "stream_jitter.png",
    "mocap_jitter.png",
    "battery_voltage.png",
)

# Only these phases are the commanded identification trajectory.  Warmup,
# re-anchoring, recovery, and the low-level landing stream are deliberately
# retained in the raw recording but excluded from response/model estimation.
IDENTIFICATION_PROFILE_PHASES = (
    "PROFILE_HOLD_BEFORE",
    "PROFILE_RAMP_UP",
    "PROFILE_CONSTANT",
    "PROFILE_RAMP_DOWN",
    "PROFILE_HOLD_AFTER",
)


DEFAULT_ANALYSIS = {
    "command_velocity_onset_mps": 0.005,
    "command_acceleration_onset_mps2": 0.01,
    "response_fraction": 0.10,
    "response_absolute_floor_mps": 0.005,
    "response_consecutive_frames": 3,
    "causal_velocity_window_samples": 9,
    "baseline_snr_min": 3.0,
    "baseline_noise_multiplier": 3.0,
    "stopped_speed_mps": 0.02,
    "savgol_window_length": 11,
    "savgol_polyorder": 3,
    "candidate_delay_max_s": 0.80,
    "candidate_delay_step_s": 0.005,
    "train_fraction": 0.70,
    "settling_fraction": 0.05,
    "settling_absolute_floor_mps": 0.005,
    "settling_hold_time_s": 0.50,
    "generated_topic_tolerance": 1.0e-9,
    "reference_position_velocity_tolerance_mps": 0.005,
    "reference_velocity_acceleration_tolerance_mps2": 0.060,
    "stream_missed_period_factor": 1.5,
    "minimum_model_samples": 30,
}


def _read_csv(path: Path) -> list[dict[str, str]]:
    if not path.exists():
        return []
    with path.open("r", newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def _write_csv(path: Path, rows: list[Mapping[str, Any]], fieldnames: Iterable[str]) -> None:
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(fieldnames), extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)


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


def _uint16_mask(value: Any, field_name: str) -> int:
    if isinstance(value, bool):
        raise ValueError(f"{field_name} must be a uint16 integer mask, not bool")
    try:
        if isinstance(value, str):
            parsed = int(value, 0)
        elif isinstance(value, int):
            parsed = value
        else:
            raise TypeError
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{field_name} must be a uint16 integer mask") from exc
    if parsed < 0 or parsed > 0xFFFF:
        raise ValueError(f"{field_name} must be in uint16 range 0x0000..0xffff")
    return parsed


def _load_firmware_contract(config: Mapping[str, Any]) -> dict[str, Any]:
    firmware = config.get("firmware_contract")
    if not isinstance(firmware, Mapping):
        raise ValueError("firmware_contract must be present and be a mapping")
    release = str(firmware.get("release", "")).strip()
    revision = str(firmware.get("revision", "")).strip().lower()
    if release != AUDITED_FIRMWARE_RELEASE:
        raise ValueError(
            f"firmware_contract.release must match the audited release "
            f"{AUDITED_FIRMWARE_RELEASE}"
        )
    if revision != AUDITED_FIRMWARE_REVISION:
        raise ValueError(
            f"firmware_contract.revision must match the audited revision "
            f"{AUDITED_FIRMWARE_REVISION}"
        )

    supervisor = firmware.get("supervisor_info")
    if not isinstance(supervisor, Mapping):
        raise ValueError("firmware_contract.supervisor_info must be a mapping")
    documented_mask = _uint16_mask(
        supervisor.get("status_msg_documented_mask"),
        "firmware_contract.supervisor_info.status_msg_documented_mask",
    )
    audited_mask = _uint16_mask(
        supervisor.get("audited_firmware_known_mask"),
        "firmware_contract.supervisor_info.audited_firmware_known_mask",
    )
    extension_config = supervisor.get("audited_extension_bits")
    if not isinstance(extension_config, Mapping):
        raise ValueError(
            "firmware_contract.supervisor_info.audited_extension_bits must be a mapping"
        )
    extension_bits = {
        str(name): _uint16_mask(
            value, f"firmware_contract.supervisor_info.audited_extension_bits.{name}"
        )
        for name, value in extension_config.items()
    }

    if documented_mask != STATUS_MSG_SUPERVISOR_MASK:
        raise ValueError(
            "firmware_contract Status.msg documented mask must be 0x007f for this interface"
        )
    if extension_bits != AUDITED_FIRMWARE_SUPERVISOR_EXTENSION_BITS:
        raise ValueError(
            "firmware_contract audited extension bits must match the reviewed firmware contract: "
            "crashed=0x0080, high_level_active=0x0100, trajectory_finished=0x0200, "
            "high_level_disabled=0x0400"
        )
    if audited_mask != AUDITED_FIRMWARE_SUPERVISOR_MASK:
        raise ValueError(
            "firmware_contract audited firmware known mask must be 0x07ff"
        )
    extension_mask = audited_mask & ~documented_mask
    if extension_mask != sum(extension_bits.values()):
        raise ValueError(
            "firmware_contract audited extension bits must exactly cover known_mask minus documented_mask"
        )

    return {
        "validated": True,
        "firmware_release": release,
        "firmware_revision": revision,
        "documented_mask": documented_mask,
        "documented_mask_hex": f"0x{documented_mask:04x}",
        "audited_firmware_known_mask": audited_mask,
        "audited_firmware_known_mask_hex": f"0x{audited_mask:04x}",
        "documented_vs_firmware_extension_mask": extension_mask,
        "documented_vs_firmware_extension_mask_hex": f"0x{extension_mask:04x}",
        "audited_extension_bits": dict(extension_bits),
        "audited_extension_bits_hex": {
            name: f"0x{mask:04x}" for name, mask in extension_bits.items()
        },
        "contract_scope": (
            "Status.msg documents bits through 0x0040; the additional bits are known only from "
            "the configured, revision-specific firmware source audit."
        ),
    }


def _first_number(row: Mapping[str, Any], names: Sequence[str]) -> float:
    for name in names:
        value = _number(row.get(name))
        if math.isfinite(value):
            return value
    return math.nan


def _finite_or_none(value: Any) -> Any:
    if isinstance(value, np.ndarray):
        return [_finite_or_none(item) for item in value.tolist()]
    if isinstance(value, np.generic):
        value = value.item()
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {key: _finite_or_none(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_finite_or_none(item) for item in value]
    return value


def _percentile(values: Sequence[float] | np.ndarray, percentile: float) -> Optional[float]:
    finite = np.asarray(values, dtype=float)
    finite = finite[np.isfinite(finite)]
    return float(np.percentile(finite, percentile)) if finite.size else None


def _unavailable(reason: str, **extra: Any) -> dict[str, Any]:
    return {"available": False, "reason": reason, **extra}


def _available(**values: Any) -> dict[str, Any]:
    return {"available": True, **values}


def _metric(
    rows: list[dict[str, Any]],
    category: str,
    entity: str,
    metric: str,
    value: Any,
    unit: str,
    definition: str,
    availability: str = "available",
) -> None:
    rows.append({
        "category": category,
        "entity": entity,
        "metric": metric,
        "value": _finite_or_none(value),
        "unit": unit,
        "availability": availability,
        "definition": definition,
    })


def _strictly_increasing_rows(
    rows: list[dict[str, str]], times: np.ndarray
) -> tuple[list[dict[str, str]], np.ndarray, int]:
    if not rows:
        return [], np.array([], dtype=float), 0
    order = np.argsort(np.where(np.isfinite(times), times, np.inf), kind="stable")
    sorted_rows = [rows[int(index)] for index in order if np.isfinite(times[index])]
    sorted_times = times[order]
    sorted_times = sorted_times[np.isfinite(sorted_times)]
    if not sorted_rows:
        return [], np.array([], dtype=float), len(rows)
    keep = np.ones(len(sorted_times), dtype=bool)
    keep[1:] = np.diff(sorted_times) > 0.0
    dropped = len(rows) - int(np.count_nonzero(keep))
    return [row for row, flag in zip(sorted_rows, keep) if flag], sorted_times[keep], dropped


def _effective_savgol_window(length: int, requested: int, polyorder: int) -> int:
    if length <= polyorder + 1:
        return 0
    window = min(int(requested), length if length % 2 else length - 1)
    minimum = polyorder + 2 if (polyorder + 2) % 2 else polyorder + 3
    return window if window >= minimum else 0


def _interpolate_finite(time_s: np.ndarray, values: np.ndarray) -> np.ndarray:
    result = np.asarray(values, dtype=float).copy()
    valid = np.isfinite(time_s) & np.isfinite(result)
    if np.count_nonzero(valid) >= 2:
        result = np.interp(time_s, time_s[valid], result[valid])
    return result


def _causal_velocity(
    time_s: np.ndarray, position: np.ndarray, window_samples: int
) -> np.ndarray:
    """Estimate velocity from present/past pose samples only.

    Each row is the slope of a local least-squares fit ending at that row.  It
    intentionally never uses a future mocap sample, so a threshold onset is
    not pulled earlier by a zero-phase smoother.
    """
    time_array = np.asarray(time_s, dtype=float)
    position_array = np.asarray(position, dtype=float)
    result = np.full(position_array.shape, np.nan, dtype=float)
    width = max(2, int(window_samples))
    for index in range(len(time_array)):
        start = max(0, index - width + 1)
        t = time_array[start:index + 1]
        values = position_array[start:index + 1]
        valid_time = np.isfinite(t)
        if np.count_nonzero(valid_time) < 2:
            continue
        t = t[valid_time]
        t = t - t[-1]
        design = np.column_stack((t, np.ones(len(t))))
        for axis in range(position_array.shape[1]):
            y = values[valid_time, axis]
            finite = np.isfinite(y)
            if np.count_nonzero(finite) >= 2:
                coefficient, *_ = np.linalg.lstsq(
                    design[finite], y[finite], rcond=None
                )
                result[index, axis] = coefficient[0]
    return result


def _interp_nan(x: np.ndarray, xp: np.ndarray, fp: np.ndarray) -> np.ndarray:
    result = np.full(np.asarray(x).shape, np.nan, dtype=float)
    valid = np.isfinite(xp) & np.isfinite(fp)
    if np.count_nonzero(valid) < 2:
        return result
    xp_valid = xp[valid]
    fp_valid = fp[valid]
    order = np.argsort(xp_valid)
    xp_valid = xp_valid[order]
    fp_valid = fp_valid[order]
    inside = np.isfinite(x) & (x >= xp_valid[0]) & (x <= xp_valid[-1])
    result[inside] = np.interp(x[inside], xp_valid, fp_valid)
    return result


def timing_statistics(
    time_s: Sequence[float] | np.ndarray,
    target_frequency_hz: Optional[float] = None,
    missed_period_factor: float = 1.5,
    source: str = "timestamp difference",
) -> dict[str, Any]:
    """Return timing/jitter statistics without inventing values for short data."""
    time_array = np.asarray(time_s, dtype=float)
    time_array = time_array[np.isfinite(time_array)]
    if time_array.size < 2:
        return _unavailable(
            "at least two finite timestamps are required",
            sample_count=int(time_array.size), source=source,
        )
    dt = np.diff(time_array)
    positive = dt[np.isfinite(dt) & (dt > 0.0)]
    if not positive.size:
        return _unavailable(
            "no positive timestamp intervals are available",
            sample_count=int(time_array.size), source=source,
        )
    target = _number(target_frequency_hz)
    period = 1.0 / target if math.isfinite(target) and target > 0.0 else math.nan
    jitter = positive - period if math.isfinite(period) else positive - np.median(positive)
    missed_events = 0
    missed_periods = 0
    if math.isfinite(period):
        missed = positive > missed_period_factor * period
        missed_events = int(np.count_nonzero(missed))
        missed_periods = int(np.sum(np.maximum(np.rint(positive[missed] / period).astype(int) - 1, 1)))
    return _available(
        source=source,
        sample_count=int(time_array.size),
        interval_count=int(positive.size),
        nonpositive_interval_count=int(dt.size - positive.size),
        target_frequency_hz=target if math.isfinite(target) else None,
        target_period_s=period if math.isfinite(period) else None,
        mean_frequency_hz=float(1.0 / np.mean(positive)),
        dt_mean_s=float(np.mean(positive)),
        dt_std_s=float(np.std(positive)),
        dt_p50_s=_percentile(positive, 50),
        dt_p95_s=_percentile(positive, 95),
        dt_p99_s=_percentile(positive, 99),
        dt_max_s=float(np.max(positive)),
        jitter_mean_s=float(np.mean(jitter)),
        jitter_std_s=float(np.std(jitter)),
        absolute_jitter_p95_s=_percentile(np.abs(jitter), 95),
        absolute_jitter_max_s=float(np.max(np.abs(jitter))),
        missed_period_event_count=missed_events,
        estimated_missed_period_count=missed_periods,
        missed_period_definition=(
            f"dt > {missed_period_factor:g} * target period; estimated from rounded dt/period"
            if math.isfinite(period) else "unavailable because target frequency is unavailable"
        ),
    )


def _load_commands(rows: list[dict[str, str]], robot_name: str) -> dict[str, Any]:
    selected = [row for row in rows if not row.get("robot_name") or row.get("robot_name") == robot_name]
    mono = np.array([
        _first_number(row, (
            "publish_before_monotonic_sec", "generation_monotonic_sec",
            "publish_return_monotonic_sec", "monotonic_time_sec",
        )) for row in selected
    ])
    ros = np.array([
        _first_number(row, (
            "publish_before_ros_sec", "generation_ros_sec", "publish_return_ros_sec",
            "ros_time_sec", "header_stamp_sec",
        )) for row in selected
    ])
    use_monotonic = np.count_nonzero(np.isfinite(mono)) >= 2
    chosen = mono if use_monotonic else ros
    selected, chosen, dropped = _strictly_increasing_rows(selected, chosen)
    if not selected:
        return _unavailable(
            "full_state_commands.csv is absent, empty, or has no usable timestamps",
            raw_sample_count=len(rows), robot_name=robot_name,
        )
    vectors: dict[str, np.ndarray] = {}
    for prefix in ("position", "velocity", "acceleration"):
        vectors[prefix] = np.column_stack([
            np.array([_number(row.get(f"{prefix}_{axis}")) for row in selected], dtype=float)
            for axis in AXES
        ])
    return _available(
        rows=selected,
        time=chosen,
        time_domain="monotonic" if use_monotonic else "ros",
        position=vectors["position"],
        velocity=vectors["velocity"],
        acceleration=vectors["acceleration"],
        phase=np.array([row.get("phase", "") for row in selected], dtype=object),
        profile_id=np.array([row.get("profile_id", "") for row in selected], dtype=object),
        segment_id=np.array([row.get("segment_id", "") for row in selected], dtype=object),
        dropped_nonfinite_or_duplicate_timestamp_count=dropped,
    )


def _load_pose(rows: list[dict[str, str]], robot_name: str, analysis_cfg: Mapping[str, Any]) -> dict[str, Any]:
    if not rows:
        return _unavailable("poses.csv is absent or empty", robot_name=robot_name)
    candidate_rows = []
    for row in rows:
        present = row.get(f"{robot_name}_present", "")
        if present and _integer(present, 0) == 0:
            continue
        if all(math.isfinite(_number(row.get(f"{robot_name}_{axis}"))) for axis in AXES):
            candidate_rows.append(row)
    if len(candidate_rows) < 3:
        return _unavailable(
            f"fewer than three valid {robot_name} pose samples are available",
            raw_sample_count=len(rows), valid_sample_count=len(candidate_rows),
        )
    header = np.array([_number(row.get("header_time_sec")) for row in candidate_rows])
    mono = np.array([_number(row.get("monotonic_time_sec")) for row in candidate_rows])
    ros_receive = np.array([_number(row.get("ros_time_sec")) for row in candidate_rows])
    derivative_time = header if np.count_nonzero(np.isfinite(header)) >= 3 else (
        mono if np.count_nonzero(np.isfinite(mono)) >= 3 else ros_receive
    )
    rows_kept, derivative_time, dropped = _strictly_increasing_rows(candidate_rows, derivative_time)
    if len(rows_kept) < 3:
        return _unavailable("pose timestamps are not usable for differentiation")
    mono_kept = np.array([_number(row.get("monotonic_time_sec")) for row in rows_kept])
    ros_kept = np.array([_number(row.get("ros_time_sec")) for row in rows_kept])
    if np.count_nonzero(np.isfinite(mono_kept)) >= len(rows_kept) * 0.8:
        alignment_time = mono_kept
        alignment_domain = "monotonic"
    elif np.count_nonzero(np.isfinite(ros_kept)) >= len(rows_kept) * 0.8:
        alignment_time = ros_kept
        alignment_domain = "ros"
    else:
        alignment_time = derivative_time.copy()
        alignment_domain = "header"
    position_raw = np.column_stack([
        np.array([_number(row.get(f"{robot_name}_{axis}")) for row in rows_kept])
        for axis in AXES
    ])
    position = np.column_stack([
        _interpolate_finite(derivative_time, position_raw[:, index]) for index in range(3)
    ])
    requested = int(analysis_cfg["savgol_window_length"])
    polyorder = int(analysis_cfg["savgol_polyorder"])
    window = _effective_savgol_window(len(derivative_time), requested, polyorder)
    filtered = (
        savgol_filter(position, window_length=window, polyorder=polyorder, axis=0, mode="interp")
        if window else position.copy()
    )
    velocity_unfiltered = np.gradient(filtered, derivative_time, axis=0, edge_order=1)
    velocity = (
        savgol_filter(velocity_unfiltered, window_length=window, polyorder=polyorder, axis=0, mode="interp")
        if window else velocity_unfiltered
    )
    acceleration = np.gradient(velocity, derivative_time, axis=0, edge_order=1)
    causal_window = max(2, int(analysis_cfg["causal_velocity_window_samples"]))
    causal_velocity = _causal_velocity(derivative_time, position_raw, causal_window)
    return _available(
        rows=rows_kept,
        derivative_time=derivative_time,
        alignment_time=alignment_time,
        alignment_time_domain=alignment_domain,
        derivative_time_source=(
            "poses.header_time_sec" if np.count_nonzero(np.isfinite(header)) >= 3
            else "poses receive timestamp fallback"
        ),
        position_raw=position_raw,
        position=filtered,
        velocity=velocity,
        causal_velocity=causal_velocity,
        causal_velocity_method=(
            "backward-looking local linear regression on raw mocap position"
        ),
        causal_velocity_window_samples=causal_window,
        acceleration=acceleration,
        phase=np.array([row.get("phase", "") for row in rows_kept], dtype=object),
        effective_savgol_window=window,
        dropped_nonfinite_or_duplicate_timestamp_count=dropped,
    )


def _identification_pose_window(
    pose: dict[str, Any], command: dict[str, Any], analysis_cfg: Mapping[str, Any],
    robot_name: str,
) -> tuple[dict[str, Any], dict[str, Any]]:
    """Recompute pose estimates from only the identification profile window."""
    if not pose.get("available") or not command.get("available"):
        return pose, _unavailable("command and pose streams are required to select the profile window")
    if pose["alignment_time_domain"] != command["time_domain"]:
        return pose, _unavailable(
            "command and pose timestamp domains differ; profile pose window cannot be aligned",
            command_time_domain=command["time_domain"],
            pose_time_domain=pose["alignment_time_domain"],
        )
    start_s, end_s = float(command["time"][0]), float(command["time"][-1])
    mask = (pose["alignment_time"] >= start_s) & (pose["alignment_time"] <= end_s)
    selected_rows = [row for row, include in zip(pose["rows"], mask) if include]
    window = _load_pose(selected_rows, robot_name, analysis_cfg)
    return window, _available(
        phase_scope=list(IDENTIFICATION_PROFILE_PHASES),
        command_sample_count=int(command["time"].size),
        pose_sample_count=int(window.get("derivative_time", np.array([])).size),
        command_time_domain=command["time_domain"],
        pose_time_domain=pose["alignment_time_domain"],
        start_time_s=start_s,
        end_time_s=end_s,
    )


def reference_consistency(
    time_s: Sequence[float] | np.ndarray,
    position: np.ndarray,
    velocity: np.ndarray,
    acceleration: np.ndarray,
    position_velocity_tolerance_mps: float = 0.005,
    velocity_acceleration_tolerance_mps2: float = 0.060,
    segments: Optional[Sequence[str] | np.ndarray] = None,
) -> dict[str, Any]:
    """Check p/v/a consistency without differentiating across re-anchor gaps."""
    time_array = np.asarray(time_s, dtype=float)
    position = np.asarray(position, dtype=float)
    velocity = np.asarray(velocity, dtype=float)
    acceleration = np.asarray(acceleration, dtype=float)
    if time_array.size < 3 or position.shape != velocity.shape or velocity.shape != acceleration.shape:
        return _unavailable("at least three shape-compatible p/v/a reference samples are required")
    if position.ndim != 2 or position.shape[1] != 3:
        return _unavailable("reference p/v/a arrays must have shape (N, 3)")
    if segments is None:
        labels = np.full(time_array.size, "all", dtype=object)
        segmented = False
    else:
        labels = np.asarray(segments, dtype=object)
        if labels.size != time_array.size:
            return _unavailable("segments must have one label per reference sample")
        labels = np.array([str(label) or "unlabeled" for label in labels], dtype=object)
        segmented = True
    # Recorder segment identity separates warmup, profile portions, re-anchor,
    # and recovery.  Gradients are never formed across those boundaries.
    runs: list[tuple[int, int, str]] = []
    start = 0
    for index in range(1, len(labels) + 1):
        if index == len(labels) or labels[index] != labels[start]:
            runs.append((start, index, str(labels[start])))
            start = index
    p_error = np.full(position.shape, np.nan, dtype=float)
    v_error = np.full(position.shape, np.nan, dtype=float)
    evaluated_samples = 0
    for start, end, _label in runs:
        if end - start < 3:
            continue
        dp = np.gradient(position[start:end], time_array[start:end], axis=0, edge_order=1)
        dv = np.gradient(velocity[start:end], time_array[start:end], axis=0, edge_order=1)
        p_error[start:end] = dp - velocity[start:end]
        v_error[start:end] = dv - acceleration[start:end]
        evaluated_samples += end - start
    if evaluated_samples < 3:
        return _unavailable("fewer than three samples are available within reference segments")
    max_p_error = float(np.nanmax(np.abs(p_error)))
    max_v_error = float(np.nanmax(np.abs(v_error)))
    passed = (
        max_p_error <= float(position_velocity_tolerance_mps)
        and max_v_error <= float(velocity_acceleration_tolerance_mps2)
    )
    per_axis = {}
    for index, axis in enumerate(AXES):
        per_axis[axis] = {
            "dp_dt_minus_v_max_abs_mps": float(np.nanmax(np.abs(p_error[:, index]))),
            "dp_dt_minus_v_rmse_mps": float(np.sqrt(np.nanmean(p_error[:, index] ** 2))),
            "dv_dt_minus_a_max_abs_mps2": float(np.nanmax(np.abs(v_error[:, index]))),
            "dv_dt_minus_a_rmse_mps2": float(np.sqrt(np.nanmean(v_error[:, index] ** 2))),
        }
    per_segment = []
    for start, end, label in runs:
        if end - start < 3:
            per_segment.append({
                "segment_id": label, "sample_count": end - start,
                "available": False, "reason": "fewer than three samples in segment",
            })
            continue
        segment_p = p_error[start:end]
        segment_v = v_error[start:end]
        segment_max_p = float(np.nanmax(np.abs(segment_p)))
        segment_max_v = float(np.nanmax(np.abs(segment_v)))
        per_segment.append({
            "segment_id": label,
            "sample_count": end - start,
            "available": True,
            "passed": (
                segment_max_p <= float(position_velocity_tolerance_mps)
                and segment_max_v <= float(velocity_acceleration_tolerance_mps2)
            ),
            "max_abs_dp_dt_minus_v_mps": segment_max_p,
            "max_abs_dv_dt_minus_a_mps2": segment_max_v,
        })
    return _available(
        method=(
            "numpy.gradient within contiguous reference segments using actual command publication timestamps"
            if segmented else "numpy.gradient using actual command publication timestamps"
        ),
        sample_count=int(time_array.size),
        evaluated_sample_count=evaluated_samples,
        segment_count=len(runs),
        segment_sample_counts={
            label: int(sum(end - start for start, end, run_label in runs if run_label == label))
            for label in sorted({label for _, _, label in runs})
        },
        skipped_cross_segment_interval_count=max(0, len(runs) - 1),
        per_segment=per_segment,
        passed=passed,
        position_velocity_tolerance_mps=float(position_velocity_tolerance_mps),
        velocity_acceleration_tolerance_mps2=float(velocity_acceleration_tolerance_mps2),
        max_abs_dp_dt_minus_v_mps=max_p_error,
        rmse_dp_dt_minus_v_mps=float(np.sqrt(np.nanmean(p_error ** 2))),
        max_abs_dv_dt_minus_a_mps2=max_v_error,
        rmse_dv_dt_minus_a_mps2=float(np.sqrt(np.nanmean(v_error ** 2))),
        per_axis=per_axis,
    )


def _canonical_full_state(row: Mapping[str, Any]) -> dict[str, Any]:
    aliases = {
        "header_stamp_sec": ("header_stamp_sec", "header_stamp", "header_time_sec"),
    }
    result: dict[str, Any] = {}
    for field in FULL_STATE_NUMERIC_FIELDS:
        result[field] = _first_number(row, aliases.get(field, (field,)))
    result["frame_id"] = str(row.get("frame_id", row.get("header_frame_id", "")))
    return result


def compare_generated_to_topic(
    generated_rows: list[dict[str, str]],
    topic_rows: list[dict[str, str]],
    robot_name: str,
    tolerance: float = 1.0e-9,
) -> dict[str, Any]:
    """Compare generated and locally received ROS FullState messages.

    This proves host-side serialization/topic equivalence only.  Subscriber
    receive time is explicitly not interpreted as firmware receive time.
    """
    generated = [row for row in generated_rows if not row.get("robot_name") or row.get("robot_name") == robot_name]
    topic = [row for row in topic_rows if not row.get("robot_name") or row.get("robot_name") == robot_name]
    if not generated:
        return _unavailable("generated FullState command rows are unavailable", generated_count=0, topic_count=len(topic))
    if not topic:
        return _unavailable("cmd_full_state topic rows are unavailable", generated_count=len(generated), topic_count=0)

    pairs: list[tuple[dict[str, str], dict[str, str]]] = []
    matching_method = "ordered"
    generated_by_sequence = {
        row.get("stream_sequence"): row for row in generated if row.get("stream_sequence", "") != ""
    }
    topic_by_sequence = {
        row.get("stream_sequence"): row for row in topic if row.get("stream_sequence", "") != ""
    }
    if generated_by_sequence and topic_by_sequence:
        matching_method = "stream_sequence"
        common = sorted(set(generated_by_sequence) & set(topic_by_sequence), key=lambda value: _integer(value))
        pairs = [(generated_by_sequence[key], topic_by_sequence[key]) for key in common]
    else:
        gen_stamps = np.array([_first_number(row, ("header_stamp_sec", "header_stamp", "header_time_sec")) for row in generated])
        topic_stamps = np.array([_first_number(row, ("header_stamp_sec", "header_stamp", "header_time_sec")) for row in topic])
        if np.all(np.isfinite(gen_stamps)) and np.all(np.isfinite(topic_stamps)):
            matching_method = "nearest_header_stamp"
            remaining = set(range(len(topic)))
            for gen_index, stamp in enumerate(gen_stamps):
                if not remaining:
                    break
                topic_index = min(remaining, key=lambda index: abs(topic_stamps[index] - stamp))
                if abs(topic_stamps[topic_index] - stamp) <= max(tolerance, 1.0e-7):
                    pairs.append((generated[gen_index], topic[topic_index]))
                    remaining.remove(topic_index)
        else:
            pairs = list(zip(generated, topic))

    if not pairs:
        return _unavailable(
            "no generated/topic command messages could be matched",
            generated_count=len(generated), topic_count=len(topic), matching_method=matching_method,
        )
    field_max: dict[str, Optional[float]] = {}
    numeric_mismatch_messages = 0
    frame_id_mismatch_count = 0
    mismatched_pair_count = 0
    comparable_count = 0
    missing_generated_fields: dict[str, int] = {}
    missing_topic_fields: dict[str, int] = {}
    missing_both_fields: dict[str, int] = {}
    for generated_row, topic_row in pairs:
        left = _canonical_full_state(generated_row)
        right = _canonical_full_state(topic_row)
        message_mismatch = False
        for field in FULL_STATE_NUMERIC_FIELDS:
            left_value = left[field]
            right_value = right[field]
            left_finite = math.isfinite(left_value)
            right_finite = math.isfinite(right_value)
            if not left_finite and not right_finite:
                missing_both_fields[field] = missing_both_fields.get(field, 0) + 1
                continue
            if not left_finite:
                missing_generated_fields[field] = missing_generated_fields.get(field, 0) + 1
                message_mismatch = True
                continue
            if not right_finite:
                missing_topic_fields[field] = missing_topic_fields.get(field, 0) + 1
                message_mismatch = True
                continue
            comparable_count += 1
            difference = abs(left_value - right_value)
            previous = field_max.get(field)
            field_max[field] = difference if previous is None else max(previous, difference)
            if difference > tolerance:
                message_mismatch = True
        if message_mismatch:
            numeric_mismatch_messages += 1
        if not left["frame_id"] and not right["frame_id"]:
            missing_both_fields["frame_id"] = missing_both_fields.get("frame_id", 0) + 1
            frame_mismatch = False
        elif not left["frame_id"]:
            missing_generated_fields["frame_id"] = missing_generated_fields.get("frame_id", 0) + 1
            frame_mismatch = True
        elif not right["frame_id"]:
            missing_topic_fields["frame_id"] = missing_topic_fields.get("frame_id", 0) + 1
            frame_mismatch = True
        else:
            frame_mismatch = left["frame_id"] != right["frame_id"]
        if frame_mismatch:
            frame_id_mismatch_count += 1
        if message_mismatch or frame_mismatch:
            mismatched_pair_count += 1
    if missing_both_fields:
        return _unavailable(
            "generated and topic schemas both omit required FullState fields",
            schema_error=True,
            generated_count=len(generated), topic_count=len(topic), matched_count=len(pairs),
            matching_method=matching_method,
            missing_generated_field_counts=missing_generated_fields,
            missing_topic_field_counts=missing_topic_fields,
            missing_both_field_counts=missing_both_fields,
        )
    if comparable_count == 0:
        return _unavailable(
            "matched rows contain no comparable FullState numeric fields",
            generated_count=len(generated), topic_count=len(topic), matched_count=len(pairs),
            matching_method=matching_method,
        )
    unmatched_generated = len(generated) - len(pairs)
    unmatched_topic = len(topic) - len(pairs)
    mismatch_count = mismatched_pair_count + unmatched_generated + unmatched_topic
    finite_maxima = [value for value in field_max.values() if value is not None]
    return _available(
        scope="host generated message versus host ROS subscriber message",
        firmware_receive_timestamp_observed=False,
        generated_count=len(generated),
        topic_count=len(topic),
        matched_count=len(pairs),
        unmatched_generated_count=unmatched_generated,
        unmatched_topic_count=unmatched_topic,
        numeric_mismatch_message_count=numeric_mismatch_messages,
        frame_id_mismatch_count=frame_id_mismatch_count,
        mismatched_pair_count=mismatched_pair_count,
        mismatch_count=mismatch_count,
        tolerance=tolerance,
        max_absolute_numeric_error=max(finite_maxima) if finite_maxima else None,
        per_field_max_absolute_error=field_max,
        missing_generated_field_counts=missing_generated_fields,
        missing_topic_field_counts=missing_topic_fields,
        missing_both_field_counts=missing_both_fields,
        matching_method=matching_method,
        interpretation=(
            "Subscriber receive confirms ROS topic equivalence only; it is not a firmware receive timestamp."
        ),
    )


def _baseline_and_onset(
    command_time: np.ndarray,
    reference_velocity: np.ndarray,
    reference_acceleration: np.ndarray,
    command_phase: Optional[np.ndarray],
    velocity_threshold: float,
    acceleration_threshold: float,
) -> tuple[Optional[int], float]:
    if command_time.size < 2:
        return None, math.nan
    if command_phase is not None and command_phase.size == command_time.size:
        baseline_mask = np.isin(command_phase, (
            "FULLSTATE_WARMUP", "PROFILE_HOLD_BEFORE", "PRE_FULLSTATE_HOVER",
        ))
    else:
        baseline_mask = np.zeros(command_time.size, dtype=bool)
    baseline_count = max(3, int(math.ceil(0.10 * command_time.size)))
    if np.count_nonzero(baseline_mask) < 3:
        baseline_mask[:baseline_count] = True
    baseline = float(np.nanmedian(reference_velocity[baseline_mask]))
    departure = (
        (np.abs(reference_velocity - baseline) >= velocity_threshold)
        | (np.abs(reference_acceleration) >= acceleration_threshold)
    )
    baseline_indices = np.where(baseline_mask)[0]
    search_start = int(baseline_indices[-1] + 1) if baseline_indices.size else 0
    candidates = np.where(departure & (np.arange(command_time.size) >= search_start))[0]
    if not candidates.size:
        candidates = np.where(departure)[0]
    return (int(candidates[0]) if candidates.size else None), baseline


def _sustained_start(mask: np.ndarray, consecutive: int, start_index: int = 0) -> Optional[int]:
    count = 0
    for index in range(max(0, start_index), len(mask)):
        count = count + 1 if bool(mask[index]) else 0
        if count >= max(1, int(consecutive)):
            return index - max(1, int(consecutive)) + 1
    return None


def estimate_threshold_delay(
    command_time_s: Sequence[float] | np.ndarray,
    reference_velocity: Sequence[float] | np.ndarray,
    reference_acceleration: Sequence[float] | np.ndarray,
    actual_time_s: Sequence[float] | np.ndarray,
    actual_velocity: Sequence[float] | np.ndarray,
    *,
    command_phase: Optional[Sequence[str] | np.ndarray] = None,
    command_velocity_onset_mps: float = 0.005,
    command_acceleration_onset_mps2: float = 0.01,
    response_fraction: float = 0.10,
    response_absolute_floor_mps: float = 0.005,
    response_consecutive_frames: int = 3,
    baseline_snr_min: float = 3.0,
    baseline_noise_multiplier: float = 3.0,
) -> dict[str, Any]:
    command_time = np.asarray(command_time_s, dtype=float)
    reference_velocity = np.asarray(reference_velocity, dtype=float)
    reference_acceleration = np.asarray(reference_acceleration, dtype=float)
    actual_time = np.asarray(actual_time_s, dtype=float)
    actual_velocity = np.asarray(actual_velocity, dtype=float)
    if command_time.size < 3 or actual_time.size < 3:
        return _unavailable("command and actual velocity series each require at least three samples")
    phase = np.asarray(command_phase, dtype=object) if command_phase is not None else None
    onset_index, reference_baseline = _baseline_and_onset(
        command_time, reference_velocity, reference_acceleration, phase,
        command_velocity_onset_mps, command_acceleration_onset_mps2,
    )
    if onset_index is None:
        return _unavailable("the FullState reference never leaves its baseline by the configured onset criteria")
    command_onset = float(command_time[onset_index])
    pre_actual = actual_velocity[(actual_time < command_onset) & np.isfinite(actual_velocity)]
    if pre_actual.size < 3:
        early_count = max(3, min(len(actual_velocity), len(actual_velocity) // 10))
        pre_actual = actual_velocity[:early_count]
        pre_actual = pre_actual[np.isfinite(pre_actual)]
    if pre_actual.size < 3:
        return _unavailable(
            "fewer than three finite causal actual-velocity samples precede command onset"
        )
    actual_baseline = float(np.nanmedian(pre_actual))
    post_reference = reference_velocity[onset_index:]
    reference_departure = post_reference - reference_baseline
    peak_departure_index = int(np.nanargmax(np.abs(reference_departure)))
    signed_target_change = float(reference_departure[peak_departure_index])
    direction = 1.0 if signed_target_change >= 0.0 else -1.0
    target_change = abs(signed_target_change)
    median_absolute_deviation = float(np.nanmedian(np.abs(pre_actual - actual_baseline)))
    baseline_noise = 1.4826 * median_absolute_deviation
    if not math.isfinite(baseline_noise):
        return _unavailable("baseline noise estimate is non-finite")
    snr = math.inf if baseline_noise <= 1.0e-12 and target_change > 0.0 else (
        target_change / baseline_noise if baseline_noise > 0.0 else 0.0
    )
    threshold = max(
        float(response_absolute_floor_mps),
        float(response_fraction) * target_change,
        float(baseline_noise_multiplier) * baseline_noise,
    )
    directed_actual_departure = direction * (actual_velocity - actual_baseline)
    preexcited_from_reference = direction * (actual_velocity - reference_baseline)
    preexcited_mask = (
        np.isfinite(preexcited_from_reference)
        & (actual_time < command_onset)
        & (preexcited_from_reference >= threshold)
    )
    preexcited_index = _sustained_start(
        preexcited_mask, response_consecutive_frames
    )
    if preexcited_index is not None:
        return _unavailable(
            "INVALID_PREEXCITED: causal actual velocity exceeded the response threshold before command onset",
            invalid_code="INVALID_PREEXCITED",
            command_onset_time_s=command_onset,
            preexcited_time_s=float(actual_time[preexcited_index]),
            reference_baseline_mps=reference_baseline,
            actual_baseline_mps=actual_baseline,
            target_velocity_change_mps=target_change,
            command_direction=direction,
            response_threshold_mps=threshold,
            baseline_noise_mps=baseline_noise,
            baseline_snr=snr,
            baseline_snr_min=float(baseline_snr_min),
        )
    if ((not math.isfinite(snr) and target_change <= 0.0)
            or snr < float(baseline_snr_min)):
        return _unavailable(
            "INVALID_BASELINE_SNR: commanded velocity step is not separable from causal baseline noise",
            invalid_code="INVALID_BASELINE_SNR",
            command_onset_time_s=command_onset,
            reference_baseline_mps=reference_baseline,
            actual_baseline_mps=actual_baseline,
            target_velocity_change_mps=target_change,
            command_direction=direction,
            response_threshold_mps=threshold,
            baseline_noise_mps=baseline_noise,
            baseline_snr=snr,
            baseline_snr_min=float(baseline_snr_min),
        )
    response_mask = (directed_actual_departure >= threshold) & (actual_time >= command_onset)
    start_index = int(np.searchsorted(actual_time, command_onset, side="left"))
    response_index = _sustained_start(response_mask, response_consecutive_frames, start_index)
    if response_index is None:
        return _unavailable(
            "actual velocity never satisfies the configured sustained response criterion",
            command_onset_time_s=command_onset,
            reference_baseline_mps=reference_baseline,
            actual_baseline_mps=actual_baseline,
            target_velocity_change_mps=target_change,
            command_direction=direction,
            response_threshold_mps=threshold,
            baseline_noise_mps=baseline_noise,
            baseline_snr=snr,
            baseline_snr_min=float(baseline_snr_min),
        )
    response_time = float(actual_time[response_index])
    delay = response_time - command_onset
    if delay < 0.0:
        return _unavailable("computed response precedes command onset; timestamp domains are likely incompatible")
    return _available(
        delay_s=delay,
        command_onset_time_s=command_onset,
        response_onset_time_s=response_time,
        command_onset_index=onset_index,
        response_onset_index=response_index,
        reference_baseline_mps=reference_baseline,
        actual_baseline_mps=actual_baseline,
        target_velocity_change_mps=target_change,
        signed_target_velocity_change_mps=signed_target_change,
        command_direction=direction,
        response_threshold_mps=threshold,
        baseline_noise_mps=baseline_noise,
        baseline_snr=snr,
        baseline_snr_min=float(baseline_snr_min),
        baseline_noise_multiplier=float(baseline_noise_multiplier),
        response_fraction=response_fraction,
        response_consecutive_frames=int(response_consecutive_frames),
        definition=(
            "first direction-projected causal actual velocity departure from baseline exceeding max(response_fraction * "
            "target change, absolute floor, baseline_noise_multiplier * baseline noise) for consecutive frames, "
            "minus actual FullState reference onset"
        ),
    )


def estimate_cross_correlation_delay(
    reference_time_s: Sequence[float] | np.ndarray,
    reference: Sequence[float] | np.ndarray,
    actual_time_s: Sequence[float] | np.ndarray,
    actual: Sequence[float] | np.ndarray,
    max_delay_s: float,
    delay_step_s: float,
) -> dict[str, Any]:
    """Estimate a non-negative delay by explicitly shifting the reference."""
    reference_time = np.asarray(reference_time_s, dtype=float)
    reference = np.asarray(reference, dtype=float)
    actual_time = np.asarray(actual_time_s, dtype=float)
    actual = np.asarray(actual, dtype=float)
    if min(reference_time.size, actual_time.size) < 3 or delay_step_s <= 0.0:
        return _unavailable("insufficient samples or non-positive delay step for cross-correlation")
    candidates = np.arange(0.0, max_delay_s + 0.5 * delay_step_s, delay_step_s)
    correlations = np.full(candidates.shape, np.nan)
    for index, delay in enumerate(candidates):
        shifted = _interp_nan(actual_time - delay, reference_time, reference)
        mask = np.isfinite(shifted) & np.isfinite(actual)
        if np.count_nonzero(mask) < 3:
            continue
        left = shifted[mask] - np.mean(shifted[mask])
        right = actual[mask] - np.mean(actual[mask])
        denominator = float(np.linalg.norm(left) * np.linalg.norm(right))
        if denominator > 1.0e-15:
            correlations[index] = float(np.dot(left, right) / denominator)
    if not np.any(np.isfinite(correlations)):
        return _unavailable("cross-correlation is undefined for constant or non-overlapping signals")
    best_index = int(np.nanargmax(correlations))
    return _available(
        delay_s=float(candidates[best_index]),
        peak_correlation=float(correlations[best_index]),
        candidate_delay_s=candidates,
        correlation=correlations,
        definition="delay maximizing normalized correlation of reference(t-delay) with actual(t)",
    )


def _simulate_first_order(
    time_s: np.ndarray,
    delayed_reference: np.ndarray,
    initial_velocity: float,
    gain: float,
    tau_s: float,
    bias: float,
) -> np.ndarray:
    prediction = np.full(time_s.shape, np.nan, dtype=float)
    if not time_s.size:
        return prediction
    prediction[0] = initial_velocity
    tau_s = max(float(tau_s), 1.0e-6)
    for index in range(1, len(time_s)):
        dt = max(0.0, float(time_s[index] - time_s[index - 1]))
        if not math.isfinite(delayed_reference[index - 1]):
            prediction[index] = prediction[index - 1]
            continue
        equilibrium = gain * delayed_reference[index - 1] + bias * tau_s
        decay = math.exp(-dt / tau_s)
        prediction[index] = equilibrium + (prediction[index - 1] - equilibrium) * decay
    return prediction


def _rmse(actual: np.ndarray, prediction: np.ndarray) -> float:
    mask = np.isfinite(actual) & np.isfinite(prediction)
    return float(np.sqrt(np.mean((actual[mask] - prediction[mask]) ** 2))) if np.any(mask) else math.nan


def _r_squared(actual: np.ndarray, prediction: np.ndarray) -> float:
    mask = np.isfinite(actual) & np.isfinite(prediction)
    if np.count_nonzero(mask) < 2:
        return math.nan
    denominator = float(np.sum((actual[mask] - np.mean(actual[mask])) ** 2))
    return 1.0 - float(np.sum((actual[mask] - prediction[mask]) ** 2)) / denominator if denominator > 0 else math.nan


def fit_first_order_model(
    actual_time_s: Sequence[float] | np.ndarray,
    actual_velocity: Sequence[float] | np.ndarray,
    reference_time_s: Sequence[float] | np.ndarray,
    reference_velocity: Sequence[float] | np.ndarray,
    candidate_delays_s: Sequence[float] | np.ndarray,
    train_fraction: float = 0.70,
    minimum_samples: int = 30,
) -> dict[str, Any]:
    """Fit a delayed first-order velocity model with contiguous time splitting."""
    time_s = np.asarray(actual_time_s, dtype=float)
    velocity = np.asarray(actual_velocity, dtype=float)
    reference_time = np.asarray(reference_time_s, dtype=float)
    reference_velocity = np.asarray(reference_velocity, dtype=float)
    candidates = np.asarray(candidate_delays_s, dtype=float)
    valid = np.isfinite(time_s) & np.isfinite(velocity)
    time_s = time_s[valid]
    velocity = velocity[valid]
    if time_s.size < minimum_samples or reference_time.size < 3 or candidates.size == 0:
        return _unavailable("insufficient command/actual samples for the delayed first-order model")
    if not 0.1 <= train_fraction <= 0.9:
        return _unavailable("train_fraction must lie in [0.1, 0.9]")
    split_index = int(np.clip(round(train_fraction * len(time_s)), 3, len(time_s) - 3))
    split_time = float(time_s[split_index])
    train_slice = slice(0, split_index)
    validation_slice = slice(split_index, len(time_s))
    rows: list[dict[str, Any]] = []
    best: Optional[dict[str, Any]] = None
    for delay in candidates:
        delayed = _interp_nan(time_s - delay, reference_time, reference_velocity)
        finite = np.isfinite(delayed)
        if np.count_nonzero(finite[:split_index]) < max(10, minimum_samples // 3):
            continue
        # A derivative regression supplies a stable, data-scaled optimizer seed.
        acceleration = np.gradient(velocity, time_s, edge_order=1)
        train_mask = finite.copy()
        train_mask[split_index:] = False
        design = np.column_stack((delayed[train_mask], velocity[train_mask], np.ones(np.count_nonzero(train_mask))))
        coefficients, *_ = np.linalg.lstsq(design, acceleration[train_mask], rcond=None)
        alpha, beta, intercept = coefficients
        tau_initial = float(np.clip(-1.0 / beta, 0.01, 3.0)) if beta < -1.0e-6 else 0.25
        gain_initial = float(np.clip(alpha * tau_initial, -3.0, 3.0))
        bias_initial = float(np.clip(intercept, -3.0, 3.0))

        train_time = time_s[train_slice]
        train_reference = delayed[train_slice]
        train_velocity = velocity[train_slice]

        def residual(parameters: np.ndarray) -> np.ndarray:
            prediction = _simulate_first_order(
                train_time, train_reference, train_velocity[0],
                parameters[0], parameters[1], parameters[2],
            )
            mask = np.isfinite(prediction) & np.isfinite(train_velocity)
            return prediction[mask] - train_velocity[mask]

        try:
            fit = least_squares(
                residual,
                x0=np.array([gain_initial, tau_initial, bias_initial]),
                bounds=(np.array([-5.0, 0.002, -5.0]), np.array([5.0, 5.0, 5.0])),
                max_nfev=500,
            )
        except (ValueError, FloatingPointError):
            continue
        gain, tau_s, bias = (float(value) for value in fit.x)
        train_prediction = _simulate_first_order(
            train_time, train_reference, train_velocity[0], gain, tau_s, bias,
        )
        validation_time = time_s[validation_slice]
        validation_reference = delayed[validation_slice]
        validation_velocity = velocity[validation_slice]
        validation_prediction = _simulate_first_order(
            validation_time, validation_reference, validation_velocity[0], gain, tau_s, bias,
        )
        row = {
            "delay_s": float(delay),
            "gain": gain,
            "K": gain,
            "tau_s": tau_s,
            "bias_mps2": bias,
            "train_rmse_mps": _rmse(train_velocity, train_prediction),
            "validation_rmse_mps": _rmse(validation_velocity, validation_prediction),
            "validation_r2": _r_squared(validation_velocity, validation_prediction),
            "optimizer_success": bool(fit.success),
        }
        rows.append(row)
        if math.isfinite(row["validation_rmse_mps"]) and (
            best is None or row["validation_rmse_mps"] < best["validation_rmse_mps"]
        ):
            best = row
    if best is None:
        return _unavailable("no candidate delay produced a finite first-order validation fit")
    selected_reference = _interp_nan(time_s - best["delay_s"], reference_time, reference_velocity)
    prediction = _simulate_first_order(
        time_s, selected_reference, velocity[0], best["gain"], best["tau_s"], best["bias_mps2"],
    )
    result = dict(best)
    result.update({
        "available": True,
        "model_name": "delayed_first_order_velocity_response",
        "equation": "dv/dt = (K * v_ref(t-delay) - v) / tau + bias",
        "train_validation_split": "contiguous time split; train precedes validation",
        "train_fraction": train_fraction,
        "split_time_s": split_time,
        "candidate_count": len(rows),
        "candidates": rows,
        "time_s": time_s,
        "actual_velocity": velocity,
        "predicted_velocity": prediction,
        "predicted_acceleration": np.gradient(prediction, time_s, edge_order=1),
        "overall_r2": _r_squared(velocity, prediction),
        "bias": result["bias_mps2"],
        "b": result["bias_mps2"],
    })
    return result


def fit_equivalent_outer_loop_model(
    actual_time_s: Sequence[float] | np.ndarray,
    actual_position: Sequence[float] | np.ndarray,
    actual_velocity: Sequence[float] | np.ndarray,
    actual_acceleration: Sequence[float] | np.ndarray,
    reference_time_s: Sequence[float] | np.ndarray,
    reference_position: Sequence[float] | np.ndarray,
    reference_velocity: Sequence[float] | np.ndarray,
    reference_acceleration: Sequence[float] | np.ndarray,
    delay_s: float,
    train_fraction: float = 0.70,
    minimum_samples: int = 30,
) -> dict[str, Any]:
    """Fit the named empirical outer-loop model with a contiguous time split."""
    time_s = np.asarray(actual_time_s, dtype=float)
    position = np.asarray(actual_position, dtype=float)
    velocity = np.asarray(actual_velocity, dtype=float)
    acceleration = np.asarray(actual_acceleration, dtype=float)
    reference_time = np.asarray(reference_time_s, dtype=float)
    if time_s.size < minimum_samples or reference_time.size < 3:
        return _unavailable("insufficient samples for the equivalent empirical outer-loop response model")
    ref_position = _interp_nan(time_s - delay_s, reference_time, np.asarray(reference_position, dtype=float))
    ref_velocity = _interp_nan(time_s - delay_s, reference_time, np.asarray(reference_velocity, dtype=float))
    ref_acceleration = _interp_nan(time_s - delay_s, reference_time, np.asarray(reference_acceleration, dtype=float))
    valid = (
        np.isfinite(time_s) & np.isfinite(position) & np.isfinite(velocity)
        & np.isfinite(acceleration) & np.isfinite(ref_position)
        & np.isfinite(ref_velocity) & np.isfinite(ref_acceleration)
    )
    if np.count_nonzero(valid) < minimum_samples:
        return _unavailable("too few overlapping finite samples for the empirical outer-loop model")
    time_s = time_s[valid]
    position = position[valid]
    velocity = velocity[valid]
    acceleration = acceleration[valid]
    ref_position = ref_position[valid]
    ref_velocity = ref_velocity[valid]
    ref_acceleration = ref_acceleration[valid]
    split_index = int(np.clip(round(train_fraction * len(time_s)), 4, len(time_s) - 4))
    design = np.column_stack((
        ref_position - position,
        ref_velocity - velocity,
        ref_acceleration,
        np.ones(len(time_s)),
    ))
    design_rank = int(np.linalg.matrix_rank(design[:split_index]))
    if design_rank < design.shape[1]:
        return _unavailable(
            "training regressor is rank deficient; this axis is not independently identifiable in this trial",
            design_rank=design_rank,
            required_rank=int(design.shape[1]),
            train_fraction=train_fraction,
            split_time_s=float(time_s[split_index]),
        )
    coefficients, *_ = np.linalg.lstsq(design[:split_index], acceleration[:split_index], rcond=None)
    prediction = design @ coefficients
    kp_eff, kv_eff, ka_eff, bias = (float(value) for value in coefficients)
    return _available(
        model_name="equivalent empirical outer-loop response model",
        equation="a_real = kp_eff*(p_ref-p_real) + kv_eff*(v_ref-v_real) + ka_eff*a_ref + bias",
        interpretation="input/output empirical coefficients; not firmware internal PID parameters",
        kp_eff=kp_eff,
        kv_eff=kv_eff,
        ka_eff=ka_eff,
        bias_mps2=bias,
        delay_s=float(delay_s),
        train_rmse_mps2=_rmse(acceleration[:split_index], prediction[:split_index]),
        validation_rmse_mps2=_rmse(acceleration[split_index:], prediction[split_index:]),
        validation_r2=_r_squared(acceleration[split_index:], prediction[split_index:]),
        overall_r2=_r_squared(acceleration, prediction),
        train_fraction=train_fraction,
        split_time_s=float(time_s[split_index]),
        train_validation_split="contiguous time split; train precedes validation",
        design_rank=design_rank,
        time_s=time_s,
        actual_acceleration=acceleration,
        predicted_acceleration=prediction,
    )


def _response_metrics(
    command: dict[str, Any], pose: dict[str, Any], axis_index: int,
    threshold_delay: dict[str, Any], analysis_cfg: Mapping[str, Any],
) -> dict[str, Any]:
    if not command.get("available") or not pose.get("available") or not threshold_delay.get("available"):
        return _unavailable("threshold onset and command/pose data are required for response metrics")
    command_time = command["time"]
    ref_velocity = command["velocity"][:, axis_index]
    actual_time = pose["alignment_time"]
    actual_velocity = pose["velocity"][:, axis_index]
    actual_acceleration = pose["acceleration"][:, axis_index]
    t_cmd = float(threshold_delay["command_onset_time_s"])
    reference_baseline = float(threshold_delay["reference_baseline_mps"])
    actual_baseline = float(threshold_delay["actual_baseline_mps"])
    delta = ref_velocity - reference_baseline
    signed_peak_index = int(np.nanargmax(np.abs(delta)))
    direction = 1.0 if delta[signed_peak_index] >= 0.0 else -1.0
    target_delta = float(np.nanmax(direction * delta))
    if target_delta <= 1.0e-9:
        return _unavailable("command velocity change is too small for response metrics")
    directed_actual = direction * (actual_velocity - actual_baseline)
    start = int(np.searchsorted(actual_time, t_cmd, side="left"))

    def crossing(fraction: float) -> Optional[int]:
        candidates = np.where(
            (np.arange(len(actual_time)) >= start) & (directed_actual >= fraction * target_delta)
        )[0]
        return int(candidates[0]) if candidates.size else None

    index_10 = crossing(0.10)
    index_90 = crossing(0.90)
    rise_time = (
        float(actual_time[index_90] - actual_time[index_10])
        if index_10 is not None and index_90 is not None and index_90 >= index_10 else math.nan
    )
    constant_mask = command["phase"] == "PROFILE_CONSTANT"
    if np.count_nonzero(constant_mask) >= 2:
        constant_start = float(command_time[np.where(constant_mask)[0][0]])
        constant_end = float(command_time[np.where(constant_mask)[0][-1]])
        actual_constant = (actual_time >= constant_start) & (actual_time <= constant_end)
    else:
        high_reference = direction * delta >= 0.90 * target_delta
        if np.any(high_reference):
            indices = np.where(high_reference)[0]
            actual_constant = (actual_time >= command_time[indices[0]]) & (actual_time <= command_time[indices[-1]])
        else:
            actual_constant = np.zeros(actual_time.shape, dtype=bool)
    steady_actual = float(np.nanmedian(actual_velocity[actual_constant])) if np.any(actual_constant) else math.nan
    steady_reference = float(np.nanmedian(ref_velocity[constant_mask])) if np.any(constant_mask) else (
        reference_baseline + direction * target_delta
    )
    gain = (
        (steady_actual - actual_baseline) / (steady_reference - reference_baseline)
        if math.isfinite(steady_actual) and abs(steady_reference - reference_baseline) > 1.0e-9 else math.nan
    )
    directed_peak = float(np.nanmax(directed_actual[start:])) if start < len(directed_actual) else math.nan
    overshoot_mps = max(0.0, directed_peak - target_delta) if math.isfinite(directed_peak) else math.nan
    overshoot_percent = 100.0 * overshoot_mps / target_delta if math.isfinite(overshoot_mps) else math.nan

    settling_tolerance = max(
        float(analysis_cfg["settling_absolute_floor_mps"]),
        float(analysis_cfg["settling_fraction"]) * abs(target_delta),
    )
    target_actual = actual_baseline + gain * (steady_reference - reference_baseline) if math.isfinite(gain) else steady_actual
    in_band = np.abs(actual_velocity - target_actual) <= settling_tolerance
    settling_index = None
    hold = float(analysis_cfg["settling_hold_time_s"])
    for index in range(start, len(actual_time)):
        if not in_band[index]:
            continue
        end = int(np.searchsorted(actual_time, actual_time[index] + hold, side="left"))
        if end < len(actual_time) and np.all(in_band[index:end + 1]):
            settling_index = index
            break
    return _available(
        rise_time_10_90_s=rise_time,
        settling_time_s=(float(actual_time[settling_index] - t_cmd) if settling_index is not None else None),
        settling_tolerance_mps=settling_tolerance,
        overshoot_mps=overshoot_mps,
        overshoot_percent=overshoot_percent,
        steady_state_gain=gain,
        steady_state_bias_mps=(steady_actual - steady_reference if math.isfinite(steady_actual) else None),
        peak_acceleration_mps2=float(np.nanmax(np.abs(actual_acceleration[start:]))),
        p95_acceleration_mps2=_percentile(np.abs(actual_acceleration[start:]), 95),
        steady_actual_velocity_mps=steady_actual,
        steady_reference_velocity_mps=steady_reference,
    )


def _is_zero_status_placeholder(
    row: Mapping[str, Any], zero_fields: Sequence[str] = STATUS_PLACEHOLDER_FIELDS,
) -> bool:
    if "battery_voltage" not in zero_fields:
        return False
    values = [_number(row.get(field)) for field in zero_fields]
    return bool(values) and all(math.isfinite(value) and abs(value) <= 1.0e-12 for value in values)


def _analyze_status(
    rows: list[dict[str, str]], anomalies: list[dict[str, Any]], metrics: list[dict[str, Any]],
    zero_fields: Sequence[str] = STATUS_PLACEHOLDER_FIELDS,
    supervisor_contract: Optional[Mapping[str, Any]] = None,
) -> tuple[dict[str, Any], list[dict[str, str]]]:
    if not supervisor_contract or not supervisor_contract.get("validated"):
        raise ValueError("a validated firmware_contract supervisor_info contract is required")
    contract_summary = dict(supervisor_contract)
    audited_supervisor_mask = int(contract_summary["audited_firmware_known_mask"])
    extension_supervisor_mask = int(
        contract_summary["documented_vs_firmware_extension_mask"]
    )
    if not rows:
        return _unavailable(
            "status.csv is absent or empty",
            supervisor_info_contract=contract_summary,
        ), []
    valid_rows = [row for row in rows if not _is_zero_status_placeholder(row, zero_fields)]
    placeholders = [row for row in rows if _is_zero_status_placeholder(row, zero_fields)]
    robots = sorted({row.get("robot_name", "unknown") or "unknown" for row in rows})
    per_robot = {}
    for robot in robots:
        raw_robot = [row for row in rows if (row.get("robot_name", "unknown") or "unknown") == robot]
        robot_rows = [row for row in valid_rows if (row.get("robot_name", "unknown") or "unknown") == robot]
        robot_placeholders = [row for row in placeholders if (row.get("robot_name", "unknown") or "unknown") == robot]
        if robot_placeholders:
            timestamps = np.array([
                _first_number(row, ("monotonic_time_sec", "ros_time_sec", "header_time_sec"))
                for row in robot_placeholders
            ])
            anomalies.append({
                "time_sec": _percentile(timestamps, 0),
                "category": "status_zero_placeholder",
                "severity": "WARN",
                "entity": robot,
                "value": len(robot_placeholders),
                "threshold": 0,
                "description": (
                    "Rows with all configured placeholder fields present, finite, and zero were "
                    "excluded from Status timing, wireless, and battery statistics."
                ),
            })
        timestamps = np.array([
            _first_number(row, ("monotonic_time_sec", "ros_time_sec", "header_time_sec"))
            for row in robot_rows
        ])
        timing = timing_statistics(timestamps, source="valid Status receive timestamps")
        voltage = np.array([_number(row.get("battery_voltage")) for row in robot_rows])
        voltage = voltage[np.isfinite(voltage) & (voltage > 0.0)]
        battery = (
            _available(
                start_voltage_v=float(voltage[0]),
                minimum_voltage_v=float(np.min(voltage)),
                end_voltage_v=float(voltage[-1]),
                voltage_drop_v=float(voltage[0] - voltage[-1]),
                sample_count=int(voltage.size),
            ) if voltage.size else _unavailable("no positive finite battery samples remain after placeholder filtering")
        )
        wireless = {}
        for field in STATUS_NUMERIC_FIELDS[3:]:
            values = np.array([_number(row.get(field)) for row in robot_rows])
            values = values[np.isfinite(values)]
            wireless[field] = {
                "sample_count": int(values.size),
                "mean": float(np.mean(values)) if values.size else None,
                "p95": _percentile(values, 95),
                "max": float(np.max(values)) if values.size else None,
            }
        supervisor_values = [
            _integer(row.get("supervisor_info"), -1) for row in robot_rows
            if math.isfinite(_number(row.get("supervisor_info")))
        ]
        extension_masks: dict[str, int] = {}
        unknown_masks: dict[str, int] = {}
        for raw_value in supervisor_values:
            if raw_value < 0:
                continue
            extension_mask = raw_value & extension_supervisor_mask
            if extension_mask:
                label = f"0x{extension_mask:04x}"
                extension_masks[label] = extension_masks.get(label, 0) + 1
            unknown_mask = raw_value & ~audited_supervisor_mask
            if unknown_mask:
                label = f"0x{unknown_mask:04x}"
                unknown_masks[label] = unknown_masks.get(label, 0) + 1
        extension_sample_count = int(sum(extension_masks.values()))
        unknown_bit_count = int(sum(unknown_masks.values()))
        if unknown_bit_count:
            anomalies.append({
                "time_sec": None,
                "category": "supervisor_info_unknown_bits",
                "severity": "WARN",
                "entity": robot,
                "value": unknown_bit_count,
                "threshold": 0,
                "description": (
                    "supervisor_info contains bits outside the audited firmware known mask "
                    f"{contract_summary['audited_firmware_known_mask_hex']}: "
                    f"{', '.join(sorted(unknown_masks))}. Status.msg documents "
                    f"{contract_summary['documented_mask_hex']}; the audited firmware extension is "
                    f"{contract_summary['documented_vs_firmware_extension_mask_hex']}. "
                    "Only bits beyond the audited mask are UNKNOWN."
                ),
            })
        per_robot[robot] = {
            "raw_sample_count": len(raw_robot),
            "valid_sample_count": len(robot_rows),
            "discarded_zero_placeholder_count": len(robot_placeholders),
            "timing": timing,
            "battery": battery,
            "wireless": wireless,
            "supervisor_info_contract": {
                **contract_summary,
                "documented_vs_firmware_extension_sample_count": extension_sample_count,
                "documented_vs_firmware_extension_masks": extension_masks,
                "unknown_bit_sample_count": unknown_bit_count,
                "unknown_masks": unknown_masks,
                "interpretation": (
                    "Status.msg remains documented through 0x007f. Bits in 0x0780 are interpreted "
                    "only under the configured audited firmware contract; bits outside 0x07ff are "
                    "preserved as raw values and marked UNKNOWN."
                ),
            },
        }
        _metric(metrics, "status", robot, "zero_placeholder_count", len(robot_placeholders), "count",
                "Obvious all-zero placeholder Status rows excluded from derived statistics.")
        if battery.get("available"):
            _metric(metrics, "battery", robot, "minimum_voltage", battery["minimum_voltage_v"], "V",
                    "Minimum positive Status.battery_voltage after obvious all-zero placeholder filtering.")
    return _available(
        raw_sample_count=len(rows),
        valid_sample_count=len(valid_rows),
        discarded_zero_placeholder_count=len(placeholders),
        supervisor_info_contract=contract_summary,
        per_robot=per_robot,
        zero_placeholder_criterion={
            "fields": list(zero_fields),
            "definition": (
                "every configured field must be present, finite, and zero; missing fields are never imputed"
            ),
        },
        latency_unicast_interpretation=(
            "Status.latency_unicast_ms is link-level telemetry and is not the precise delay of any FullState packet."
        ),
    ), valid_rows


def _plot_or_message(path: Path, title: str, draw: Any, unavailable_reason: Optional[str] = None) -> None:
    fig = plt.figure(figsize=(9, 4.8), constrained_layout=True)
    axis = fig.add_subplot(111)
    if unavailable_reason:
        axis.text(0.5, 0.5, f"Unavailable\n{unavailable_reason}", ha="center", va="center", transform=axis.transAxes)
        axis.set_axis_off()
        axis.set_title(title)
    else:
        draw(fig, axis)
    fig.savefig(path, dpi=220)
    plt.close(fig)


def _make_plots(
    output_dir: Path,
    command: dict[str, Any],
    pose: dict[str, Any],
    axis_index: int,
    axis_name: str,
    threshold: dict[str, Any],
    cross_velocity: dict[str, Any],
    cross_acceleration: dict[str, Any],
    first_order: dict[str, Any],
    outer_loop: dict[str, Any],
    stream_timing: dict[str, Any],
    mocap_timing: dict[str, Any],
    valid_status_rows: list[dict[str, str]],
) -> None:
    has_command = bool(command.get("available"))
    has_pose = bool(pose.get("available"))
    if has_command:
        command_rel = command["time"] - command["time"][0]
    if has_pose:
        pose_origin = command["time"][0] if has_command else pose["alignment_time"][0]
        pose_rel = pose["alignment_time"] - pose_origin

    def command_actual_plot(field: str, ylabel: str, title: str):
        def draw(_fig: Any, axis: Any) -> None:
            axis.plot(command_rel, command[field][:, axis_index], label=f"{field} reference", lw=1.5)
            axis.plot(pose_rel, pose[field][:, axis_index], label=f"filtered actual {field}", lw=1.0)
            axis.set_xlabel("Time from first command sample (s)")
            axis.set_ylabel(ylabel)
            axis.set_title(title)
            axis.grid(alpha=0.25)
            axis.legend()
        return draw

    reason = None if has_command and has_pose else "FullState command and pose data are both required"
    _plot_or_message(output_dir / "command_vs_actual_velocity.png", "Command versus actual velocity",
                     command_actual_plot("velocity", "Velocity (m/s)", f"{axis_name.upper()} velocity"), reason)
    _plot_or_message(output_dir / "command_vs_actual_position.png", "Command versus actual position",
                     command_actual_plot("position", "Position (m)", f"{axis_name.upper()} position"), reason)
    _plot_or_message(output_dir / "command_vs_actual_acceleration.png", "Command versus actual acceleration",
                     command_actual_plot("acceleration", "Acceleration (m/s²)", f"{axis_name.upper()} acceleration"), reason)

    def draw_onset(_fig: Any, axis: Any) -> None:
        axis.plot(command_rel, command["velocity"][:, axis_index], label="v_ref")
        axis.plot(pose_rel, pose["velocity"][:, axis_index], label="v_actual")
        origin = command["time"][0]
        axis.axvline(threshold["command_onset_time_s"] - origin, color="black", ls="--", label="command onset")
        axis.axvline(threshold["response_onset_time_s"] - origin, color="red", ls=":", label="response onset")
        axis.axhline(
            threshold["actual_baseline_mps"]
            + threshold["command_direction"] * threshold["response_threshold_mps"],
            color="grey", lw=0.8,
        )
        axis.set_xlabel("Time from first command sample (s)")
        axis.set_ylabel("Velocity (m/s)")
        axis.set_title(f"Threshold response delay = {threshold['delay_s']:.4f} s")
        axis.grid(alpha=0.25)
        axis.legend()
    _plot_or_message(output_dir / "response_onset.png", "Threshold response onset", draw_onset,
                     None if threshold.get("available") else threshold.get("reason", "threshold delay unavailable"))

    def draw_cross(_fig: Any, axis: Any) -> None:
        if cross_velocity.get("available"):
            axis.plot(cross_velocity["candidate_delay_s"], cross_velocity["correlation"], label="velocity")
        if cross_acceleration.get("available"):
            axis.plot(cross_acceleration["candidate_delay_s"], cross_acceleration["correlation"], label="acceleration")
        axis.set_xlabel("Candidate reference delay (s)")
        axis.set_ylabel("Normalized correlation")
        axis.set_title("Reference-to-actual cross-correlation")
        axis.grid(alpha=0.25)
        axis.legend()
    cross_reason = None if cross_velocity.get("available") or cross_acceleration.get("available") else "both cross-correlations unavailable"
    _plot_or_message(output_dir / "cross_correlation.png", "Cross-correlation", draw_cross, cross_reason)

    def draw_first_order(_fig: Any, axis: Any) -> None:
        time_rel = first_order["time_s"] - first_order["time_s"][0]
        axis.plot(time_rel, first_order["actual_velocity"], label="actual")
        axis.plot(time_rel, first_order["predicted_velocity"], label="first-order fit")
        axis.axvline(first_order["split_time_s"] - first_order["time_s"][0], color="black", ls="--", label="train/validation split")
        axis.set_xlabel("Time (s)")
        axis.set_ylabel("Velocity (m/s)")
        axis.set_title("Delayed first-order velocity model")
        axis.grid(alpha=0.25)
        axis.legend()
    _plot_or_message(output_dir / "model_fit_velocity.png", "First-order velocity model", draw_first_order,
                     None if first_order.get("available") else first_order.get("reason", "model unavailable"))

    def draw_outer(_fig: Any, axis: Any) -> None:
        time_rel = outer_loop["time_s"] - outer_loop["time_s"][0]
        axis.plot(time_rel, outer_loop["actual_acceleration"], label="actual")
        axis.plot(time_rel, outer_loop["predicted_acceleration"], label="empirical fit")
        axis.axvline(outer_loop["split_time_s"] - outer_loop["time_s"][0], color="black", ls="--", label="train/validation split")
        axis.set_xlabel("Time (s)")
        axis.set_ylabel("Acceleration (m/s²)")
        axis.set_title("Equivalent empirical outer-loop response model")
        axis.grid(alpha=0.25)
        axis.legend()
    _plot_or_message(output_dir / "model_fit_acceleration.png", "Empirical acceleration model", draw_outer,
                     None if outer_loop.get("available") else outer_loop.get("reason", "model unavailable"))

    def draw_residuals(_fig: Any, axis: Any) -> None:
        drew = False
        if first_order.get("available"):
            t = first_order["time_s"] - first_order["time_s"][0]
            axis.plot(t, first_order["actual_velocity"] - first_order["predicted_velocity"], label="velocity residual (m/s)")
            drew = True
        if outer_loop.get("available"):
            t = outer_loop["time_s"] - outer_loop["time_s"][0]
            axis.plot(t, outer_loop["actual_acceleration"] - outer_loop["predicted_acceleration"], label="acceleration residual (m/s²)")
            drew = True
        axis.axhline(0.0, color="black", lw=0.7)
        axis.set_xlabel("Time (s)")
        axis.set_title("Model residuals")
        axis.grid(alpha=0.25)
        if drew:
            axis.legend()
    residual_reason = None if first_order.get("available") or outer_loop.get("available") else "both models unavailable"
    _plot_or_message(output_dir / "residuals.png", "Model residuals", draw_residuals, residual_reason)

    def jitter_plot(time_values: np.ndarray, stats: dict[str, Any], title: str):
        def draw(_fig: Any, axis: Any) -> None:
            dt = np.diff(time_values)
            target_period = stats.get("target_period_s")
            jitter = dt - target_period if target_period else dt - np.median(dt)
            axis.plot(time_values[1:] - time_values[0], jitter * 1000.0, lw=0.8)
            axis.axhline(0.0, color="black", lw=0.7)
            axis.set_xlabel("Time (s)")
            axis.set_ylabel("Jitter (ms)")
            axis.set_title(title)
            axis.grid(alpha=0.25)
        return draw

    _plot_or_message(output_dir / "stream_jitter.png", "FullState stream jitter",
                     jitter_plot(command["time"], stream_timing, "FullState stream period error") if has_command else lambda _f, _a: None,
                     None if stream_timing.get("available") else stream_timing.get("reason", "stream timing unavailable"))
    _plot_or_message(output_dir / "mocap_jitter.png", "Motion-capture jitter",
                     jitter_plot(pose["derivative_time"], mocap_timing, "Motion-capture inter-frame jitter") if has_pose else lambda _f, _a: None,
                     None if mocap_timing.get("available") else mocap_timing.get("reason", "mocap timing unavailable"))

    def draw_battery(_fig: Any, axis: Any) -> None:
        robots = sorted({row.get("robot_name", "unknown") or "unknown" for row in valid_status_rows})
        origins = []
        for row in valid_status_rows:
            value = _first_number(row, ("monotonic_time_sec", "ros_time_sec", "header_time_sec"))
            if math.isfinite(value):
                origins.append(value)
        origin = min(origins) if origins else 0.0
        for robot in robots:
            selected = [row for row in valid_status_rows if (row.get("robot_name", "unknown") or "unknown") == robot]
            time_values = np.array([_first_number(row, ("monotonic_time_sec", "ros_time_sec", "header_time_sec")) for row in selected])
            voltage = np.array([_number(row.get("battery_voltage")) for row in selected])
            mask = np.isfinite(time_values) & np.isfinite(voltage) & (voltage > 0.0)
            if np.any(mask):
                axis.plot(time_values[mask] - origin, voltage[mask], marker="o", ms=2, label=robot)
        axis.set_xlabel("Time from first valid Status sample (s)")
        axis.set_ylabel("Battery voltage (V)")
        axis.set_title("Battery voltage (all-zero placeholders excluded)")
        axis.grid(alpha=0.25)
        axis.legend()
    _plot_or_message(output_dir / "battery_voltage.png", "Battery voltage", draw_battery,
                     None if valid_status_rows else "no valid Status battery rows")


def analyze(
    input_dir: Path,
    config_path: Path,
    output_dir: Path,
    *,
    commands_path: Optional[Path] = None,
    topic_path: Optional[Path] = None,
    poses_path: Optional[Path] = None,
    status_path: Optional[Path] = None,
    robot_name: Optional[str] = None,
) -> dict[str, Any]:
    """Run Stage 2B analysis and write the documented JSON/CSV/PNG outputs."""
    input_dir = Path(input_dir)
    config_path = Path(config_path)
    output_dir = Path(output_dir)
    config = yaml.safe_load(config_path.read_text(encoding="utf-8")) or {}
    firmware_contract = _load_firmware_contract(config)
    analysis_cfg = {**DEFAULT_ANALYSIS, **(config.get("analysis") or {})}
    profile_cfg = config.get("profile") or {}
    vehicle_cfg = config.get("vehicle") or {}
    metadata_path = input_dir / "metadata.json"
    metadata = json.loads(metadata_path.read_text(encoding="utf-8")) if metadata_path.exists() else {}
    commands_rows = _read_csv(commands_path or input_dir / "full_state_commands.csv")
    topic_rows = _read_csv(topic_path or input_dir / "cmd_full_state_topic.csv")
    command_robots = sorted({row.get("robot_name", "") for row in commands_rows if row.get("robot_name", "")})
    topic_robots = sorted({row.get("robot_name", "") for row in topic_rows if row.get("robot_name", "")})
    if robot_name:
        selected_robot = str(robot_name)
        robot_selection_source = "analyze argument"
    elif metadata.get("selected_robot"):
        selected_robot = str(metadata["selected_robot"])
        robot_selection_source = "metadata.selected_robot"
    elif metadata.get("robot_name"):
        selected_robot = str(metadata["robot_name"])
        robot_selection_source = "metadata.robot_name"
    elif len(command_robots) == 1:
        selected_robot = command_robots[0]
        robot_selection_source = "unique full_state_commands.csv robot_name"
    else:
        selected_robot = str(vehicle_cfg.get("default_robot") or "nokov1")
        robot_selection_source = "config vehicle.default_robot"
    robot_name = selected_robot
    robot_selection_consistent = (
        (not command_robots or robot_name in command_robots)
        and (not topic_robots or robot_name in topic_robots)
    )
    axis_name = str(profile_cfg.get("axis", "x")).lower()
    if axis_name not in AXES:
        raise ValueError(f"profile.axis must be one of {AXES}, got {axis_name!r}")
    axis_index = AXES.index(axis_name)

    poses_rows = _read_csv(poses_path or input_dir / "poses.csv")
    status_rows = _read_csv(status_path or input_dir / "status.csv")
    # Preserve the complete command log for transport/reference audit, while
    # response and model estimates intentionally use only the B002 profile.
    all_command = _load_commands(commands_rows, robot_name)
    profile_command_rows = [
        row for row in commands_rows
        if row.get("phase", "") in IDENTIFICATION_PROFILE_PHASES
        and (not row.get("robot_name") or row.get("robot_name") == robot_name)
    ]
    command = _load_commands(profile_command_rows, robot_name)
    all_pose = _load_pose(poses_rows, robot_name, analysis_cfg)
    pose, analysis_window = _identification_pose_window(
        all_pose, command, analysis_cfg, robot_name
    )

    output_dir.mkdir(parents=True, exist_ok=False)
    metrics: list[dict[str, Any]] = []
    anomalies: list[dict[str, Any]] = []
    unavailable: list[dict[str, str]] = []
    if not robot_selection_consistent:
        anomalies.append({
            "time_sec": None, "category": "robot_selection_mismatch", "severity": "ERROR",
            "entity": robot_name, "value": ",".join(command_robots + topic_robots),
            "threshold": robot_name,
            "description": (
                "Selected robot is absent from one or more non-empty FullState CSV robot_name sets."
            ),
        })

    target_frequency = None
    if all_command.get("available"):
        recorded_targets = np.array([_number(row.get("stream_target_hz")) for row in all_command["rows"]])
        recorded_targets = recorded_targets[np.isfinite(recorded_targets) & (recorded_targets > 0.0)]
        target_frequency = float(np.median(recorded_targets)) if recorded_targets.size else _number(
            (config.get("stream") or {}).get("identification_single_hz")
        )
        stream_timing = timing_statistics(
            all_command["time"], target_frequency,
            float(analysis_cfg["stream_missed_period_factor"]),
            source="full_state_commands.publish_before timestamp",
        )
    else:
        stream_timing = _unavailable(all_command.get("reason", "FullState command stream unavailable"))
    if pose.get("available"):
        mocap_timing = timing_statistics(
            pose["derivative_time"], source=pose["derivative_time_source"],
        )
    else:
        mocap_timing = _unavailable(pose.get("reason", "motion-capture data unavailable"))

    full_stream_consistency = (
        reference_consistency(
            all_command["time"], all_command["position"], all_command["velocity"], all_command["acceleration"],
            float(analysis_cfg["reference_position_velocity_tolerance_mps"]),
            float(analysis_cfg["reference_velocity_acceleration_tolerance_mps2"]),
            segments=all_command["segment_id"],
        )
        if all_command.get("available") else _unavailable(all_command.get("reason", "FullState commands unavailable"))
    )
    # The identification validity gate must describe the profile being fitted,
    # not the subsequent recovery/landing reference.  The latter remains in
    # full_stream_consistency for audit with its own segment result.
    consistency = (
        reference_consistency(
            command["time"], command["position"], command["velocity"], command["acceleration"],
            float(analysis_cfg["reference_position_velocity_tolerance_mps"]),
            float(analysis_cfg["reference_velocity_acceleration_tolerance_mps2"]),
            segments=command["segment_id"],
        )
        if command.get("available") else _unavailable(command.get("reason", "identification profile commands unavailable"))
    )
    equivalence = compare_generated_to_topic(
        commands_rows, topic_rows, robot_name, float(analysis_cfg["generated_topic_tolerance"])
    )

    if command.get("available") and pose.get("available") and command["time_domain"] == pose["alignment_time_domain"]:
        threshold = estimate_threshold_delay(
            command["time"], command["velocity"][:, axis_index], command["acceleration"][:, axis_index],
            pose["alignment_time"], pose["causal_velocity"][:, axis_index],
            command_phase=command["phase"],
            command_velocity_onset_mps=float(analysis_cfg["command_velocity_onset_mps"]),
            command_acceleration_onset_mps2=float(analysis_cfg["command_acceleration_onset_mps2"]),
            response_fraction=float(analysis_cfg["response_fraction"]),
            response_absolute_floor_mps=float(analysis_cfg["response_absolute_floor_mps"]),
            response_consecutive_frames=int(analysis_cfg["response_consecutive_frames"]),
            baseline_snr_min=float(analysis_cfg["baseline_snr_min"]),
            baseline_noise_multiplier=float(analysis_cfg["baseline_noise_multiplier"]),
        )
        maximum_delay = float(analysis_cfg["candidate_delay_max_s"])
        delay_step = float(analysis_cfg["candidate_delay_step_s"])
        cross_velocity = estimate_cross_correlation_delay(
            command["time"], command["velocity"][:, axis_index],
            pose["alignment_time"], pose["velocity"][:, axis_index], maximum_delay, delay_step,
        )
        cross_acceleration = estimate_cross_correlation_delay(
            command["time"], command["acceleration"][:, axis_index],
            pose["alignment_time"], pose["acceleration"][:, axis_index], maximum_delay, delay_step,
        )
        candidates = np.arange(0.0, maximum_delay + 0.5 * delay_step, delay_step)
        first_order = fit_first_order_model(
            pose["alignment_time"], pose["velocity"][:, axis_index],
            command["time"], command["velocity"][:, axis_index], candidates,
            float(analysis_cfg["train_fraction"]), int(analysis_cfg["minimum_model_samples"]),
        )
        selected_delay = first_order.get("delay_s") if first_order.get("available") else math.nan
        outer_loop = (
            fit_equivalent_outer_loop_model(
                pose["alignment_time"], pose["position"][:, axis_index],
                pose["velocity"][:, axis_index], pose["acceleration"][:, axis_index],
                command["time"], command["position"][:, axis_index],
                command["velocity"][:, axis_index], command["acceleration"][:, axis_index],
                float(selected_delay), float(analysis_cfg["train_fraction"]),
                int(analysis_cfg["minimum_model_samples"]),
            ) if math.isfinite(_number(selected_delay)) else _unavailable("model-selected delay is unavailable")
        )
        response = _response_metrics(command, pose, axis_index, threshold, analysis_cfg)
    else:
        if command.get("available") and pose.get("available"):
            reason = (
                f"command time domain ({command['time_domain']}) and pose alignment time domain "
                f"({pose['alignment_time_domain']}) differ"
            )
        else:
            reason = "direct FullState command and matching motion-capture data are both required"
        threshold = _unavailable(reason)
        cross_velocity = _unavailable(reason)
        cross_acceleration = _unavailable(reason)
        first_order = _unavailable(reason)
        outer_loop = _unavailable(reason)
        response = _unavailable(reason)

    outer_loop_by_axis = {
        candidate_axis: (
            outer_loop if candidate_axis == axis_name else _unavailable(
                "axis was not the configured excitation axis in this trial; independent parameters are not claimed",
                configured_excitation_axis=axis_name,
            )
        )
        for candidate_axis in AXES
    }

    configured_placeholder_fields = analysis_cfg.get(
        "status_placeholder_zero_fields", STATUS_PLACEHOLDER_FIELDS
    )
    if not isinstance(configured_placeholder_fields, (list, tuple)):
        configured_placeholder_fields = STATUS_PLACEHOLDER_FIELDS
    status, valid_status_rows = _analyze_status(
        status_rows,
        anomalies,
        metrics,
        tuple(str(field) for field in configured_placeholder_fields),
        firmware_contract,
    )

    sections = {
        "full_state_stream_timing": stream_timing,
        "mocap_timing": mocap_timing,
        "reference_consistency": consistency,
        "full_stream_reference_consistency": full_stream_consistency,
        "generated_vs_topic": equivalence,
        "threshold_delay": threshold,
        "cross_correlation_velocity_delay": cross_velocity,
        "cross_correlation_acceleration_delay": cross_acceleration,
        "model_selected_delay": (
            _available(delay_s=first_order["delay_s"], selection_metric="minimum validation velocity RMSE")
            if first_order.get("available") else _unavailable(first_order.get("reason", "first-order model unavailable"))
        ),
        "response": response,
        "delayed_first_order_velocity_response": first_order,
        "equivalent_empirical_outer_loop_response_model": outer_loop,
        "status": status,
    }
    for name, section in sections.items():
        if not section.get("available"):
            unavailable.append({"item": name, "reason": str(section.get("reason", "unavailable"))})

    if stream_timing.get("available"):
        for name, unit in (
            ("mean_frequency_hz", "Hz"), ("dt_std_s", "s"), ("dt_p95_s", "s"),
            ("dt_p99_s", "s"), ("dt_max_s", "s"), ("estimated_missed_period_count", "count"),
        ):
            _metric(metrics, "stream_timing", robot_name, name, stream_timing.get(name), unit,
                    "Computed from consecutive host publish-before timestamps.")
        if stream_timing["estimated_missed_period_count"]:
            anomalies.append({
                "time_sec": None, "category": "stream_missed_period", "severity": "WARN",
                "entity": robot_name, "value": stream_timing["estimated_missed_period_count"],
                "threshold": 0, "description": stream_timing["missed_period_definition"],
            })
    if mocap_timing.get("available"):
        for name, unit in (("mean_frequency_hz", "Hz"), ("dt_std_s", "s"), ("dt_p95_s", "s"), ("dt_p99_s", "s"), ("dt_max_s", "s")):
            _metric(metrics, "mocap_timing", robot_name, name, mocap_timing.get(name), unit,
                    f"Computed from {mocap_timing.get('source')}.")
    if consistency.get("available"):
        _metric(metrics, "reference_consistency", robot_name, "max_abs_dp_dt_minus_v",
                consistency["max_abs_dp_dt_minus_v_mps"], "m/s", consistency["method"])
        _metric(metrics, "reference_consistency", robot_name, "max_abs_dv_dt_minus_a",
                consistency["max_abs_dv_dt_minus_a_mps2"], "m/s^2", consistency["method"])
        if not consistency["passed"]:
            anomalies.append({
                "time_sec": None, "category": "reference_inconsistency", "severity": "ERROR",
                "entity": robot_name,
                "value": max(
                    consistency["max_abs_dp_dt_minus_v_mps"]
                    / max(consistency["position_velocity_tolerance_mps"], 1.0e-12),
                    consistency["max_abs_dv_dt_minus_a_mps2"]
                    / max(consistency["velocity_acceleration_tolerance_mps2"], 1.0e-12),
                ),
                "threshold": 1.0,
                "description": "Generated FullState p/v/a finite-difference consistency tolerance failed.",
            })
    if equivalence.get("available"):
        _metric(metrics, "generated_vs_topic", robot_name, "mismatch_count", equivalence["mismatch_count"], "count",
                "Host-side generated/topic message mismatch count; not firmware delivery evidence.")
        _metric(metrics, "generated_vs_topic", robot_name, "max_absolute_numeric_error",
                equivalence["max_absolute_numeric_error"], "raw", equivalence["interpretation"])
        if equivalence["mismatch_count"]:
            anomalies.append({
                "time_sec": None, "category": "generated_topic_mismatch", "severity": "ERROR",
                "entity": robot_name, "value": equivalence["mismatch_count"], "threshold": 0,
                "description": "Generated and locally received ROS FullState messages differ or are unmatched.",
            })
    for delay_name, delay_result in (
        ("threshold", threshold), ("cross_correlation_velocity", cross_velocity),
        ("cross_correlation_acceleration", cross_acceleration),
        ("model_selected", sections["model_selected_delay"]),
    ):
        _metric(
            metrics, "response_delay", robot_name, delay_name,
            delay_result.get("delay_s"), "s",
            str(delay_result.get("definition", "See summary.json for availability and definition.")),
            "available" if delay_result.get("available") else "unavailable",
        )

    model_parameter_fields = (
        "model_name", "robot_name", "axis", "available", "reason", "K", "gain", "tau_s", "delay_s",
        "b", "bias", "bias_mps2", "kp_eff", "kv_eff", "ka_eff", "train_rmse", "validation_rmse", "r2",
        "train_fraction", "split_time_s", "interpretation",
    )
    model_parameters = []
    model_parameters.append({
        "model_name": "delayed_first_order_velocity_response",
        "robot_name": robot_name, "axis": axis_name,
        "available": bool(first_order.get("available")), "reason": first_order.get("reason", ""),
        "K": first_order.get("K"), "gain": first_order.get("gain"), "tau_s": first_order.get("tau_s"),
        "delay_s": first_order.get("delay_s"), "bias": first_order.get("bias"),
        "b": first_order.get("b"),
        "bias_mps2": first_order.get("bias_mps2"),
        "train_rmse": first_order.get("train_rmse_mps"),
        "validation_rmse": first_order.get("validation_rmse_mps"),
        "r2": first_order.get("overall_r2"), "train_fraction": first_order.get("train_fraction"),
        "split_time_s": first_order.get("split_time_s"),
        "interpretation": "delayed empirical input/output velocity response",
    })
    for candidate_axis, axis_model in outer_loop_by_axis.items():
        model_parameters.append({
            "model_name": "equivalent empirical outer-loop response model",
            "robot_name": robot_name, "axis": candidate_axis,
            "available": bool(axis_model.get("available")), "reason": axis_model.get("reason", ""),
            "delay_s": axis_model.get("delay_s"), "bias": axis_model.get("bias_mps2"),
            "bias_mps2": axis_model.get("bias_mps2"),
            "kp_eff": axis_model.get("kp_eff"), "kv_eff": axis_model.get("kv_eff"),
            "ka_eff": axis_model.get("ka_eff"), "train_rmse": axis_model.get("train_rmse_mps2"),
            "validation_rmse": axis_model.get("validation_rmse_mps2"), "r2": axis_model.get("overall_r2"),
            "train_fraction": axis_model.get("train_fraction"), "split_time_s": axis_model.get("split_time_s"),
            "interpretation": axis_model.get("interpretation", "not firmware PID parameters"),
        })
    validation_rows = []
    for candidate in first_order.get("candidates", []):
        validation_rows.append({
            "model_name": "delayed_first_order_velocity_response",
            "robot_name": robot_name, "axis": axis_name, "delay_s": candidate["delay_s"],
            "K": candidate.get("K", candidate["gain"]), "gain": candidate["gain"],
            "tau_s": candidate["tau_s"], "bias_mps2": candidate["bias_mps2"],
            "train_rmse": candidate["train_rmse_mps"],
            "validation_rmse": candidate["validation_rmse_mps"],
            "validation_r2": candidate["validation_r2"],
            "selected": bool(first_order.get("available") and abs(candidate["delay_s"] - first_order["delay_s"]) < 1.0e-12),
            "split_time_s": first_order.get("split_time_s"),
        })

    filter_parameters = {
        "position_filter": "Savitzky-Golay",
        "velocity_source": "gradient of filtered position using actual mocap Header timestamps",
        "threshold_onset_velocity_source": pose.get("causal_velocity_method"),
        "causal_velocity_window_samples": int(analysis_cfg["causal_velocity_window_samples"]),
        "baseline_snr_min": float(analysis_cfg["baseline_snr_min"]),
        "baseline_noise_multiplier": float(analysis_cfg["baseline_noise_multiplier"]),
        "velocity_filter": "Savitzky-Golay",
        "acceleration_source": "gradient of filtered velocity using actual mocap Header timestamps",
        "requested_savgol_window_length": int(analysis_cfg["savgol_window_length"]),
        "effective_savgol_window_length": pose.get("effective_savgol_window") if pose.get("available") else None,
        "savgol_polyorder": int(analysis_cfg["savgol_polyorder"]),
        "raw_position_second_difference_used": False,
        "candidate_delay_max_s": float(analysis_cfg["candidate_delay_max_s"]),
        "candidate_delay_step_s": float(analysis_cfg["candidate_delay_step_s"]),
        "train_fraction": float(analysis_cfg["train_fraction"]),
        "reference_position_velocity_tolerance_mps": float(
            analysis_cfg["reference_position_velocity_tolerance_mps"]
        ),
        "reference_velocity_acceleration_tolerance_mps2": float(
            analysis_cfg["reference_velocity_acceleration_tolerance_mps2"]
        ),
    }

    validity_checks = {
        "robot_selection_consistent": robot_selection_consistent,
        "direct_full_state_commands_available": bool(command.get("available")),
        "identification_profile_window_available": bool(analysis_window.get("available")),
        "mocap_pose_available": bool(pose.get("available")),
        "common_timestamp_domain": bool(
            command.get("available") and pose.get("available")
            and command.get("time_domain") == pose.get("alignment_time_domain")
        ),
        "threshold_delay_available": bool(threshold.get("available")),
        "model_selected_delay_available": bool(sections["model_selected_delay"].get("available")),
        "generated_topic_equivalent": bool(
            equivalence.get("available") and equivalence.get("mismatch_count") == 0
        ),
        "reference_consistency_passed": bool(
            consistency.get("available") and consistency.get("passed")
        ),
    }
    delay_valid = all(validity_checks.values())
    failed_checks = [name for name, passed in validity_checks.items() if not passed]
    battery_summary = (
        {
            robot: details.get("battery", _unavailable("battery summary unavailable"))
            for robot, details in status.get("per_robot", {}).items()
        }
        if status.get("available") else _unavailable(status.get("reason", "Status unavailable"))
    )

    summary = {
        "analysis_kind": "cmd_full_state_outer_loop_response_identification",
        "input_directory": str(input_dir),
        "config_path": str(config_path),
        "robot_name": robot_name,
        "robot_selection": {
            "source": robot_selection_source,
            "command_csv_robots": command_robots,
            "topic_csv_robots": topic_robots,
            "consistent": robot_selection_consistent,
        },
        "axis": axis_name,
        "analysis_window": analysis_window,
        "firmware_contract": firmware_contract,
        "validity": {
            "delay_valid_for_cmd_full_state_empirical_identification": delay_valid,
            "firmware_receive_timestamp_observed": False,
            "checks": validity_checks,
            "failed_checks": failed_checks,
            "reason": (
                "Threshold and model-selected host-command-to-mocap delays are available in one timestamp "
                "domain, and generated/topic FullState messages match. The result remains empirical and "
                "does not observe firmware receive time."
                if delay_valid else
                "No actuator-identification delay is claimed because validity checks failed: "
                + ", ".join(failed_checks)
            ),
        },
        "full_state_stream_timing": stream_timing,
        "mocap_timing": mocap_timing,
        "reference_consistency": consistency,
        "full_stream_reference_consistency": full_stream_consistency,
        "generated_vs_topic": equivalence,
        "delays": {
            "threshold": threshold,
            "cross_correlation_velocity": cross_velocity,
            "cross_correlation_acceleration": cross_acceleration,
            "model_selected": sections["model_selected_delay"],
        },
        "response": response,
        "models": {
            "delayed_first_order_velocity_response": first_order,
            "equivalent_empirical_outer_loop_response_model": outer_loop,
            "equivalent_empirical_outer_loop_response_models_by_axis": outer_loop_by_axis,
        },
        "status": status,
        "battery": battery_summary,
        "limitations": [
            "ROS publish return and ROS subscriber receive are not firmware receive timestamps.",
            "Status.latency_unicast_ms is not the precise delay of an individual FullState packet.",
            "kp_eff and kv_eff are equivalent empirical outer-loop coefficients, not firmware internal PID gains.",
        ],
        "unavailable": unavailable,
        "unavailable_reasons": [f"{item['item']}: {item['reason']}" for item in unavailable],
    }

    _make_plots(
        output_dir, command, pose, axis_index, axis_name, threshold,
        cross_velocity, cross_acceleration, first_order, outer_loop,
        stream_timing, mocap_timing, valid_status_rows,
    )
    clean_summary = _finite_or_none(summary)
    (output_dir / "summary.json").write_text(
        json.dumps(clean_summary, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    (output_dir / "filter_parameters.json").write_text(
        json.dumps(_finite_or_none(filter_parameters), ensure_ascii=False, indent=2), encoding="utf-8"
    )
    _write_csv(
        output_dir / "metrics.csv", metrics,
        ("category", "entity", "metric", "value", "unit", "availability", "definition"),
    )
    _write_csv(
        output_dir / "anomalies.csv", anomalies,
        ("time_sec", "category", "severity", "entity", "value", "threshold", "description"),
    )
    _write_csv(output_dir / "model_parameters.csv", model_parameters, model_parameter_fields)
    _write_csv(
        output_dir / "model_validation.csv", validation_rows,
        ("model_name", "robot_name", "axis", "delay_s", "K", "gain", "tau_s", "bias_mps2",
         "train_rmse", "validation_rmse", "validation_r2", "selected", "split_time_s"),
    )
    return clean_summary


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Offline CSV analysis for Stage 2B cmd_full_state response identification."
    )
    parser.add_argument("input", type=Path, help="Stage 2B trial directory.")
    parser.add_argument("--config", type=Path, default=None)
    parser.add_argument("--output-dir", type=Path, default=None)
    parser.add_argument("--commands-csv", type=Path, default=None)
    parser.add_argument("--topic-csv", type=Path, default=None)
    parser.add_argument("--poses-csv", type=Path, default=None)
    parser.add_argument("--status-csv", type=Path, default=None)
    parser.add_argument("--robot", choices=("nokov1", "nokov2", "nokov3"), default=None)
    return parser.parse_args()


def main() -> None:
    args = _parse_args()
    input_dir = args.input.expanduser().resolve()
    config_path = args.config
    if config_path is None:
        local = input_dir / "cmd_full_state_identification.yaml"
        config_path = local if local.exists() else (
            Path(__file__).resolve().parents[2] / "config" / "cmd_full_state_identification.yaml"
        )
    output_dir = args.output_dir.expanduser().resolve() if args.output_dir else input_dir / "analysis"
    summary = analyze(
        input_dir, config_path.expanduser().resolve(), output_dir,
        commands_path=args.commands_csv.expanduser().resolve() if args.commands_csv else None,
        topic_path=args.topic_csv.expanduser().resolve() if args.topic_csv else None,
        poses_path=args.poses_csv.expanduser().resolve() if args.poses_csv else None,
        status_path=args.status_csv.expanduser().resolve() if args.status_csv else None,
        robot_name=args.robot,
    )
    print(f"Analysis complete: {output_dir}")
    stream = summary["full_state_stream_timing"]
    print(
        f"FullState stream mean rate: {stream['mean_frequency_hz']:.3f} Hz"
        if stream.get("available") else f"FullState stream timing unavailable: {stream.get('reason')}"
    )
    selected = summary["delays"]["model_selected"]
    print(
        f"Model-selected empirical delay: {selected['delay_s']:.4f} s"
        if selected.get("available") else f"Model-selected delay unavailable: {selected.get('reason')}"
    )


if __name__ == "__main__":
    main()
