#!/usr/bin/env python3
"""Generate an operator-facing chart set for one payload-PD trial.

The input directory is expected to contain the recorder's poses.csv,
control.csv, status.csv, events.csv, metadata.json, and saved YAML config.
Raw experiment files are read only; all derived files go into
``analysis_charts`` unless ``--output-dir`` is supplied.
"""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, Patch
import numpy as np
from scipy.spatial.transform import Rotation
import yaml


ROBOTS = ("nokov1", "nokov2", "nokov3")
BODIES = (*ROBOTS, "payload")
CONTROL_PHASES = ("CONTROL_SETTLE", "FORWARD_MOTION", "GOAL_HOVER")
FLIGHT_PHASES = (
    "TAKEOFF",
    "PRE_HOVER",
    "CONTROL_SETTLE",
    "FORWARD_MOTION",
    "GOAL_HOVER",
    "LOW_LEVEL_LAND",
)
PHASE_COLORS = {
    "TAKEOFF": "#dceaf7",
    "PRE_HOVER": "#ececec",
    "CONTROL_SETTLE": "#fff0c7",
    "FORWARD_MOTION": "#dff2df",
    "GOAL_HOVER": "#e5dcf5",
    "LOW_LEVEL_LAND": "#f6dddd",
}
ROBOT_COLORS = {
    "nokov1": "#d62728",
    "nokov2": "#2ca02c",
    "nokov3": "#1f77b4",
}


def read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(newline="", encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def value(row: dict[str, str], key: str) -> float:
    text = row.get(key, "")
    return float(text) if text not in (None, "") else float("nan")


def contiguous_phase_spans(times: np.ndarray, phases: np.ndarray):
    if times.size == 0:
        return []
    changes = np.flatnonzero(phases[1:] != phases[:-1]) + 1
    starts = np.r_[0, changes]
    stops = np.r_[changes, times.size]
    spans = []
    for start, stop in zip(starts, stops):
        if stop - start <= 0:
            continue
        right = times[stop - 1]
        if stop < times.size:
            right = 0.5 * (right + times[stop])
        spans.append((float(times[start]), float(right), str(phases[start])))
    return spans


def shade_phases(axes, spans) -> None:
    if not isinstance(axes, (list, tuple, np.ndarray)):
        axes = [axes]
    for axis in np.ravel(axes):
        for start, stop, phase in spans:
            color = PHASE_COLORS.get(phase)
            if color is not None:
                axis.axvspan(start, stop, color=color, alpha=0.45, zorder=-20)


def phase_legend(axis) -> None:
    handles = [
        Patch(facecolor=PHASE_COLORS[phase], edgecolor="none", label=phase)
        for phase in FLIGHT_PHASES
    ]
    axis.legend(
        handles=handles,
        loc="upper center",
        bbox_to_anchor=(0.5, 1.32),
        ncol=3,
        fontsize=8,
        frameon=False,
    )


def save_figure(fig, path: Path) -> None:
    fig.savefig(path, dpi=170, bbox_inches="tight")
    plt.close(fig)


def load_trial(trial_dir: Path):
    required = (
        "poses.csv",
        "control.csv",
        "status.csv",
        "events.csv",
        "metadata.json",
        "payload_pd_transport.yaml",
    )
    missing = [name for name in required if not (trial_dir / name).is_file()]
    if missing:
        raise FileNotFoundError("missing trial files: " + ", ".join(missing))
    poses = read_csv(trial_dir / "poses.csv")
    control = read_csv(trial_dir / "control.csv")
    status = read_csv(trial_dir / "status.csv")
    events = read_csv(trial_dir / "events.csv")
    with (trial_dir / "metadata.json").open(encoding="utf-8") as handle:
        metadata = json.load(handle)
    with (trial_dir / "payload_pd_transport.yaml").open(encoding="utf-8") as handle:
        config = yaml.safe_load(handle)
    return poses, control, status, events, metadata, config


def event_details(events, event_name: str):
    for row in events:
        if row["event"] == event_name:
            return json.loads(row["details"] or "{}")
    raise KeyError(f"event not found: {event_name}")


def build_pose_arrays(poses, payload_up_body):
    ros_time = np.asarray([value(row, "ros_time_sec") for row in poses])
    header_time = np.asarray([value(row, "header_time_sec") for row in poses])
    phase = np.asarray([row["phase"] for row in poses], dtype=object)
    positions = {
        name: np.asarray(
            [[value(row, f"{name}_{axis}") for axis in "xyz"] for row in poses]
        )
        for name in BODIES
    }
    quaternions = {
        name: np.asarray(
            [[value(row, f"{name}_q{axis}") for axis in "xyzw"] for row in poses]
        )
        for name in BODIES
    }
    valid = {
        name: np.all(np.isfinite(positions[name]), axis=1)
        & np.all(np.isfinite(quaternions[name]), axis=1)
        for name in BODIES
    }
    all_valid = np.logical_and.reduce([valid[name] for name in BODIES])

    centroid = np.full_like(positions["payload"], np.nan)
    relative_xy = np.full((len(poses), 2), np.nan)
    centroid[all_valid] = np.mean(
        [positions[name][all_valid] for name in ROBOTS], axis=0
    )
    relative_xy[all_valid] = (
        positions["payload"][all_valid, :2] - centroid[all_valid, :2]
    )

    tilt_deg = np.full(len(poses), np.nan)
    payload_valid = valid["payload"]
    rotations = Rotation.from_quat(quaternions["payload"][payload_valid]).as_matrix()
    normals = rotations @ np.asarray(payload_up_body, dtype=float)
    tilt_deg[payload_valid] = np.degrees(
        np.arccos(np.clip(normals[:, 2], -1.0, 1.0))
    )
    return {
        "ros_time": ros_time,
        "header_time": header_time,
        "phase": phase,
        "positions": positions,
        "quaternions": quaternions,
        "valid": valid,
        "all_valid": all_valid,
        "centroid": centroid,
        "relative_xy": relative_xy,
        "tilt_deg": tilt_deg,
    }


def rolling_swing_metrics(pose, start_time, stop_time, window_s=3.0):
    valid = pose["all_valid"]
    ros_time = pose["ros_time"]
    header_time = pose["header_time"]
    relative_xy = pose["relative_xy"]
    tilt = pose["tilt_deg"]
    candidate = np.flatnonzero(
        valid & (ros_time >= start_time + window_s) & (ros_time <= stop_time)
    )[::5]
    rows = []
    for index in candidate:
        mask = (
            valid
            & (ros_time >= ros_time[index] - window_s)
            & (ros_time <= ros_time[index])
        )
        timestamps = header_time[mask]
        xy = relative_xy[mask]
        tilts = tilt[mask]
        if timestamps.size < 20:
            continue
        dt = np.diff(timestamps)
        if np.any(dt <= 0.0):
            continue
        centered = xy - np.mean(xy, axis=0)
        speed = np.diff(xy, axis=0) / dt[:, None]
        rows.append(
            (
                ros_time[index],
                np.sqrt(np.mean(np.sum(centered * centered, axis=1))),
                np.max(np.ptp(xy, axis=0)),
                np.sqrt(np.mean(np.sum(speed * speed, axis=1))),
                np.percentile(tilts, 95.0),
            )
        )
    return np.asarray(rows, dtype=float)


def plot_mission_overview(output_dir, pose, takeoff_time, trial_name):
    time_s = pose["ros_time"] - takeoff_time
    phase = pose["phase"]
    spans = contiguous_phase_spans(time_s, phase)
    fig, axes = plt.subplots(3, 1, figsize=(14, 10), sharex=True)
    shade_phases(axes, spans)
    for name in ROBOTS:
        axes[0].plot(
            time_s,
            pose["positions"][name][:, 2],
            color=ROBOT_COLORS[name],
            lw=1.0,
            label=name,
        )
    axes[0].plot(
        time_s,
        pose["positions"]["payload"][:, 2],
        color="black",
        lw=1.4,
        label="payload",
    )
    axes[0].set_ylabel("World Z (m)")
    axes[0].set_title(f"Mission overview — {trial_name}")
    axes[0].legend(ncol=4, fontsize=8, loc="upper right")
    phase_legend(axes[0])

    axes[1].plot(time_s, 100.0 * pose["relative_xy"][:, 0], label="relative X")
    axes[1].plot(time_s, 100.0 * pose["relative_xy"][:, 1], label="relative Y")
    axes[1].set_ylabel("Payload − UAV centroid (cm)")
    axes[1].legend(ncol=2, fontsize=8, loc="upper right")

    axes[2].plot(time_s, pose["tilt_deg"], color="#7b3294", lw=1.0)
    axes[2].axhline(10.0, color="black", ls="--", lw=1.0, label="settle P95 limit")
    axes[2].axhline(20.0, color="#e67e22", ls=":", lw=1.0, label="runtime warning")
    axes[2].set_ylabel("Payload tilt (deg)")
    axes[2].set_xlabel("Time from TAKEOFF (s)")
    axes[2].legend(fontsize=8, loc="upper right")
    for axis in axes:
        axis.grid(True, alpha=0.25)
    save_figure(fig, output_dir / "01_mission_overview.png")


def plot_swing_metrics(
    output_dir, rolling, takeoff_time, pose, thresholds, trial_name
):
    time_s = rolling[:, 0] - takeoff_time
    pose_time = pose["ros_time"] - takeoff_time
    spans = contiguous_phase_spans(pose_time, pose["phase"])
    labels = (
        "Relative XY RMS (cm)",
        "Largest axis peak-to-peak (cm)",
        "Relative horizontal speed RMS (m/s)",
        "Payload tilt P95 (deg)",
    )
    scale = (100.0, 100.0, 1.0, 1.0)
    limits = (
        thresholds["payload_settle_relative_xy_rms_m"],
        thresholds["payload_settle_axis_peak_to_peak_m"],
        thresholds["payload_settle_horizontal_speed_rms_mps"],
        thresholds["payload_settle_tilt_p95_deg"],
    )
    fig, axes = plt.subplots(4, 1, figsize=(14, 11), sharex=True)
    shade_phases(axes, spans)
    for index, axis in enumerate(axes):
        axis.plot(time_s, rolling[:, index + 1] * scale[index], lw=1.5)
        axis.axhline(
            limits[index] * scale[index],
            color="#d62728",
            ls="--",
            lw=1.2,
            label="settle limit",
        )
        axis.set_ylabel(labels[index])
        axis.grid(True, alpha=0.25)
        axis.legend(fontsize=8, loc="upper right")
    axes[0].set_title(f"Rolling 3-second swing checks — {trial_name}")
    phase_legend(axes[0])
    axes[-1].set_xlabel("Time from TAKEOFF (s)")
    save_figure(fig, output_dir / "02_rolling_swing_metrics.png")


def active_control_rows(control):
    return [
        row
        for row in control
        if row["phase"] in CONTROL_PHASES and row.get("actual_payload_x", "") != ""
    ]


def array_from_rows(rows, columns):
    return np.asarray([[value(row, column) for column in columns] for row in rows])


def plot_controller(output_dir, control, trial_name):
    rows = active_control_rows(control)
    ros_time = np.asarray([value(row, "ros_time_sec") for row in rows])
    time_s = ros_time - ros_time[0]
    phase = np.asarray([row["phase"] for row in rows], dtype=object)
    spans = contiguous_phase_spans(time_s, phase)
    error = array_from_rows(rows, ("payload_error_x", "payload_error_y", "payload_error_z"))
    tilt = array_from_rows(rows, ("tilt_angle_deg",))[:, 0]
    common = array_from_rows(rows, ("common_x", "common_y", "common_z"))
    differential = array_from_rows(
        rows,
        tuple(f"{name}_differential_z" for name in ROBOTS),
    )

    fig, axes = plt.subplots(4, 1, figsize=(14, 11), sharex=True)
    shade_phases(axes, spans)
    for index, name in enumerate("XYZ"):
        axes[0].plot(time_s, 100.0 * error[:, index], label=f"error {name}")
    axes[0].set_ylabel("Payload error (cm)")
    axes[0].set_title(f"Controller inputs and outputs — {trial_name}")
    axes[0].legend(ncol=3, fontsize=8, loc="upper right")
    phase_legend(axes[0])

    axes[1].plot(time_s, tilt, color="#7b3294")
    axes[1].axhline(10.0, color="black", ls="--", lw=1.0)
    axes[1].set_ylabel("Tilt (deg)")

    for index, name in enumerate("XYZ"):
        axes[2].plot(time_s, 1000.0 * common[:, index], label=f"common {name}")
    axes[2].set_ylabel("Common correction (mm)")
    axes[2].legend(ncol=3, fontsize=8, loc="upper right")

    for index, name in enumerate(ROBOTS):
        axes[3].plot(
            time_s,
            1000.0 * differential[:, index],
            color=ROBOT_COLORS[name],
            label=f"{name} differential Z",
        )
    axes[3].set_ylabel("Differential Z (mm)")
    axes[3].set_xlabel("Closed-loop time (s)")
    axes[3].legend(ncol=3, fontsize=8, loc="upper right")
    for axis in axes:
        axis.grid(True, alpha=0.25)
    save_figure(fig, output_dir / "03_controller_response.png")


def plot_formation(output_dir, pose, control, takeoff_time, safety, trial_name):
    time_s = pose["ros_time"] - takeoff_time
    spans = contiguous_phase_spans(time_s, pose["phase"])
    rows = active_control_rows(control)
    control_time = np.asarray([value(row, "ros_time_sec") for row in rows]) - takeoff_time

    fig, axes = plt.subplots(2, 1, figsize=(14, 8), sharex=True)
    shade_phases(axes, spans)
    pairs = (("nokov1", "nokov2"), ("nokov1", "nokov3"), ("nokov2", "nokov3"))
    for first, second in pairs:
        distance = np.linalg.norm(
            pose["positions"][first][:, :2] - pose["positions"][second][:, :2],
            axis=1,
        )
        axes[0].plot(time_s, distance, lw=1.0, label=f"{first}–{second}")
    axes[0].axhline(
        safety["minimum_flight_separation_warning_m"],
        color="#e67e22",
        ls="--",
        label="warning separation",
    )
    axes[0].axhline(
        safety["minimum_flight_separation_abort_m"],
        color="#d62728",
        ls=":",
        label="abort separation",
    )
    axes[0].set_ylabel("Horizontal separation (m)")
    axes[0].set_title(f"Formation and onboard tracking — {trial_name}")
    axes[0].legend(ncol=3, fontsize=8, loc="upper right")
    phase_legend(axes[0])

    for name in ROBOTS:
        actual = array_from_rows(
            rows, tuple(f"{name}_actual_{axis}" for axis in "xyz")
        )
        target = array_from_rows(
            rows, tuple(f"{name}_target_{axis}" for axis in "xyz")
        )
        error_norm = np.linalg.norm(target - actual, axis=1)
        axes[1].plot(
            control_time,
            100.0 * error_norm,
            color=ROBOT_COLORS[name],
            label=name,
        )
    axes[1].set_ylabel("UAV target error norm (cm)")
    axes[1].set_xlabel("Time from TAKEOFF (s)")
    axes[1].legend(ncol=3, fontsize=8, loc="upper right")
    for axis in axes:
        axis.grid(True, alpha=0.25)
    save_figure(fig, output_dir / "04_formation_tracking.png")


def plot_battery(output_dir, status, takeoff_time, trial_name):
    fig, axes = plt.subplots(2, 1, figsize=(14, 8), sharex=True)
    all_times = []
    all_phases = []
    for name in ROBOTS:
        rows = [row for row in status if row["robot_name"] == name]
        time_s = np.asarray([value(row, "ros_time_sec") for row in rows]) - takeoff_time
        battery = np.asarray([value(row, "battery_voltage") for row in rows])
        rssi = np.asarray([value(row, "rssi") for row in rows])
        pm_state = np.asarray([int(float(row["pm_state"])) for row in rows])
        axes[0].plot(
            time_s,
            battery,
            marker=".",
            ms=3,
            color=ROBOT_COLORS[name],
            label=name,
        )
        low = pm_state == 3
        axes[0].scatter(
            time_s[low], battery[low], s=10, color=ROBOT_COLORS[name], marker="x"
        )
        axes[1].plot(
            time_s,
            rssi,
            marker=".",
            ms=3,
            color=ROBOT_COLORS[name],
            label=name,
        )
        all_times.extend(time_s.tolist())
        all_phases.extend([row["phase"] for row in rows])

    order = np.argsort(all_times)
    spans = contiguous_phase_spans(
        np.asarray(all_times)[order], np.asarray(all_phases, dtype=object)[order]
    )
    shade_phases(axes, spans)
    axes[0].set_title(f"Battery and radio status — {trial_name}")
    axes[0].set_ylabel("Battery voltage (V)")
    axes[0].legend(ncol=3, fontsize=8, loc="upper right")
    phase_legend(axes[0])
    axes[1].set_ylabel("RSSI magnitude (lower is better)")
    axes[1].set_xlabel("Time from TAKEOFF (s)")
    axes[1].legend(ncol=3, fontsize=8, loc="upper right")
    for axis in axes:
        axis.grid(True, alpha=0.25)
    save_figure(fig, output_dir / "05_battery_radio.png")


def plot_relative_xy(output_dir, pose, control, reference_details, safety, trial_name):
    rows = active_control_rows(control)
    start = value(rows[0], "ros_time_sec")
    stop = value(rows[-1], "ros_time_sec")
    mask = (
        pose["all_valid"]
        & (pose["ros_time"] >= start)
        & (pose["ros_time"] <= stop)
    )
    payload_start = np.asarray(reference_details["payload_start_m"])
    uav_start = np.asarray(reference_details["uav_start_m"])
    relative_reference = payload_start[:2] - np.mean(uav_start[:, :2], axis=0)
    delta = pose["relative_xy"][mask] - relative_reference
    color_time = pose["ros_time"][mask] - start

    fig, axis = plt.subplots(figsize=(9, 8))
    points = axis.scatter(
        100.0 * delta[:, 0],
        100.0 * delta[:, 1],
        c=color_time,
        cmap="viridis",
        s=6,
        alpha=0.8,
    )
    axis.scatter(0.0, 0.0, color="black", marker="+", s=100, label="captured reference")
    for key, color, style, label in (
        ("payload_relative_swing_warning_m", "#e67e22", "--", "runtime warning radius"),
        ("payload_relative_swing_abort_m", "#d62728", ":", "runtime abort radius"),
    ):
        radius_cm = 100.0 * float(safety[key])
        axis.add_patch(
            Circle(
                (0.0, 0.0),
                radius_cm,
                fill=False,
                color=color,
                ls=style,
                lw=1.3,
                label=label,
            )
        )
    axis.set_aspect("equal", adjustable="box")
    extent = max(7.0, 1.1 * np.nanmax(np.abs(100.0 * delta)))
    abort_extent = 1.05 * 100.0 * float(safety["payload_relative_swing_abort_m"])
    extent = max(extent, abort_extent)
    axis.set_xlim(-extent, extent)
    axis.set_ylim(-extent, extent)
    axis.set_xlabel("Relative X deviation (cm)")
    axis.set_ylabel("Relative Y deviation (cm)")
    axis.set_title(f"Payload motion relative to the UAV centroid — {trial_name}")
    axis.grid(True, alpha=0.25)
    axis.legend(fontsize=8, loc="upper right")
    fig.colorbar(points, ax=axis, label="Closed-loop time (s)")
    save_figure(fig, output_dir / "06_relative_xy_path.png")


def build_summary(
    output_dir, metadata, events, pose, rolling, control, status, takeoff_time
):
    safety = metadata["config"]["safety"]
    control_rows = active_control_rows(control)
    common = array_from_rows(control_rows, ("common_x", "common_y", "common_z"))
    differential = array_from_rows(
        control_rows, tuple(f"{name}_differential_z" for name in ROBOTS)
    )
    error = array_from_rows(
        control_rows, ("payload_error_x", "payload_error_y", "payload_error_z")
    )
    battery = {}
    for name in ROBOTS:
        values = [
            value(row, "battery_voltage")
            for row in status
            if row["robot_name"] == name
        ]
        goal_values = [
            value(row, "battery_voltage")
            for row in status
            if row["robot_name"] == name and row["phase"] == "GOAL_HOVER"
        ]
        battery[name] = {
            "first_v": float(values[0]),
            "minimum_v": float(np.min(values)),
            "goal_minimum_v": float(np.min(goal_values)),
        }

    gate_events = []
    for row in events:
        if row["event"] == "PAYLOAD_SWING_GATE_PASSED":
            gate_events.append(json.loads(row["details"]))
    summary = {
        "experiment_id": metadata["experiment_id"],
        "trial_id": metadata["trial_id"],
        "distance_m": metadata["config"]["mission"]["distance_m"],
        "transport_duration_s": metadata["config"]["mission"][
            "transport_duration_s"
        ],
        "gate_passes": gate_events,
        "rolling_3s_maximum": {
            "relative_xy_rms_m": float(np.max(rolling[:, 1])),
            "axis_peak_to_peak_m": float(np.max(rolling[:, 2])),
            "horizontal_speed_rms_mps": float(np.max(rolling[:, 3])),
            "tilt_p95_deg": float(np.max(rolling[:, 4])),
        },
        "rolling_3s_final": {
            "relative_xy_rms_m": float(rolling[-1, 1]),
            "axis_peak_to_peak_m": float(rolling[-1, 2]),
            "horizontal_speed_rms_mps": float(rolling[-1, 3]),
            "tilt_p95_deg": float(rolling[-1, 4]),
        },
        "settle_limits": {
            key: safety[key]
            for key in (
                "payload_settle_relative_xy_rms_m",
                "payload_settle_axis_peak_to_peak_m",
                "payload_settle_horizontal_speed_rms_mps",
                "payload_settle_tilt_p95_deg",
            )
        },
        "controller": {
            "payload_error_norm_p95_m": float(
                np.percentile(np.linalg.norm(error, axis=1), 95.0)
            ),
            "maximum_common_xyz_m": float(np.max(np.linalg.norm(common, axis=1))),
            "maximum_differential_z_m": float(np.max(np.abs(differential))),
        },
        "battery": battery,
        "pose_missing_rows": {
            name: int(np.sum(~pose["valid"][name])) for name in BODIES
        },
    }
    with (output_dir / "summary.json").open("w", encoding="utf-8") as handle:
        json.dump(summary, handle, ensure_ascii=False, indent=2)

    report = f"""# {metadata['experiment_id']} / {metadata['trial_id']} charts

This directory contains derived plots only. The recorder CSV files in the parent
directory remain the source of truth.

- `01_mission_overview.png`: altitude, payload-to-centroid displacement, and tilt over the whole mission.
- `02_rolling_swing_metrics.png`: the same rolling 3-second checks used by the settle gate, with saved thresholds.
- `03_controller_response.png`: payload error and tilt entering the controller, followed by common and differential corrections.
- `04_formation_tracking.png`: pairwise spacing and each UAV's target-tracking error.
- `05_battery_radio.png`: battery sag, LOW_POWER samples, and RSSI magnitude.
- `06_relative_xy_path.png`: top-down payload motion relative to the captured UAV-centroid reference.
- `summary.json`: key numerical values used to interpret the plots.
"""
    (output_dir / "README.md").write_text(report, encoding="utf-8")
    return summary


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trial_dir", type=Path)
    parser.add_argument("--output-dir", type=Path)
    return parser.parse_args()


def main():
    args = parse_args()
    trial_dir = args.trial_dir.resolve()
    output_dir = (
        args.output_dir.resolve()
        if args.output_dir is not None
        else trial_dir / "analysis_charts"
    )
    output_dir.mkdir(parents=True, exist_ok=True)
    poses, control, status, events, metadata, config = load_trial(trial_dir)
    reference_details = event_details(events, "HOVER_REFERENCE_CAPTURED")
    pose = build_pose_arrays(poses, reference_details["payload_up_body"])
    takeoff_time = next(
        value(row, "ros_time_sec")
        for row in events
        if row["event"] == "PHASE_CHANGED" and row["phase"] == "TAKEOFF"
    )
    pre_hover_time = next(
        value(row, "ros_time_sec")
        for row in events
        if row["event"] == "PHASE_CHANGED" and row["phase"] == "PRE_HOVER"
    )
    goal_stop = next(
        value(row, "ros_time_sec")
        for row in events
        if row["event"] == "PHASE_CHANGED" and row["phase"] == "LOW_LEVEL_LAND"
    )
    rolling = rolling_swing_metrics(pose, pre_hover_time, goal_stop)
    trial_name = f"{metadata['experiment_id']} / {metadata['trial_id']}"
    safety = config["safety"]

    plot_mission_overview(output_dir, pose, takeoff_time, trial_name)
    plot_swing_metrics(output_dir, rolling, takeoff_time, pose, safety, trial_name)
    plot_controller(output_dir, control, trial_name)
    plot_formation(output_dir, pose, control, takeoff_time, safety, trial_name)
    plot_battery(output_dir, status, takeoff_time, trial_name)
    plot_relative_xy(
        output_dir, pose, control, reference_details, safety, trial_name
    )
    summary = build_summary(
        output_dir,
        metadata,
        events,
        pose,
        rolling,
        control,
        status,
        takeoff_time,
    )
    print(json.dumps({"output_dir": str(output_dir), **summary}, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
