#!/usr/bin/env python3
"""Offline metrics for the Stage 2B-5 three-UAV suspended-payload dataset.

This reports coupled-system observables only. It deliberately does not fit or
reinterpret per-UAV K/tau/d actuator parameters while ropes, payload, and the
other two aircraft are coupled into the response.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
from pathlib import Path
from typing import Any, Mapping

os.environ.setdefault("MPLBACKEND", "Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml
from scipy.signal import savgol_filter

NAMES = ("nokov1", "nokov2", "nokov3")
PAIRS = (("nokov1", "nokov2"), ("nokov1", "nokov3"), ("nokov2", "nokov3"))
PROFILE_PHASES = ("PROFILE_HOLD_BEFORE", "PROFILE_RAMP_UP", "PROFILE_CONSTANT", "PROFILE_RAMP_DOWN", "PROFILE_HOLD_AFTER")


def _read(path: Path) -> list[dict[str, str]]:
    return list(csv.DictReader(path.open(encoding="utf-8", newline=""))) if path.exists() else []


def _num(value: Any, default: float = math.nan) -> float:
    try: return float(value) if value not in (None, "") else default
    except (TypeError, ValueError): return default


def _finite(value: Any) -> Any:
    if isinstance(value, np.generic): value = value.item()
    if isinstance(value, np.ndarray): return [_finite(v) for v in value.tolist()]
    if isinstance(value, float) and not math.isfinite(value): return None
    if isinstance(value, dict): return {k: _finite(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)): return [_finite(v) for v in value]
    return value


def _window(length: int, requested: int, poly: int) -> int:
    candidate = min(requested, length if length % 2 else length - 1)
    return candidate if candidate >= poly + 2 + ((poly + 2) % 2 == 0) else 0


def _kin(time_s: np.ndarray, raw: np.ndarray, window: int, poly: int) -> dict[str, np.ndarray | int]:
    values = raw.copy()
    for axis in range(3):
        good = np.isfinite(values[:, axis])
        if np.count_nonzero(good) < 3: raise ValueError("insufficient finite pose samples")
        values[:, axis] = np.interp(time_s, time_s[good], values[good, axis])
    width = _window(len(time_s), window, poly)
    position = savgol_filter(values, width, poly, axis=0, mode="interp") if width else values
    velocity = np.gradient(position, time_s, axis=0, edge_order=1)
    velocity = savgol_filter(velocity, width, poly, axis=0, mode="interp") if width else velocity
    acceleration = np.gradient(velocity, time_s, axis=0, edge_order=1)
    return {"position": position, "velocity": velocity, "acceleration": acceleration, "speed": np.linalg.norm(velocity, axis=1), "window": width}


def _normalize_quaternion(q: np.ndarray) -> np.ndarray:
    q = q.copy(); norm = np.linalg.norm(q, axis=1); good = norm > 1e-12
    q[good] /= norm[good, None]
    for index in range(1, len(q)):
        if np.dot(q[index - 1], q[index]) < 0: q[index] *= -1
    return q


def _payload_attitude(time_s: np.ndarray, q: np.ndarray) -> dict[str, np.ndarray]:
    q = _normalize_quaternion(q); x, y, z, w = q.T
    roll = np.arctan2(2 * (w*x + y*z), 1 - 2 * (x*x + y*y))
    pitch = np.arcsin(np.clip(2 * (w*y - z*x), -1, 1))
    yaw = np.arctan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
    qdot = np.gradient(q, time_s, axis=0, edge_order=1)
    # omega = 2 * qdot * conjugate(q), vector part, for ROS xyzw quaternions.
    vx = 2 * (qdot[:, 3]*x - qdot[:, 0]*w - qdot[:, 1]*z + qdot[:, 2]*y)
    vy = 2 * (qdot[:, 3]*y + qdot[:, 0]*z - qdot[:, 1]*w - qdot[:, 2]*x)
    vz = 2 * (qdot[:, 3]*z - qdot[:, 0]*y + qdot[:, 1]*x - qdot[:, 2]*w)
    return {"quaternion": q, "roll": roll, "pitch": pitch, "yaw": yaw, "omega": np.column_stack((vx, vy, vz))}


def _delay(command_t: np.ndarray, command_v: np.ndarray, actual_t: np.ndarray, actual_v: np.ndarray) -> float | None:
    onset = np.where(np.abs(command_v) >= 0.005)[0]
    if not onset.size: return None
    start = command_t[onset[0]]; direction = 1 if command_v[onset[-1]] >= 0 else -1
    baseline = np.median(actual_v[actual_t < start])
    threshold = max(.005, .1 * np.max(np.abs(command_v)))
    mask = (actual_t >= start) & (direction * (actual_v - baseline) >= threshold)
    indices = np.where(mask)[0]
    return float(actual_t[indices[0]] - start) if indices.size else None


def _interval_metrics(times: np.ndarray, expected_period_s: float | None = None) -> dict[str, float | None]:
    """Summarize one monotonic timestamp stream without assuming perfect rate."""
    delta = np.diff(times[np.isfinite(times)])
    delta = delta[delta > 0]
    if not delta.size:
        return {"sample_count": int(len(times)), "mean_rate_hz": None, "dt_mean_s": None, "dt_p95_s": None, "dt_max_s": None, "jitter_abs_p95_s": None, "jitter_abs_max_s": None}
    result = {
        "sample_count": int(len(times)),
        "mean_rate_hz": float(1.0 / np.mean(delta)),
        "dt_mean_s": float(np.mean(delta)),
        "dt_p95_s": float(np.percentile(delta, 95)),
        "dt_max_s": float(np.max(delta)),
        "jitter_abs_p95_s": None,
        "jitter_abs_max_s": None,
    }
    if expected_period_s is not None:
        jitter = np.abs(delta - expected_period_s)
        result["jitter_abs_p95_s"] = float(np.percentile(jitter, 95))
        result["jitter_abs_max_s"] = float(np.max(jitter))
    return result


def analyze(input_dir: Path, config_path: Path, output_dir: Path) -> dict[str, Any]:
    config = yaml.safe_load(config_path.read_text(encoding="utf-8")) or {}
    cfg = config.get("analysis", {}); rows = _read(input_dir / "poses.csv")
    rows = [r for r in rows if r.get("phase", "") in PROFILE_PHASES and all(_num(r.get(f"{n}_{a}")) == _num(r.get(f"{n}_{a}")) for n in NAMES for a in "xyz") and all(_num(r.get(f"payload_{a}")) == _num(r.get(f"payload_{a}")) for a in ("x", "y", "z", "qx", "qy", "qz", "qw"))]
    time_raw = np.array([_num(r.get("header_time_sec")) for r in rows]); order = np.argsort(time_raw); rows = [rows[i] for i in order]; time_raw = time_raw[order]
    keep = np.r_[True, np.diff(time_raw) > 0]; rows = [r for r, flag in zip(rows, keep) if flag]; time_s = time_raw[keep]
    if len(rows) < 30: raise ValueError("Stage 2B-5 needs at least 30 complete three-UAV/payload pose samples in profile phases")
    pose_monotonic = np.array([_num(r.get("monotonic_time_sec")) for r in rows])
    window, poly = int(cfg.get("savgol_window_length", 11)), int(cfg.get("savgol_polyorder", 3))
    positions = {n: np.array([[_num(r[f"{n}_{a}"]) for a in "xyz"] for r in rows]) for n in NAMES}
    payload_raw = np.array([[_num(r[f"payload_{a}"]) for a in "xyz"] for r in rows])
    payload_q = np.array([[_num(r[f"payload_q{a}"]) for a in "xyzw"] for r in rows])
    centroid_raw = np.mean(np.stack([positions[n] for n in NAMES]), axis=0)
    kin = {**{n: _kin(time_s, positions[n], window, poly) for n in NAMES}, "centroid": _kin(time_s, centroid_raw, window, poly), "payload": _kin(time_s, payload_raw, window, poly)}
    attitude = _payload_attitude(time_s, payload_q)
    reference_count = max(5, int(np.count_nonzero([r.get("phase") == "PROFILE_HOLD_BEFORE" for r in rows]) // 2))
    reference = slice(0, reference_count)
    offsets = {n: np.median(kin[n]["position"][reference] - kin["centroid"]["position"][reference], axis=0) for n in NAMES}
    shape = {n: np.linalg.norm(kin[n]["position"] - kin["centroid"]["position"] - offsets[n], axis=1) for n in NAMES}
    formation = np.sqrt(np.mean(np.column_stack([shape[n]**2 for n in NAMES]), axis=1))
    pairs = {f"{a}-{b}": np.linalg.norm(kin[a]["position"] - kin[b]["position"], axis=1) for a, b in PAIRS}
    payload_relative = kin["payload"]["position"] - kin["centroid"]["position"]
    relative_reference = np.median(payload_relative[reference], axis=0)
    vectors = payload_relative; denom = np.linalg.norm(vectors, axis=1) * np.linalg.norm(relative_reference)
    swing = np.degrees(np.arccos(np.clip((vectors @ relative_reference) / np.maximum(denom, 1e-12), -1, 1)))
    commands = _read(input_dir / "full_state_commands.csv")
    commands = [r for r in commands if r.get("phase", "") in PROFILE_PHASES]
    command_delay: dict[str, Any] = {}; command_skew = []; command_timing: dict[str, Any] = {}
    if commands:
        grouped = [commands[i:i+3] for i in range(0, len(commands) - 2, 3)]
        command_skew = [max(_num(r.get("publish_before_monotonic_sec")) for r in g) - min(_num(r.get("publish_before_monotonic_sec")) for r in g) for g in grouped if {r.get("robot_name") for r in g} == set(NAMES)]
        by_name = {n: [r for r in commands if r.get("robot_name") == n] for n in NAMES}
        for n in NAMES:
            cr = by_name[n]; ct = np.array([_num(r.get("publish_before_monotonic_sec")) for r in cr]); cv = np.array([_num(r.get("velocity_x")) for r in cr])
            command_delay[n] = _delay(ct, cv, pose_monotonic, kin[n]["velocity"][:, 0]) if len(cr) else None
            command_timing[n] = _interval_metrics(ct, 1.0 / float(config["stream"]["hz"]))
        centroid_command_t = np.array([np.median([_num(r.get("publish_before_monotonic_sec")) for r in g]) for g in grouped if {r.get("robot_name") for r in g} == set(NAMES)])
        centroid_command_v = np.array([np.mean([_num(r.get("velocity_x")) for r in g]) for g in grouped if {r.get("robot_name") for r in g} == set(NAMES)])
        command_delay["centroid"] = _delay(centroid_command_t, centroid_command_v, pose_monotonic, kin["centroid"]["velocity"][:, 0]) if len(centroid_command_t) else None
        command_delay["payload"] = _delay(centroid_command_t, centroid_command_v, pose_monotonic, kin["payload"]["velocity"][:, 0]) if len(centroid_command_t) else None
    finite_delays = [v for n, v in command_delay.items() if n in NAMES and v is not None]
    status = _read(input_dir / "status.csv"); battery = {}
    for n in NAMES:
        values = np.array([_num(r.get("battery_voltage")) for r in status if r.get("robot_name") == n]); values = values[np.isfinite(values) & (values > 0)]
        battery[n] = {"start_voltage_v": float(values[0]) if values.size else None, "minimum_voltage_v": float(np.min(values)) if values.size else None, "end_voltage_v": float(values[-1]) if values.size else None}
    recorder = json.loads((input_dir / "recorder_summary.json").read_text()) if (input_dir / "recorder_summary.json").exists() else {}
    centroid_speed = kin["centroid"]["speed"]
    payload_speed = kin["payload"]["speed"]
    payload_omega = np.linalg.norm(attitude["omega"], axis=1)
    max_tilt_deg = float(np.degrees(np.nanmax(np.hypot(attitude["roll"], attitude["pitch"]))))
    output_dir.mkdir(parents=True, exist_ok=False)
    derived_fields = [
        "profile_time_s", "phase", "centroid_x_m", "centroid_y_m", "centroid_z_m",
        "centroid_vx_m_s", "centroid_vy_m_s", "centroid_vz_m_s",
        "centroid_ax_m_s2", "centroid_ay_m_s2", "centroid_az_m_s2",
        "payload_x_m", "payload_y_m", "payload_z_m", "payload_vx_m_s", "payload_vy_m_s", "payload_vz_m_s",
        "payload_omega_x_rad_s", "payload_omega_y_rad_s", "payload_omega_z_rad_s",
        "payload_roll_deg", "payload_pitch_deg", "payload_yaw_deg", "payload_swing_deg",
        "formation_rms_error_m", "distance_nokov1_nokov2_m", "distance_nokov1_nokov3_m", "distance_nokov2_nokov3_m",
    ]
    with (output_dir / "derived_timeseries.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=derived_fields)
        writer.writeheader()
        for index, row in enumerate(rows):
            writer.writerow(_finite({
                "profile_time_s": time_s[index] - time_s[0], "phase": row.get("phase"),
                **{f"centroid_{axis}_m": kin["centroid"]["position"][index, col] for col, axis in enumerate("xyz")},
                **{f"centroid_v{axis}_m_s": kin["centroid"]["velocity"][index, col] for col, axis in enumerate("xyz")},
                **{f"centroid_a{axis}_m_s2": kin["centroid"]["acceleration"][index, col] for col, axis in enumerate("xyz")},
                **{f"payload_{axis}_m": kin["payload"]["position"][index, col] for col, axis in enumerate("xyz")},
                **{f"payload_v{axis}_m_s": kin["payload"]["velocity"][index, col] for col, axis in enumerate("xyz")},
                **{f"payload_omega_{axis}_rad_s": attitude["omega"][index, col] for col, axis in enumerate("xyz")},
                "payload_roll_deg": np.degrees(attitude["roll"][index]),
                "payload_pitch_deg": np.degrees(attitude["pitch"][index]),
                "payload_yaw_deg": np.degrees(attitude["yaw"][index]),
                "payload_swing_deg": swing[index], "formation_rms_error_m": formation[index],
                "distance_nokov1_nokov2_m": pairs["nokov1-nokov2"][index],
                "distance_nokov1_nokov3_m": pairs["nokov1-nokov3"][index],
                "distance_nokov2_nokov3_m": pairs["nokov2-nokov3"][index],
            }))
    summary = {
        "analysis_kind": "stage2b5_coupled_system_validation",
        "input_directory": str(input_dir),
        "scope": "coupled UAV+rope+payload response; no per-UAV K/tau/d fit",
        "sample_count": len(rows), "profile_duration_s": float(time_s[-1] - time_s[0]),
        "filter": {"savgol_window": int(kin["centroid"]["window"]), "derivative_timebase": "poses.header_time_sec"},
        "derived_timeseries": "derived_timeseries.csv",
        "centroid": {
            "speed_max_m_s": float(np.max(centroid_speed)),
            "speed_p95_m_s": float(np.percentile(centroid_speed, 95)),
            "acceleration_max_m_s2": float(np.max(np.linalg.norm(kin["centroid"]["acceleration"], axis=1))),
        },
        "payload": {
            "speed_max_m_s": float(np.max(payload_speed)),
            "speed_p95_m_s": float(np.percentile(payload_speed, 95)),
            "angular_speed_max_rad_s": float(np.max(payload_omega)),
            "angular_speed_p95_rad_s": float(np.percentile(payload_omega, 95)),
            "max_swing_angle_deg": float(np.nanmax(swing)),
            "max_tilt_deg": max_tilt_deg,
            "max_abs_roll_deg": float(np.degrees(np.max(np.abs(attitude["roll"]))),),
            "max_abs_pitch_deg": float(np.degrees(np.max(np.abs(attitude["pitch"]))),),
            "max_abs_yaw_deg": float(np.degrees(np.max(np.abs(attitude["yaw"]))),),
        },
        "formation": {"shape_error_rms_m": float(np.sqrt(np.mean(formation ** 2))), "shape_error_max_m": float(np.max(formation)), "minimum_pairwise_distance_m": float(min(np.min(v) for v in pairs.values())), "pairwise_distance_mean_m": {key: float(np.mean(value)) for key, value in pairs.items()}},
        "response": {"centroid_delay_s": command_delay.get("centroid"), "payload_delay_s": command_delay.get("payload"), "individual_response_delay_s": {n: command_delay.get(n) for n in NAMES}, "individual_response_skew_s": float(max(finite_delays) - min(finite_delays)) if finite_delays else None, "full_state_command_skew_p95_s": float(np.percentile(command_skew, 95)) if command_skew else None, "full_state_command_skew_max_s": float(max(command_skew)) if command_skew else None},
        "timing": {"nokov": _interval_metrics(pose_monotonic), "full_state_per_robot": command_timing},
        "battery": battery, "recording": {"drop_count_total": recorder.get("drop_count_total"), "callback_counts": recorder.get("callback_counts", {})},
    }
    metrics = [{"category":"formation","metric":"shape_error_rms_m","value":summary["formation"]["shape_error_rms_m"],"unit":"m"},{"category":"formation","metric":"minimum_pairwise_distance_m","value":summary["formation"]["minimum_pairwise_distance_m"],"unit":"m"},{"category":"payload","metric":"max_swing_angle_deg","value":summary["payload"]["max_swing_angle_deg"],"unit":"deg"},{"category":"payload","metric":"max_tilt_deg","value":summary["payload"]["max_tilt_deg"],"unit":"deg"},{"category":"response","metric":"centroid_delay_s","value":command_delay.get("centroid"),"unit":"s"},{"category":"response","metric":"payload_delay_s","value":command_delay.get("payload"),"unit":"s"},{"category":"command","metric":"full_state_command_skew_p95_s","value":summary["response"]["full_state_command_skew_p95_s"],"unit":"s"}]
    with (output_dir/"metrics.csv").open("w",newline="",encoding="utf-8") as f: w=csv.DictWriter(f,fieldnames=("category","metric","value","unit"));w.writeheader();w.writerows(_finite(metrics))
    t = time_s-time_s[0]
    def save(name: str, draw) -> None:
        fig, ax=plt.subplots(figsize=(9,4)); draw(ax); ax.grid(alpha=.25); fig.tight_layout(); fig.savefig(output_dir/name,dpi=180); plt.close(fig)
    save("centroid_payload_response.png", lambda ax: (ax.plot(t,kin["centroid"]["position"][:,0],label="centroid X"),ax.plot(t,kin["payload"]["position"][:,0],label="payload X"),ax.set_ylabel("X (m)"),ax.set_xlabel("profile time (s)"),ax.legend()))
    save("formation_error.png", lambda ax: (ax.plot(t,formation,label="formation RMS"),[ax.plot(t,shape[n],lw=.8,label=n) for n in NAMES],ax.set_ylabel("error (m)"),ax.set_xlabel("profile time (s)"),ax.legend()))
    save("payload_attitude.png", lambda ax: (ax.plot(t,np.degrees(attitude["roll"]),label="roll"),ax.plot(t,np.degrees(attitude["pitch"]),label="pitch"),ax.plot(t,swing,label="swing angle"),ax.set_ylabel("angle (deg)"),ax.set_xlabel("profile time (s)"),ax.legend()))
    save("pairwise_distance.png", lambda ax: ([ax.plot(t,v,label=k) for k,v in pairs.items()],ax.set_ylabel("distance (m)"),ax.set_xlabel("profile time (s)"),ax.legend()))
    (output_dir/"summary.json").write_text(json.dumps(_finite(summary),ensure_ascii=False,indent=2),encoding="utf-8")
    return _finite(summary)


def main() -> None:
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument("input",type=Path);parser.add_argument("--config",type=Path,required=True);parser.add_argument("--output-dir",type=Path,default=None);args=parser.parse_args()
    output=args.output_dir or args.input/"coupled_analysis"; analyze(args.input,args.config,output);print(f"Stage 2B-5 coupled analysis written to {output}")


if __name__ == "__main__": main()
