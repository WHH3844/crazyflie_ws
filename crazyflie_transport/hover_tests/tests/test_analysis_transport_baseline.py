import csv
import json
import sys
from pathlib import Path

import numpy as np


HOVER_TESTS = Path(__file__).resolve().parents[1]
CRAZYFLIE_TRANSPORT_ROOT = HOVER_TESTS.parent
if str(CRAZYFLIE_TRANSPORT_ROOT) not in sys.path:
    sys.path.insert(0, str(CRAZYFLIE_TRANSPORT_ROOT))

from hover_tests.analysis.analysis_transport_baseline import analyze
from hover_tests.recording.transport_experiment_recorder import POSES_FIELDS


def _write(path, rows):
    fieldnames = list(dict.fromkeys(key for row in rows for key in row))
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def _read(path):
    with path.open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def _smooth7(u):
    u = np.clip(u, 0.0, 1.0)
    return 35 * u**4 - 84 * u**5 + 70 * u**6 - 20 * u**7


def test_pose_schema_preserves_legacy_prefix_and_appends_payload_columns():
    legacy_fields = (
        "ros_time_sec", "monotonic_time_sec", "experiment_id", "trial_id",
        "phase", "header_time_sec", "header_frame_id", "header_dt_s",
        "receive_dt_s", "callback_execution_s", "all_names", "extra_poses",
        "nokov1_present", "nokov1_x", "nokov1_y", "nokov1_z",
        "nokov1_qx", "nokov1_qy", "nokov1_qz", "nokov1_qw",
        "nokov2_present", "nokov2_x", "nokov2_y", "nokov2_z",
        "nokov2_qx", "nokov2_qy", "nokov2_qz", "nokov2_qw",
        "nokov3_present", "nokov3_x", "nokov3_y", "nokov3_z",
        "nokov3_qx", "nokov3_qy", "nokov3_qz", "nokov3_qw",
    )
    payload_fields = (
        "payload_present", "payload_x", "payload_y", "payload_z",
        "payload_qx", "payload_qy", "payload_qz", "payload_qw",
    )
    assert POSES_FIELDS[:len(legacy_fields)] == legacy_fields
    assert POSES_FIELDS[len(legacy_fields):] == payload_fields


def _synthetic_trial(root):
    rate = 90.0
    time_s = np.arange(0.0, 51.0, 1.0 / rate)
    phases = []
    x = np.zeros_like(time_s)
    z = np.full_like(time_s, 0.05)
    for index, t in enumerate(time_s):
        if t < 4:
            phase = "PRE_TAKEOFF"
        elif t < 7:
            phase = "TAKEOFF"
            z[index] = 0.05 + 0.25 * _smooth7((t - 4) / 3)
        elif t < 17:
            phase = "PRE_HOVER"
            z[index] = 0.30
        elif t < 27:
            phase = "FORWARD_MOTION"
            z[index] = 0.30
            x[index] = 1.5 * _smooth7((t - 17) / 10)
        elif t < 32:
            phase = "GOAL_HOVER"
            z[index] = 0.30
            x[index] = 1.5
        elif t < 42:
            phase = "RETURN_MOTION"
            z[index] = 0.30
            x[index] = 1.5 * (1.0 - _smooth7((t - 32) / 10))
        elif t < 47:
            phase = "FINAL_HOVER"
            z[index] = 0.30
        elif t < 50:
            phase = "LAND"
            z[index] = 0.30 - 0.25 * _smooth7((t - 47) / 3)
        else:
            phase = "FINISHED"
        phases.append(phase)

    offsets = {
        "nokov1": np.array([-0.35, -0.20, 0.0]),
        "nokov2": np.array([0.35, -0.20, 0.0]),
        "nokov3": np.array([0.0, 0.40, 0.0]),
    }
    poses = []
    for index, t in enumerate(time_s):
        row = {
            "ros_time_sec": 1000.0 + t,
            "monotonic_time_sec": 500.0 + t,
            "experiment_id": "synthetic",
            "trial_id": "trial_001",
            "phase": phases[index],
            "header_time_sec": 1000.0 + t,
            "header_frame_id": "world",
            "header_dt_s": 1.0 / rate if index else "",
            "receive_dt_s": 1.0 / rate if index else "",
            "callback_execution_s": 0.00008,
        }
        for vehicle_index, name in enumerate(("nokov1", "nokov2", "nokov3")):
            noise = 0.0005 * np.sin(0.3 * index + vehicle_index)
            position = np.array([x[index], 0.0, z[index]]) + offsets[name]
            position[1] += noise
            row.update({
                f"{name}_present": 1,
                f"{name}_x": position[0], f"{name}_y": position[1],
                f"{name}_z": position[2], f"{name}_qx": 0.0,
                f"{name}_qy": 0.0, f"{name}_qz": 0.0, f"{name}_qw": 1.0,
            })
        poses.append(row)
    _write(root / "poses.csv", poses)

    events = []
    for sequence, (phase, mono, delta) in enumerate((
        ("FORWARD_COMMAND", 517.0, 1.5),
        ("RETURN_COMMAND", 532.0, -1.5),
    ), start=3):
        events.extend([
            {
                "event_type": "COMMAND_CALL_BEGIN", "phase": phase,
                "command_type": "goTo", "command_sequence": sequence,
                "command_call_before_monotonic_sec": mono,
                "command_call_before_ros_sec": mono + 500.0,
                "command_duration_s": 10.0, "target_dx": delta,
                "target_dy": 0.0, "target_dz": 0.0,
            },
            {
                "event_type": "COMMAND_CALL_RETURN", "phase": phase,
                "command_type": "goTo", "command_sequence": sequence,
                "command_call_elapsed_s": 0.002,
            },
        ])
    _write(root / "events.csv", events)

    commands = []
    for phase, start_x, delta in (
        ("FORWARD_COMMAND", 0.0, 1.5),
        ("RETURN_COMMAND", 1.5, -1.5),
    ):
        for logical_id, name in enumerate(("nokov1", "nokov2", "nokov3"), start=1):
            commands.append({
                "phase": phase, "robot_name": name, "logical_id": logical_id,
                "command_type": "goTo", "relative": True, "duration_s": 10.0,
                "start_x": start_x + offsets[name][0], "start_y": offsets[name][1],
                "start_z": 0.30, "target_x": start_x + delta + offsets[name][0],
                "target_y": offsets[name][1], "target_z": 0.30,
                "target_dx": delta, "target_dy": 0.0, "target_dz": 0.0,
                "reference_scope": "endpoints_and_duration_only",
            })
    _write(root / "commands.csv", commands)

    status = []
    for second in range(52):
        for logical_id, name in enumerate(("nokov1", "nokov2", "nokov3"), start=1):
            status.append({
                "monotonic_time_sec": 500.0 + second + 0.01 * logical_id,
                "robot_name": name, "battery_voltage": 4.15 - 0.003 * second - 0.01 * logical_id,
                "message_age_s": 0.004, "rssi": 45 + logical_id,
                "num_rx_broadcast": 90, "num_tx_broadcast": 90,
                "num_rx_unicast": 2, "num_tx_unicast": 2,
                "latency_unicast_ms": 4,
            })
    for index in range(4):
        status.append({
            "monotonic_time_sec": 510.20 + 0.001 * index,
            "robot_name": "nokov1",
            "battery_voltage": 0,
            "pm_state": 0,
            # trial_009 kept a non-zero supervisor bitfield in the otherwise
            # all-zero burst; it must not prevent placeholder detection.
            "supervisor_info": 26,
            "message_age_s": 0.001,
            "rssi": 0,
            "num_rx_broadcast": 0,
            "num_tx_broadcast": 0,
            "num_rx_unicast": 0,
            "num_tx_unicast": 0,
            "latency_unicast_ms": 0,
        })
    status.sort(key=lambda row: float(row["monotonic_time_sec"]))
    _write(root / "status.csv", status)
    _write(root / "queue_stats.csv", [{"drop_count_total": 0}])
    (root / "recorder_summary.json").write_text(
        json.dumps({"drop_count_total": 0}), encoding="utf-8"
    )


def test_synthetic_transport_analysis(tmp_path):
    _synthetic_trial(tmp_path)
    config = HOVER_TESTS.parent / "config" / "baseline_experiment.yaml"
    output = tmp_path / "analysis"
    summary = analyze(tmp_path, config, output)
    assert summary["validity"]["delay_valid_for_actuator_identification"] is False
    assert summary["validity"]["delay_valid_for_cmd_full_state_identification"] is False
    assert 89.9 < summary["time_and_communication"]["poses"]["mean_frequency_hz"] < 90.1
    assert summary["time_and_communication"]["queue_drop_count"] == 0
    assert "outbound" in summary["response_delay"]
    assert "return" in summary["response_delay"]
    expected = {
        "summary.json", "metrics.csv", "anomalies.csv", "filter_parameters.json",
        "command_timeline.png", "position_xyz.png", "velocity.png", "acceleration.png",
        "response_delay.png", "formation_error.png", "pairwise_distance.png",
        "battery_voltage.png", "dt_jitter.png", "outbound_return_overlay.png",
    }
    assert expected.issubset({path.name for path in output.iterdir()})
    assert all((output / name).stat().st_size > 0 for name in expected)

    nokov1_status = summary["time_and_communication"]["status"]["nokov1"]
    assert nokov1_status["raw_sample_count"] == 56
    assert nokov1_status["valid_sample_count"] == 52
    assert nokov1_status["invalid_count"] == 4
    assert "all zero" in nokov1_status["invalid_reason"]
    assert summary["battery"]["nokov1"]["minimum_voltage_v"] > 3.9
    assert summary["time_and_communication"]["status_placeholder_filter"] == {
        "raw_sample_count": 160,
        "valid_sample_count": 156,
        "invalid_count": 4,
        "invalid_reason": (
            "battery_voltage, rssi, all radio counters, and latency_unicast_ms are all zero"
        ),
        "zero_fields": [
            "battery_voltage", "rssi", "num_rx_broadcast", "num_tx_broadcast",
            "num_rx_unicast", "num_tx_unicast", "latency_unicast_ms",
        ],
        "source_csv_modified": False,
    }
    raw_status = _read(tmp_path / "status.csv")
    assert sum(float(row["battery_voltage"]) == 0.0 for row in raw_status) == 4
    placeholder_anomalies = [
        row for row in _read(output / "anomalies.csv")
        if row["category"] == "status_zero_placeholder" and row["entity"] == "nokov1"
    ]
    assert len(placeholder_anomalies) == 1
    assert placeholder_anomalies[0]["value"] == "4"
    assert "preserved" in placeholder_anomalies[0]["description"].lower()


def test_synthetic_one_way_payload_analysis(tmp_path):
    _synthetic_trial(tmp_path)
    poses = _read(tmp_path / "poses.csv")
    for row in poses:
        if row["phase"] in ("RETURN_MOTION", "FINAL_HOVER"):
            row["phase"] = "GOAL_HOVER"
    _write(tmp_path / "poses.csv", poses)
    _write(
        tmp_path / "events.csv",
        [row for row in _read(tmp_path / "events.csv") if row["phase"] != "RETURN_COMMAND"],
    )
    _write(
        tmp_path / "commands.csv",
        [row for row in _read(tmp_path / "commands.csv") if row["phase"] != "RETURN_COMMAND"],
    )

    config = HOVER_TESTS.parent / "config" / "baseline_experiment.yaml"
    output = tmp_path / "analysis_one_way"
    summary = analyze(tmp_path, config, output)
    assert "outbound" in summary["response_delay"]
    assert "return" not in summary["response_delay"]
    assert "outbound_return_overlay_rmse: no return segment" in summary["unavailable"]
    assert (output / "outbound_return_overlay.png").stat().st_size > 0
