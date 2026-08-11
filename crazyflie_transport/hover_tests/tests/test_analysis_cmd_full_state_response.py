import csv
import json
import sys
from pathlib import Path

import numpy as np
import pytest


HOVER_TESTS = Path(__file__).resolve().parents[1]
CRAZYFLIE_TRANSPORT_ROOT = HOVER_TESTS.parent
if str(CRAZYFLIE_TRANSPORT_ROOT) not in sys.path:
    sys.path.insert(0, str(CRAZYFLIE_TRANSPORT_ROOT))

from hover_tests.analysis.analysis_cmd_full_state_response import (
    OUTPUT_PLOTS,
    _analyze_status,
    _load_firmware_contract,
    analyze,
    compare_generated_to_topic,
    estimate_cross_correlation_delay,
    estimate_threshold_delay,
    fit_first_order_model,
    reference_consistency,
)


FIRMWARE_CONTRACT = {
    "release": "2025.09.1",
    "revision": "6532d3876741",
    "supervisor_info": {
        "status_msg_documented_mask": 0x007F,
        "audited_firmware_known_mask": 0x07FF,
        "audited_extension_bits": {
            "crashed": 0x0080,
            "high_level_active": 0x0100,
            "trajectory_finished": 0x0200,
            "high_level_disabled": 0x0400,
        },
    },
}


def _write_csv(path, rows, fieldnames=None):
    if fieldnames is None:
        fieldnames = list(dict.fromkeys(key for row in rows for key in row))
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def _profile(time_s):
    velocity = np.zeros_like(time_s)
    acceleration = np.zeros_like(time_s)
    phases = np.full(time_s.shape, "PROFILE_HOLD_BEFORE", dtype=object)
    ramp_up = (time_s >= 3.0) & (time_s < 3.5)
    constant = (time_s >= 3.5) & (time_s < 5.5)
    ramp_down = (time_s >= 5.5) & (time_s < 6.0)
    after = time_s >= 6.0
    velocity[ramp_up] = 0.05 * (time_s[ramp_up] - 3.0) / 0.5
    acceleration[ramp_up] = 0.1
    velocity[constant] = 0.05
    velocity[ramp_down] = 0.05 * (1.0 - (time_s[ramp_down] - 5.5) / 0.5)
    acceleration[ramp_down] = -0.1
    phases[ramp_up] = "PROFILE_RAMP_UP"
    phases[constant] = "PROFILE_CONSTANT"
    phases[ramp_down] = "PROFILE_RAMP_DOWN"
    phases[after] = "PROFILE_HOLD_AFTER"
    return velocity, acceleration, phases


def _integrate(time_s, values, initial=0.0):
    result = np.full_like(values, float(initial))
    result[1:] += np.cumsum(0.5 * (values[1:] + values[:-1]) * np.diff(time_s))
    return result


def _simulate(time_s, reference_time, reference_velocity, delay=0.08, gain=0.92, tau=0.14, bias=0.001):
    delayed = np.interp(
        time_s - delay, reference_time, reference_velocity,
        left=reference_velocity[0], right=reference_velocity[-1],
    )
    velocity = np.zeros_like(time_s)
    for index in range(1, len(time_s)):
        dt = time_s[index] - time_s[index - 1]
        equilibrium = gain * delayed[index - 1] + bias * tau
        velocity[index] = equilibrium + (velocity[index - 1] - equilibrium) * np.exp(-dt / tau)
    return velocity


def _synthetic_stage2b(root):
    command_local = np.arange(0.0, 9.0 + 1.0e-9, 0.02)
    velocity_ref, acceleration_ref, phases = _profile(command_local)
    position_ref = _integrate(command_local, velocity_ref, initial=0.4)
    base_time = 2000.0
    commands = []
    topics = []
    for index, local_time in enumerate(command_local):
        row = {
            "experiment_id": "synthetic", "trial_id": "B001", "robot_name": "nokov1",
            "logical_id": 1, "uri": "radio://synthetic", "profile_id": "x_005",
            "segment_id": phases[index], "stream_sequence": index, "phase": phases[index],
            "generation_ros_sec": 10000.0 + local_time,
            "generation_monotonic_sec": base_time + local_time - 0.0002,
            "publish_before_ros_sec": 10000.0 + local_time + 0.0001,
            "publish_before_monotonic_sec": base_time + local_time,
            "publish_return_ros_sec": 10000.0 + local_time + 0.00015,
            "publish_return_monotonic_sec": base_time + local_time + 0.00005,
            "publish_call_elapsed_s": 0.00005,
            "header_stamp_sec": 10000.0 + local_time, "frame_id": "world",
            "position_x": position_ref[index], "position_y": -0.2, "position_z": 0.8,
            "orientation_qx": 0.0, "orientation_qy": 0.0,
            "orientation_qz": 0.0, "orientation_qw": 1.0,
            "velocity_x": velocity_ref[index], "velocity_y": 0.0, "velocity_z": 0.0,
            "angular_velocity_x": 0.0, "angular_velocity_y": 0.0, "angular_velocity_z": 0.0,
            "acceleration_x": acceleration_ref[index], "acceleration_y": 0.0, "acceleration_z": 0.0,
            "reference_dt_s": 0.02, "stream_target_hz": 50.0,
            "stream_actual_dt_s": 0.02, "stream_jitter_s": 0.0,
        }
        commands.append(row)
        topics.append({
            key: value for key, value in row.items()
            if key in {
                "experiment_id", "trial_id", "robot_name", "logical_id", "uri", "phase",
                "header_stamp_sec", "frame_id", "position_x", "position_y", "position_z",
                "orientation_qx", "orientation_qy", "orientation_qz", "orientation_qw",
                "velocity_x", "velocity_y", "velocity_z", "angular_velocity_x",
                "angular_velocity_y", "angular_velocity_z", "acceleration_x",
                "acceleration_y", "acceleration_z",
            }
        } | {
            "topic": "/nokov1/cmd_full_state",
            "receive_ros_sec": 10000.0 + local_time + 0.0005,
            "receive_monotonic_sec": base_time + local_time + 0.0004,
        })
    _write_csv(root / "full_state_commands.csv", commands)
    _write_csv(root / "cmd_full_state_topic.csv", topics)

    mocap_local = np.arange(0.0, 9.0 + 1.0e-9, 0.01)
    actual_velocity = _simulate(mocap_local, command_local, velocity_ref)
    actual_position = _integrate(mocap_local, actual_velocity, initial=0.4)
    poses = []
    for index, local_time in enumerate(mocap_local):
        poses.append({
            "ros_time_sec": 10000.0 + local_time + 0.0007,
            "monotonic_time_sec": base_time + local_time,
            "experiment_id": "synthetic", "trial_id": "B001", "phase": "FULLSTATE_STREAM",
            "header_time_sec": 10000.0 + local_time, "header_frame_id": "world",
            "nokov1_present": 1, "nokov1_x": actual_position[index],
            "nokov1_y": -0.2, "nokov1_z": 0.8,
            "nokov1_qx": 0.0, "nokov1_qy": 0.0,
            "nokov1_qz": 0.0, "nokov1_qw": 1.0,
        })
    _write_csv(root / "poses.csv", poses)

    status = []
    for second in range(10):
        status.append({
            "monotonic_time_sec": base_time + second, "robot_name": "nokov1",
            "battery_voltage": 4.15 - 0.01 * second, "pm_state": 0,
            "supervisor_info": 513, "rssi": 45, "num_rx_broadcast": 100 + second,
            "num_tx_broadcast": 100 + second, "num_rx_unicast": 20,
            "num_tx_unicast": 20, "latency_unicast_ms": 7,
        })
    for offset in (0.10, 0.11, 0.12):
        status.append({
            "monotonic_time_sec": base_time + offset, "robot_name": "nokov1",
            # supervisor_info may remain non-zero in the known Stage 2A placeholder burst;
            # it is deliberately not part of the configured placeholder signature.
            "battery_voltage": 0, "pm_state": 0, "supervisor_info": 26,
            "rssi": 0, "num_rx_broadcast": 0, "num_tx_broadcast": 0,
            "num_rx_unicast": 0, "num_tx_unicast": 0, "latency_unicast_ms": 0,
        })
    # A partial all-zero-looking row is missing latency_unicast_ms.  Missing
    # telemetry must not be imputed to zero or discarded as a placeholder.
    status.append({
        "monotonic_time_sec": base_time + 0.13, "robot_name": "nokov1",
        "battery_voltage": 0, "pm_state": 0, "supervisor_info": 26,
        "rssi": 0, "num_rx_broadcast": 0, "num_tx_broadcast": 0,
        "num_rx_unicast": 0, "num_tx_unicast": 0,
    })
    _write_csv(root / "status.csv", status)
    config = {
        "vehicle": {"default_robot": "nokov1"},
        "stream": {"identification_single_hz": 50.0},
        "profile": {"axis": "x", "target_velocity_mps": 0.05},
        "firmware_contract": FIRMWARE_CONTRACT,
        "analysis": {
            "savgol_window_length": 11, "savgol_polyorder": 3,
            "candidate_delay_max_s": 0.20, "candidate_delay_step_s": 0.01,
            "minimum_model_samples": 30, "train_fraction": 0.70,
        },
    }
    (root / "cmd_full_state_identification.yaml").write_text(
        json.dumps(config), encoding="utf-8"
    )
    return root / "cmd_full_state_identification.yaml"


def test_cross_correlation_and_first_order_delay_recovery():
    reference_time = np.arange(0.0, 9.0, 0.02)
    reference_velocity, _, _ = _profile(reference_time)
    actual_time = np.arange(0.0, 9.0, 0.01)
    actual_velocity = _simulate(actual_time, reference_time, reference_velocity)
    correlation = estimate_cross_correlation_delay(
        reference_time, reference_velocity, actual_time, actual_velocity, 0.30, 0.01
    )
    assert correlation["available"]
    # Cross-correlation includes the first-order phase lag in addition to pure delay.
    assert 0.08 <= correlation["delay_s"] <= 0.30

    fit = fit_first_order_model(
        actual_time, actual_velocity, reference_time, reference_velocity,
        np.arange(0.0, 0.201, 0.01), train_fraction=0.70,
    )
    assert fit["available"]
    assert abs(fit["delay_s"] - 0.08) <= 0.03
    assert abs(fit["gain"] - 0.92) < 0.12
    assert abs(fit["tau_s"] - 0.14) < 0.08


def _full_state_row(**overrides):
    row = {
        "robot_name": "nokov1", "stream_sequence": 1, "header_stamp_sec": 10.0,
        "frame_id": "world", "position_x": 0.0, "position_y": 0.0, "position_z": 0.8,
        "orientation_qx": 0.0, "orientation_qy": 0.0,
        "orientation_qz": 0.0, "orientation_qw": 1.0,
        "velocity_x": 0.0, "velocity_y": 0.0, "velocity_z": 0.0,
        "angular_velocity_x": 0.0, "angular_velocity_y": 0.0, "angular_velocity_z": 0.0,
        "acceleration_x": 0.0, "acceleration_y": 0.0, "acceleration_z": 0.0,
    }
    row.update(overrides)
    return row


def test_generated_topic_missing_fields_are_not_silently_equal():
    generated = _full_state_row()
    topic = _full_state_row()
    topic.pop("velocity_x")
    comparison = compare_generated_to_topic([generated], [topic], "nokov1")
    assert comparison["available"]
    assert comparison["mismatch_count"] == 1
    assert comparison["missing_topic_field_counts"] == {"velocity_x": 1}

    generated.pop("velocity_x")
    comparison = compare_generated_to_topic([generated], [topic], "nokov1")
    assert not comparison["available"]
    assert comparison["schema_error"]
    assert comparison["missing_both_field_counts"] == {"velocity_x": 1}


def test_threshold_delay_is_directional_for_positive_and_negative_commands():
    time_s = np.arange(0.0, 2.0, 0.1)
    phases = np.array(["PROFILE_HOLD_BEFORE"] * 5 + ["PROFILE_RAMP_UP"] * 15)
    acceleration = np.zeros_like(time_s)
    acceleration[5] = 0.5

    positive_reference = np.zeros_like(time_s)
    positive_reference[5:] = 0.05
    opposite_actual = np.zeros_like(time_s)
    opposite_actual[7:] = -0.02
    result = estimate_threshold_delay(
        time_s, positive_reference, acceleration, time_s, opposite_actual,
        command_phase=phases, response_consecutive_frames=2,
    )
    assert not result["available"]

    negative_reference = -positive_reference
    negative_acceleration = -acceleration
    negative_actual = np.zeros_like(time_s)
    negative_actual[7:] = -0.02
    result = estimate_threshold_delay(
        time_s, negative_reference, negative_acceleration, time_s, negative_actual,
        command_phase=phases, response_consecutive_frames=2,
    )
    assert result["available"]
    assert result["command_direction"] == -1.0
    assert 0.19 < result["delay_s"] < 0.21


def test_reference_consistency_has_a_validity_gate():
    time_s = np.arange(0.0, 1.0, 0.02)
    position = np.zeros((len(time_s), 3))
    velocity = np.zeros_like(position)
    acceleration = np.zeros_like(position)
    velocity[:, 0] = 0.05
    result = reference_consistency(time_s, position, velocity, acceleration)
    assert result["available"]
    assert not result["passed"]
    assert result["max_abs_dp_dt_minus_v_mps"] > result["position_velocity_tolerance_mps"]


def test_reference_consistency_skips_reanchor_segment_boundary():
    time_s = np.arange(0.0, 2.0, 0.1)
    position = np.zeros((len(time_s), 3))
    velocity = np.zeros_like(position)
    acceleration = np.zeros_like(position)
    # The reference is stationary in each segment, but the new anchor is 1 m
    # away.  A cross-segment gradient would invent a velocity impulse.
    position[10:, 0] = 1.0
    segments = np.array(["warmup"] * 10 + ["B002_x_pos_010"] * 10)
    unsegmented = reference_consistency(time_s, position, velocity, acceleration)
    segmented = reference_consistency(time_s, position, velocity, acceleration, segments=segments)
    assert not unsegmented["passed"]
    assert segmented["passed"]
    assert segmented["segment_count"] == 2
    assert segmented["skipped_cross_segment_interval_count"] == 1


def test_threshold_delay_rejects_causal_preexcitation():
    time_s = np.arange(0.0, 2.0, 0.1)
    phases = np.array(["PROFILE_HOLD_BEFORE"] * 5 + ["PROFILE_RAMP_UP"] * 15)
    reference = np.zeros_like(time_s)
    reference[5:] = 0.05
    acceleration = np.zeros_like(time_s)
    acceleration[5] = 0.5
    # The aircraft is already moving in the commanded direction before the
    # command onset, so it cannot yield a threshold delay measurement.
    actual = np.full_like(time_s, 0.02)
    result = estimate_threshold_delay(
        time_s, reference, acceleration, time_s, actual,
        command_phase=phases, response_consecutive_frames=3,
    )
    assert not result["available"]
    assert result["invalid_code"] == "INVALID_PREEXCITED"


def test_supervisor_info_uses_audited_firmware_mask_and_preserves_unknown_bits():
    contract = _load_firmware_contract({"firmware_contract": FIRMWARE_CONTRACT})
    rows = [
        {
            "monotonic_time_sec": float(index),
            "robot_name": "nokov1",
            "battery_voltage": 4.1,
            "supervisor_info": raw_value,
        }
        for index, raw_value in enumerate((513, 522, 538, 794, 0x0800))
    ]
    anomalies = []
    status, _ = _analyze_status(
        rows, anomalies, [], supervisor_contract=contract
    )
    supervisor = status["per_robot"]["nokov1"]["supervisor_info_contract"]

    assert supervisor["documented_mask_hex"] == "0x007f"
    assert supervisor["audited_firmware_known_mask_hex"] == "0x07ff"
    assert supervisor["documented_vs_firmware_extension_mask_hex"] == "0x0780"
    assert supervisor["audited_extension_bits_hex"] == {
        "crashed": "0x0080",
        "high_level_active": "0x0100",
        "trajectory_finished": "0x0200",
        "high_level_disabled": "0x0400",
    }
    assert supervisor["documented_vs_firmware_extension_sample_count"] == 4
    assert supervisor["documented_vs_firmware_extension_masks"] == {
        "0x0200": 3,
        "0x0300": 1,
    }
    assert supervisor["unknown_bit_sample_count"] == 1
    assert supervisor["unknown_masks"] == {"0x0800": 1}
    unknown_anomalies = [
        anomaly for anomaly in anomalies
        if anomaly["category"] == "supervisor_info_unknown_bits"
    ]
    assert len(unknown_anomalies) == 1
    assert "0x07ff" in unknown_anomalies[0]["description"]
    assert "0x0800" in unknown_anomalies[0]["description"]


def test_supervisor_firmware_contract_rejects_unreviewed_mask_extension():
    invalid = json.loads(json.dumps(FIRMWARE_CONTRACT))
    invalid["supervisor_info"]["audited_firmware_known_mask"] = 0x0FFF
    with pytest.raises(ValueError, match="known mask must be 0x07ff"):
        _load_firmware_contract({"firmware_contract": invalid})


@pytest.mark.parametrize(
    "field,value,match",
    [
        ("release", "2099.99.9", "audited release 2025.09.1"),
        ("revision", "000000000000", "audited revision 6532d3876741"),
    ],
)
def test_supervisor_contract_rejects_non_audited_firmware_identity(
    field, value, match
):
    invalid = json.loads(json.dumps(FIRMWARE_CONTRACT))
    invalid[field] = value
    with pytest.raises(ValueError, match=match):
        _load_firmware_contract({"firmware_contract": invalid})


def test_complete_csv_analysis_and_outputs(tmp_path):
    config = _synthetic_stage2b(tmp_path)
    output = tmp_path / "analysis"
    summary = analyze(tmp_path, config, output)

    assert summary["full_state_stream_timing"]["available"]
    assert 49.9 < summary["full_state_stream_timing"]["mean_frequency_hz"] < 50.1
    assert summary["mocap_timing"]["available"]
    assert 99.9 < summary["mocap_timing"]["mean_frequency_hz"] < 100.1
    assert summary["generated_vs_topic"]["mismatch_count"] == 0
    assert summary["delays"]["threshold"]["available"]
    assert summary["delays"]["model_selected"]["available"]
    assert summary["models"]["delayed_first_order_velocity_response"]["available"]
    assert summary["models"]["equivalent_empirical_outer_loop_response_model"]["available"]
    assert summary["reference_consistency"]["passed"]
    assert summary["validity"]["delay_valid_for_cmd_full_state_empirical_identification"]
    assert summary["status"]["discarded_zero_placeholder_count"] == 3
    assert summary["status"]["per_robot"]["nokov1"]["valid_sample_count"] == 11
    assert summary["status"]["per_robot"]["nokov1"]["battery"]["minimum_voltage_v"] > 4.0
    supervisor = summary["status"]["per_robot"]["nokov1"]["supervisor_info_contract"]
    assert supervisor["documented_mask_hex"] == "0x007f"
    assert supervisor["audited_firmware_known_mask_hex"] == "0x07ff"
    assert supervisor["documented_vs_firmware_extension_mask_hex"] == "0x0780"
    assert supervisor["documented_vs_firmware_extension_sample_count"] == 10
    assert supervisor["documented_vs_firmware_extension_masks"] == {"0x0200": 10}
    assert supervisor["unknown_bit_sample_count"] == 0
    assert supervisor["unknown_masks"] == {}

    expected = {
        "summary.json", "metrics.csv", "anomalies.csv", "model_parameters.csv",
        "model_validation.csv", "filter_parameters.json", *OUTPUT_PLOTS,
    }
    assert expected.issubset({path.name for path in output.iterdir()})
    assert all((output / name).stat().st_size > 0 for name in expected)
    anomalies = (output / "anomalies.csv").read_text(encoding="utf-8")
    assert "status_zero_placeholder" in anomalies
    assert "supervisor_info_unknown_bits" not in anomalies
    parameters = (output / "model_parameters.csv").read_text(encoding="utf-8")
    assert "equivalent empirical outer-loop response model" in parameters
    with (output / "model_parameters.csv").open(newline="", encoding="utf-8") as stream:
        parameter_rows = list(csv.DictReader(stream))
    first_order = next(
        row for row in parameter_rows if row["model_name"] == "delayed_first_order_velocity_response"
    )
    assert first_order["K"] != ""
    assert first_order["b"] != ""
    assert first_order["bias"] != ""
    empirical_rows = [
        row for row in parameter_rows
        if row["model_name"] == "equivalent empirical outer-loop response model"
    ]
    assert {row["axis"] for row in empirical_rows} == {"x", "y", "z"}
    assert next(row for row in empirical_rows if row["axis"] == "x")["available"] == "True"
    assert next(row for row in empirical_rows if row["axis"] == "y")["available"] == "False"


def test_models_exclude_warmup_and_recovery_command_segments(tmp_path):
    config = _synthetic_stage2b(tmp_path)
    with (tmp_path / "full_state_commands.csv").open(newline="", encoding="utf-8") as stream:
        commands = list(csv.DictReader(stream))
    last = dict(commands[-1])
    # These samples are valid FullState traffic but are intentionally outside
    # PROFILE_HOLD_BEFORE -> PROFILE_HOLD_AFTER.
    for offset in range(1, 4):
        row = dict(last)
        row.update({
            "profile_id": "LOW_LEVEL_DESCENT_TO_LAND_HEIGHT",
            "segment_id": "descent",
            "phase": "LOW_LEVEL_DESCENT",
            "stream_sequence": str(1_000_000 + offset),
            "publish_before_monotonic_sec": str(2009.0 + 0.02 * offset),
            "publish_before_ros_sec": str(10009.0 + 0.02 * offset),
            "header_stamp_sec": str(10009.0 + 0.02 * offset),
            "position_z": str(0.8 - 0.01 * offset),
        })
        commands.append(row)
    _write_csv(tmp_path / "full_state_commands.csv", commands)
    summary = analyze(tmp_path, config, tmp_path / "analysis")
    assert summary["analysis_window"]["command_sample_count"] == 451
    assert summary["full_state_stream_timing"]["sample_count"] == 454
    assert summary["models"]["delayed_first_order_velocity_response"]["available"]


def test_missing_fullstate_is_explicitly_unavailable(tmp_path):
    config = {
        "vehicle": {"default_robot": "nokov1"},
        "profile": {"axis": "x"},
        "firmware_contract": FIRMWARE_CONTRACT,
        "analysis": {},
    }
    config_path = tmp_path / "cmd_full_state_identification.yaml"
    config_path.write_text(json.dumps(config), encoding="utf-8")
    output = tmp_path / "analysis"
    summary = analyze(tmp_path, config_path, output)

    assert not summary["validity"]["delay_valid_for_cmd_full_state_empirical_identification"]
    assert not summary["delays"]["threshold"]["available"]
    assert not summary["models"]["delayed_first_order_velocity_response"]["available"]
    assert summary["unavailable"]
    assert all((output / name).stat().st_size > 0 for name in OUTPUT_PLOTS)


def test_metadata_selected_robot_overrides_yaml_default(tmp_path):
    rows = []
    for sequence in range(3):
        rows.append(_full_state_row(
            robot_name="nokov2", stream_sequence=sequence,
            header_stamp_sec=10.0 + 0.02 * sequence,
            publish_before_monotonic_sec=20.0 + 0.02 * sequence,
            stream_target_hz=50.0,
        ))
    _write_csv(tmp_path / "full_state_commands.csv", rows)
    (tmp_path / "metadata.json").write_text(
        json.dumps({"selected_robot": "nokov2"}), encoding="utf-8"
    )
    config_path = tmp_path / "cmd_full_state_identification.yaml"
    config_path.write_text(json.dumps({
        "vehicle": {"default_robot": "nokov1"},
        "profile": {"axis": "x"},
        "firmware_contract": FIRMWARE_CONTRACT,
        "analysis": {},
    }), encoding="utf-8")
    summary = analyze(tmp_path, config_path, tmp_path / "analysis")
    assert summary["robot_name"] == "nokov2"
    assert summary["robot_selection"]["source"] == "metadata.selected_robot"
    assert summary["robot_selection"]["consistent"]
    assert summary["full_state_stream_timing"]["available"]
