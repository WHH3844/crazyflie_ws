import csv
import json
from pathlib import Path

import numpy as np
import pytest

from hover_tests.analysis.analysis_stage2b5_coupled import analyze
from hover_tests.identification.full_state_reference import generate_reference
from hover_tests.identification.stage2b5_coupled_full_state_collect import (
    DEFAULT_CONFIG,
    dry_run,
    load_config,
    profile_config,
)


def _write_csv(path: Path, rows: list[dict]) -> None:
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def test_stage2b5_profile_and_dry_run_are_low_amplitude(tmp_path: Path):
    config = load_config(DEFAULT_CONFIG)
    trajectory = generate_reference(profile_config(config))
    assert trajectory.duration_s == 12.0
    assert trajectory[-1].position == pytest.approx((0.1625, 0.0, 0.0))
    assert max(sample.velocity[0] for sample in trajectory) == 0.05
    output = tmp_path / "C001"
    dry_run(config, output)
    assert (output / "centroid_reference.csv").is_file()
    assert json.loads((output / "dry_run_summary.json").read_text())["sample_count"] == 241


def test_stage2b5_analysis_outputs_coupled_metrics(tmp_path: Path):
    source = tmp_path / "raw"
    source.mkdir()
    poses, commands, statuses = [], [], []
    offsets = {"nokov1": (-0.15, -0.10), "nokov2": (0.15, -0.10), "nokov3": (0.0, 0.16)}
    for index, t in enumerate(np.arange(0.0, 12.02, 0.02)):
        phase = "PROFILE_HOLD_BEFORE" if t < 3.0 else "PROFILE_RAMP_UP" if t < 3.75 else "PROFILE_CONSTANT" if t < 6.25 else "PROFILE_RAMP_DOWN" if t < 7.0 else "PROFILE_HOLD_AFTER"
        x = 0.015 * max(t - 3.1, 0.0)
        row = {"header_time_sec": f"{t:.3f}", "monotonic_time_sec": f"{100.0 + t:.3f}", "phase": phase}
        for name, (dx, dy) in offsets.items():
            row.update({f"{name}_x": x + dx, f"{name}_y": dy, f"{name}_z": 0.80, f"{name}_qx": 0.0, f"{name}_qy": 0.0, f"{name}_qz": 0.0, f"{name}_qw": 1.0})
        row.update({"payload_x": 0.013 * max(t - 3.3, 0.0), "payload_y": 0.0, "payload_z": 0.35, "payload_qx": 0.0, "payload_qy": 0.0, "payload_qz": 0.0, "payload_qw": 1.0})
        poses.append(row)
        if index % 2 == 0:
            velocity = 0.05 if 3.75 <= t < 6.25 else 0.02 if 3.0 <= t < 3.75 or 6.25 <= t < 7.0 else 0.0
            for name in offsets:
                commands.append({"phase": phase, "robot_name": name, "publish_before_monotonic_sec": f"{100.0 + t + 0.0002 * len(commands):.6f}", "velocity_x": velocity})
    for name in offsets:
        statuses.extend([{"robot_name": name, "battery_voltage": 4.05}, {"robot_name": name, "battery_voltage": 3.95}])
    _write_csv(source / "poses.csv", poses)
    _write_csv(source / "full_state_commands.csv", commands)
    _write_csv(source / "status.csv", statuses)
    (source / "recorder_summary.json").write_text(json.dumps({"drop_count_total": 0, "callback_counts": {"poses": len(poses)}}))
    output = tmp_path / "analysis"
    summary = analyze(source, DEFAULT_CONFIG, output)
    assert summary["analysis_kind"] == "stage2b5_coupled_system_validation"
    assert summary["formation"]["minimum_pairwise_distance_m"] > 0.25
    assert summary["response"]["centroid_delay_s"] is not None
    assert (output / "derived_timeseries.csv").is_file()
    assert (output / "payload_attitude.png").is_file()
