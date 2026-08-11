#!/usr/bin/env python3
"""Build a self-contained Stage 2B S0 calibration package from recorded trials.

The package is intentionally conservative: B002 was measured on nokov1 only.
It is exposed as a shared proxy for nokov1/2/3 by the user's calibration
assumption, never represented as three independent identification flights.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import shutil
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import yaml


ROOT = Path(__file__).resolve().parents[2]
PROJECT_ROOT = ROOT.parent
SINGLE_SOURCE = ROOT / "hover_tests/experiment_data/cmd_full_state_identification/stage2b_b002/B002_20260809_195601"
COUPLED_SOURCE = ROOT / "hover_tests/experiment_data/stage2b5_coupled_validation/stage2b5_coupled/C001_20260809_201711"
DEFAULT_OUTPUT = ROOT / "hover_tests/experiment_data/stage2b_s0_calibration"
ROBOTS = ("nokov1", "nokov2", "nokov3")


def read_json(path: Path) -> dict[str, Any]:
    value = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(value, dict):
        raise ValueError(f"expected JSON object: {path}")
    return value


def copy_raw(source: Path, target: Path, excluded: set[str]) -> None:
    target.mkdir(parents=True, exist_ok=False)
    for path in source.iterdir():
        if path.name in excluded:
            continue
        if path.is_file():
            shutil.copy2(path, target / path.name)


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def inventory(root: Path) -> list[dict[str, Any]]:
    return [
        {"path": str(path.relative_to(root)), "bytes": path.stat().st_size, "sha256": sha256(path)}
        for path in sorted(root.rglob("*"))
        if path.is_file() and path.name != "manifest.json"
    ]


def read_model_row(path: Path) -> dict[str, str]:
    with path.open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    for row in rows:
        if row.get("model_name") == "delayed_first_order_velocity_response" and row.get("available") == "True":
            return row
    raise ValueError(f"no available delayed-first-order model in {path}")


def copy_file(source: Path, target: Path) -> None:
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(source, target)


def write_text(path: Path, text: str) -> None:
    path.write_text(text, encoding="utf-8")


def build(output: Path) -> None:
    if output.exists():
        raise FileExistsError(f"refusing to overwrite existing package: {output}")
    if not SINGLE_SOURCE.is_dir() or not COUPLED_SOURCE.is_dir():
        raise FileNotFoundError("the selected B002 or C001 source trial is missing")

    single_metadata = read_json(SINGLE_SOURCE / "metadata.json")
    coupled_metadata = read_json(COUPLED_SOURCE / "metadata.json")
    coupled_summary = read_json(COUPLED_SOURCE / "coupled_analysis/summary.json")
    model = read_model_row(SINGLE_SOURCE / "analysis/model_parameters.csv")

    output.mkdir(parents=True)
    canonical_single = output / "single_vehicle/nokov1/x_pos_010"
    copy_raw(SINGLE_SOURCE, canonical_single / "raw", {"analysis", "b001_cmd_full_state.yaml"})
    shutil.copytree(SINGLE_SOURCE / "analysis", canonical_single / "analysis")
    copy_file(SINGLE_SOURCE / "b001_cmd_full_state.yaml", canonical_single / "b001_cmd_full_state.yaml")

    reference = {
        "kind": "shared_single_vehicle_proxy",
        "source_dataset": "../../nokov1/x_pos_010",
        "source_trial_directory": str(SINGLE_SOURCE),
        "source_measured_robot": "nokov1",
        "assignment": "Use the same B002 +X 0.10 m/s empirical parameters as a provisional proxy for this vehicle.",
        "independent_measurement": False,
        "warning": "This is not an independent nokov2/nokov3 identification run.",
    }
    for robot in ROBOTS[1:]:
        directory = output / f"single_vehicle/{robot}/x_pos_010"
        directory.mkdir(parents=True)
        write_text(directory / "dataset_reference.json", json.dumps(reference, ensure_ascii=False, indent=2) + "\n")

    coupled = output / "coupled_payload/C001"
    copy_raw(COUPLED_SOURCE, coupled / "raw", {"coupled_analysis", "stage2b5_coupled_full_state.yaml"})
    shutil.copytree(COUPLED_SOURCE / "coupled_analysis", coupled / "analysis")
    copy_file(COUPLED_SOURCE / "stage2b5_coupled_full_state.yaml", coupled / "stage2b5_coupled_full_state.yaml")

    summaries = output / "summaries"
    summaries.mkdir()
    single_fields = (
        "robot", "axis", "direction", "target_velocity_mps", "parameter_role", "K", "tau_s", "delay_s", "b_mps2",
        "train_rmse", "validation_rmse", "r2", "source_trial", "source_measured_robot", "independent_measurement",
    )
    with (summaries / "single_vehicle_summary.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=single_fields)
        writer.writeheader()
        for robot in ROBOTS:
            writer.writerow({
                "robot": robot, "axis": model["axis"], "direction": "positive", "target_velocity_mps": "0.10",
                "parameter_role": "measured" if robot == "nokov1" else "shared_proxy",
                "K": model["K"], "tau_s": model["tau_s"], "delay_s": model["delay_s"], "b_mps2": model["b"],
                "train_rmse": model["train_rmse"], "validation_rmse": model["validation_rmse"], "r2": model["r2"],
                "source_trial": "B002_20260809_195601", "source_measured_robot": "nokov1",
                "independent_measurement": str(robot == "nokov1").lower(),
            })

    coupled_fields = ("trial", "profile", "sample_count", "profile_duration_s", "centroid_speed_max_mps", "payload_speed_max_mps", "payload_max_swing_deg", "formation_rms_m", "formation_max_m", "minimum_pairwise_distance_m", "command_skew_p95_s", "recording_drop_count", "delay_interpretation")
    with (summaries / "coupled_validation_summary.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=coupled_fields)
        writer.writeheader()
        writer.writerow({
            "trial": "C001_20260809_201711", "profile": "world X, +0.05 m/s, 20 Hz",
            "sample_count": coupled_summary["sample_count"], "profile_duration_s": coupled_summary["profile_duration_s"],
            "centroid_speed_max_mps": coupled_summary["centroid"]["speed_max_m_s"], "payload_speed_max_mps": coupled_summary["payload"]["speed_max_m_s"],
            "payload_max_swing_deg": coupled_summary["payload"]["max_swing_angle_deg"],
            "formation_rms_m": coupled_summary["formation"]["shape_error_rms_m"], "formation_max_m": coupled_summary["formation"]["shape_error_max_m"],
            "minimum_pairwise_distance_m": coupled_summary["formation"]["minimum_pairwise_distance_m"],
            "command_skew_p95_s": coupled_summary["response"]["full_state_command_skew_p95_s"],
            "recording_drop_count": coupled_summary["recording"]["drop_count_total"],
            "delay_interpretation": "invalid_preexcited: payload and centroid moved before command onset",
        })

    calibration = {
        "schema_version": "1.0", "dataset_id": "stage2b_s0_calibration", "stage": "Stage 2B S0",
        "single_vehicle_assumption": "B002 measured nokov1 only; its +X 0.10 m/s empirical model is provisionally shared with nokov2 and nokov3.",
        "source_trial": "B002_20260809_195601", "source_measured_robot": "nokov1",
        "model": {"axis": "x", "target_velocity_mps": 0.10, "K": float(model["K"]), "tau_s": float(model["tau_s"]), "delay_s": float(model["delay_s"]), "b_mps2": float(model["b"]), "r2": float(model["r2"])},
        "vehicles": {robot: {"parameter_role": "measured" if robot == "nokov1" else "shared_proxy", "independent_measurement": robot == "nokov1"} for robot in ROBOTS},
        "coupled_validation": {"trial": "C001_20260809_201711", "use": "coupled-system validation only; do not refit per-UAV K/tau/d", "delay_metrics": "invalid_preexcited"},
    }
    write_text(summaries / "stage2b_calibration.yaml", yaml.safe_dump(calibration, allow_unicode=True, sort_keys=False))

    provenance = output / "provenance"
    provenance.mkdir()
    copy_file(PROJECT_ROOT / "crazyflie/config/crazyflies.yaml", provenance / "crazyflies.yaml")
    copy_file(ROOT / "docs/stage2b_full_state_interface_audit.md", provenance / "interface_audit.md")
    write_text(provenance / "git_commit.txt", f"recorded_trial_commit={single_metadata['git_commit']}\npackage_workspace_commit={single_metadata['git_commit']}\n")
    write_text(provenance / "experiment_notes.md", """# Stage 2B S0 data notes

## Included evidence

- **Single vehicle:** `B002_20260809_195601`, measured on `nokov1`; its stored profile ID is `B004_x_pos_010` (+X, 0.10 m/s). The directory name is retained because it is the immutable recorder trial ID.
- **Coupled payload:** `C001_20260809_201711`, three vehicles plus the NOKOV rigid body `payload`, world +X, 0.05 m/s, 20 Hz.

## Interpretation limits

The B002 empirical model is directly measured only for nokov1. This package assigns it to nokov2 and nokov3 as an explicit provisional shared proxy, not as fabricated independent evidence. No negative-X single-vehicle trial is included because none was selected as a source.

C001 is a coupled UAV+rope+payload validation dataset. Its payload and centroid were already moving before the command onset; response-delay values are therefore marked `invalid_preexcited`. Use C001 for trajectory, load motion, formation deformation, spacing, timing, and repeatability comparisons—not to refit individual UAV K/tau/d values.
""")

    write_text(output / "README.md", """# Stage 2B S0 calibration package

This package contains the selected empirical inputs for the next simulation and reinforcement-learning stages.

## Included trials

| Scope | Dataset | Use |
|---|---|---|
| Single vehicle | `B002_20260809_195601` | +X 0.10 m/s empirical outer-loop proxy, directly measured on nokov1 and provisionally shared with nokov2/nokov3. |
| Coupled payload | `C001_20260809_201711` | Three-UAV suspended-payload coupled validation at +X 0.05 m/s and 20 Hz. |

`single_vehicle/nokov1/x_pos_010` contains the actual B002 raw data and analysis. The corresponding nokov2/nokov3 directories contain explicit references to that same source; they are not copied or counted as independent flights. No `x_neg_010` directory is supplied because no selected negative-direction source exists.

For coupled validation, use `coupled_payload/C001/analysis/derived_timeseries.csv` with its summary and plots. Treat C001 delay metrics as invalid because motion exists before the command onset.
""")

    manifest = {
        "schema_version": "1.0", "dataset_id": "stage2b_s0_calibration",
        "created_at_utc": datetime.now(timezone.utc).isoformat(),
        "sources": {
            "single_vehicle": {"directory": str(SINGLE_SOURCE), "trial": "B002_20260809_195601", "measured_robot": "nokov1", "profile_id": "B004_x_pos_010"},
            "coupled_payload": {"directory": str(COUPLED_SOURCE), "trial": "C001_20260809_201711", "payload_rigid_body": "payload"},
        },
        "important_limitations": [
            "B002 is one measured nokov1 trial; nokov2/nokov3 use a declared shared proxy.",
            "No negative-X single-vehicle source is included.",
            "C001 delay metrics are invalid_preexcited; C001 is not used to refit per-UAV K/tau/d.",
        ],
        "files": inventory(output),
    }
    write_text(output / "manifest.json", json.dumps(manifest, ensure_ascii=False, indent=2) + "\n")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUTPUT)
    args = parser.parse_args()
    build(args.output_dir.expanduser().resolve())
    print(f"Stage 2B S0 calibration package written to {args.output_dir}")


if __name__ == "__main__":
    main()
