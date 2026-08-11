#!/usr/bin/env python3
"""Start one transport-calibration rosbag and snapshot experiment metadata."""

from __future__ import annotations

import argparse
import json
import shutil
import signal
import subprocess
import sys
from datetime import datetime
from pathlib import Path

CRAZYFLIE_TRANSPORT_ROOT = Path(__file__).resolve().parents[2]
if str(CRAZYFLIE_TRANSPORT_ROOT) not in sys.path:
    sys.path.insert(0, str(CRAZYFLIE_TRANSPORT_ROOT))

from hover_tests.recording.transport_experiment_recorder import (
    RECORDER_VERSION,
    default_config_path,
    load_experiment_config,
)


PROGRAM_DIR = Path(__file__).resolve().parent
HOVER_TESTS_DIR = PROGRAM_DIR.parent
PACKAGE_DIR = HOVER_TESTS_DIR.parent
REPO_ROOT = PACKAGE_DIR.parent


def _parse_args():
    parser = argparse.ArgumentParser(
        description="Record one baseline/payload transport trial and copy all calibration metadata."
    )
    parser.add_argument("--config", type=Path, default=default_config_path())
    parser.add_argument("--experiment-id", required=True)
    parser.add_argument("--trial-id", required=True)
    parser.add_argument(
        "--experiment-kind",
        choices=("unloaded_forward_return", "suspended_payload_one_way"),
        required=True,
    )
    parser.add_argument("--notes", default="")
    parser.add_argument("--output-root", type=Path, default=None)
    parser.add_argument("--dry-run", action="store_true", help="Create metadata but do not start rosbag.")
    return parser.parse_args()


def _git_snapshot() -> tuple[str, str]:
    try:
        commit = subprocess.check_output(
            ["git", "-C", str(REPO_ROOT), "rev-parse", "HEAD"], text=True
        ).strip()
        status = subprocess.check_output(
            ["git", "-C", str(REPO_ROOT), "status", "--short"], text=True
        )
        return commit, status
    except (OSError, subprocess.CalledProcessError):
        return "unknown", "unavailable"


def main() -> None:
    args = _parse_args()
    config_path = args.config.expanduser().resolve()
    config = load_experiment_config(config_path)
    if args.output_root is None:
        output_root = (
            HOVER_TESTS_DIR
            / "experiment_data"
            / "transport_calibration_bags"
        )
    else:
        output_root = args.output_root.expanduser().resolve()
    trial_root = output_root / args.experiment_id / args.trial_id
    trial_root.mkdir(parents=True, exist_ok=False)
    bag_output = trial_root / "rosbag2"

    shutil.copy2(config_path, trial_root / "baseline_experiment.yaml")
    crazyflies_path = REPO_ROOT / "crazyflie" / "config" / "crazyflies.yaml"
    if crazyflies_path.exists():
        shutil.copy2(crazyflies_path, trial_root / "crazyflies.yaml")

    program_paths = [
        PROGRAM_DIR / "transport_experiment_recorder.py",
        HOVER_TESTS_DIR
        / "calibration"
        / "three_drone_forward_return_calibration_nokov.py",
        HOVER_TESTS_DIR
        / "calibration"
        / "three_drone_payload_transport_calibration_nokov.py",
        HOVER_TESTS_DIR / "analysis" / "analysis_transport_baseline.py",
        PROGRAM_DIR / "record_transport_calibration_bag.py",
    ]
    snapshot_dir = trial_root / "program_snapshot"
    snapshot_dir.mkdir()
    for source in program_paths:
        if source.exists():
            shutil.copy2(source, snapshot_dir / source.name)

    commit, git_status = _git_snapshot()
    (trial_root / "git_commit.txt").write_text(commit + "\n", encoding="utf-8")
    (trial_root / "git_status.txt").write_text(git_status, encoding="utf-8")
    (trial_root / "program_version.txt").write_text(
        f"transport_calibration_recorder={RECORDER_VERSION}\n", encoding="utf-8"
    )

    topics_cfg = config["topics"]
    topics = [
        topics_cfg["poses"],
        *[topics_cfg["individual_poses"][name] for name in ("nokov1", "nokov2", "nokov3")],
        *[topics_cfg["status"][name] for name in ("nokov1", "nokov2", "nokov3")],
        topics_cfg["events"],
        topics_cfg["commands"],
        topics_cfg["timing"],
        topics_cfg["diagnostics"],
    ]
    command = ["ros2", "bag", "record", "--output", str(bag_output), *topics]
    (trial_root / "rosbag_command.txt").write_text(
        " ".join(command) + "\n", encoding="utf-8"
    )
    metadata = {
        "created_at": datetime.now().astimezone().isoformat(),
        "experiment_id": args.experiment_id,
        "trial_id": args.trial_id,
        "experiment_kind": args.experiment_kind,
        "recorder_version": RECORDER_VERSION,
        "git_commit": commit,
        "topics": topics,
        "rosbag_output": str(bag_output),
        "dry_run": args.dry_run,
    }
    (trial_root / "bag_metadata.json").write_text(
        json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    readme = f"""# Transport calibration trial

- Experiment ID: `{args.experiment_id}`
- Trial ID: `{args.trial_id}`
- Experiment kind: `{args.experiment_kind}`
- Created: `{metadata['created_at']}`
- Program version: `{RECORDER_VERSION}`
- Git commit: `{commit}`

## Operator notes

{args.notes or 'No notes supplied.'}

## Data layout

- `rosbag2/`: ROS 2 bag data and metadata
- `baseline_experiment.yaml`: exact thresholds and mission settings
- `crazyflies.yaml`: robot/URI configuration snapshot
- `program_snapshot/`: programs used for this trial
- `git_commit.txt`, `git_status.txt`, `program_version.txt`: software provenance

This launcher records data only. It never starts a flight program and never
executes multiple trials automatically.
"""
    (trial_root / "README.md").write_text(readme, encoding="utf-8")

    print(f"Trial metadata directory: {trial_root}")
    print("Rosbag topics:")
    for topic in topics:
        print(f"  {topic}")
    if args.dry_run:
        print("Dry run complete; rosbag was not started.")
        return

    process = subprocess.Popen(command)
    try:
        return_code = process.wait()
    except KeyboardInterrupt:
        print("Stopping rosbag cleanly...")
        process.send_signal(signal.SIGINT)
        return_code = process.wait(timeout=20.0)
    if return_code != 0:
        raise SystemExit(f"ros2 bag record exited with code {return_code}")


if __name__ == "__main__":
    main()
