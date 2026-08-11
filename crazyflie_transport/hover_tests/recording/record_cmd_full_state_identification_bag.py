#!/usr/bin/env python3
"""Record the ROS evidence for one Stage 2B identification trial.

This program records only.  It never creates a Crazyswarm instance, arms a
vehicle, or sends a setpoint.  It may be started before or after the matching
flight recorder; both processes share the same trial directory safely.
"""

from __future__ import annotations

import argparse
import contextlib
import hashlib
import json
import os
import shutil
import signal
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import Any, Iterator, Mapping, Sequence

import yaml

CRAZYFLIE_TRANSPORT_ROOT = Path(__file__).resolve().parents[2]
if str(CRAZYFLIE_TRANSPORT_ROOT) not in sys.path:
    sys.path.insert(0, str(CRAZYFLIE_TRANSPORT_ROOT))

from hover_tests.recording.transport_experiment_recorder import (
    RECORDER_VERSION,
    load_experiment_config,
)
from hover_tests.identification.cmd_full_state_identification import (
    validate_stage2b_props_off_configs,
)
from hover_tests.recording.motor_evidence import (
    load_motor_evidence_contract,
)


HOVER_TESTS_DIR = Path(__file__).resolve().parents[1]
PACKAGE_DIR = HOVER_TESTS_DIR.parent
REPO_ROOT = PACKAGE_DIR.parent
DEFAULT_CONFIG = PACKAGE_DIR / "config" / "cmd_full_state_identification.yaml"
DEFAULT_LOCK_FILENAME = ".stage2b_rosbag.lock"
DEFAULT_READINESS_TIMEOUT_S = 10.0
DEFAULT_READINESS_POLL_INTERVAL_S = 0.05
BAG_RUN_SIDECARS = (
    "rosbag_manifest.json",
    "rosbag_command.txt",
    "git_commit.txt",
    "git_status.txt",
)


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Record one Stage 2B cmd_full_state trial; never starts flight."
    )
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--experiment-id", required=True)
    parser.add_argument("--trial-id", required=True)
    parser.add_argument(
        "--robot",
        choices=("nokov1", "nokov2", "nokov3"),
        default=None,
        help=(
            "Single vehicle whose cmd_full_state topic must contain messages. "
            "Defaults to vehicle.default_robot from the config."
        ),
    )
    parser.add_argument("--output-dir", type=Path, default=None)
    parser.add_argument("--notes", default="")
    parser.add_argument(
        "--dry-run", action="store_true",
        help="Write/check the manifest and command without launching ros2 bag.",
    )
    parser.add_argument(
        "--sha256", action="store_true",
        help="Hash bag data after recording (off by default because bags are large).",
    )
    return parser.parse_args()


def _trial_root(
    config: Mapping[str, Any], experiment_id: str, trial_id: str,
    explicit: Path | None,
) -> Path:
    if explicit is not None:
        return explicit.expanduser().resolve()
    root = Path(config["recording"]["output_root"])
    if not root.is_absolute():
        root = PACKAGE_DIR / root
    return (root / experiment_id / trial_id).resolve()


def _unique_topics(topics: Sequence[str]) -> list[str]:
    """Return topics in first-seen order without duplicates."""

    return list(dict.fromkeys(str(topic) for topic in topics))


def _validated_topic(value: Any, label: str) -> str:
    """Return one canonical absolute topic or fail before artifact creation."""

    if not isinstance(value, str) or not value.startswith("/") or value == "/":
        raise ValueError(f"{label} must be a non-empty absolute ROS topic")
    if value.endswith("/"):
        raise ValueError(f"{label} must not have a trailing slash")
    return value


def _topics(
    config: Mapping[str, Any], selected_robot: str | None = None,
) -> list[str]:
    """Return recording topics, binding motor evidence to one robot when selected."""

    topics = config["topics"]
    configured_topics = [
        _validated_topic(topics.get("poses"), "topics.poses")
    ]
    for key in ("individual_poses", "status"):
        mapping = topics.get(key)
        if not isinstance(mapping, Mapping):
            raise ValueError(f"topics.{key} must be a mapping")
        for name in ("nokov1", "nokov2", "nokov3"):
            if name not in mapping:
                raise ValueError(f"No {key} topic configured for robot {name!r}")
            configured_topics.append(
                _validated_topic(mapping[name], f"topics.{key}.{name}")
            )
    for key in (
        "connection_statistics",
        "outgoing_queue_depth",
        "outgoing_outstanding_count",
    ):
        configured = topics.get(key, {})
        if not isinstance(configured, Mapping):
            raise ValueError(f"topics.{key} must be a mapping")
        for name in ("nokov1", "nokov2", "nokov3"):
            if name not in configured:
                raise ValueError(f"No {key} topic configured for robot {name!r}")
            configured_topics.append(
                _validated_topic(configured[name], f"topics.{key}.{name}")
            )
    command_topics = topics.get("cmd_full_state")
    if not isinstance(command_topics, Mapping):
        raise ValueError("topics.cmd_full_state must be a mapping")
    for name in ("nokov1", "nokov2", "nokov3"):
        if name not in command_topics:
            raise ValueError(f"No cmd_full_state topic configured for robot {name!r}")
        configured_topics.append(
            _validated_topic(
                command_topics[name], f"topics.cmd_full_state.{name}"
            )
        )
    motor_topics = topics.get("motor_outputs")
    if not isinstance(motor_topics, Mapping):
        raise ValueError("topics.motor_outputs must be a mapping")
    validated_motor_topics = {}
    for name in ("nokov1", "nokov2", "nokov3"):
        if name not in motor_topics:
            raise ValueError(
                f"No motor_outputs topic configured for robot {name!r}"
            )
        validated_motor_topics[name] = _validated_topic(
            motor_topics[name], f"topics.motor_outputs.{name}"
        )
    if selected_robot is None:
        configured_topics.extend(validated_motor_topics.values())
    else:
        if selected_robot not in validated_motor_topics:
            raise ValueError(f"Unknown selected robot {selected_robot!r}")
        configured_topics.append(validated_motor_topics[selected_robot])
    for key in ("events", "commands", "timing", "diagnostics"):
        configured_topics.append(
            _validated_topic(topics.get(key), f"topics.{key}")
        )
    if len(set(configured_topics)) != len(configured_topics):
        raise ValueError("configured ROS topics must be unique; aliases are forbidden")
    return configured_topics


def required_topics_for_robot(
    config: Mapping[str, Any], robot_name: str,
) -> list[str]:
    """Require global evidence and only the selected aircraft's evidence.

    The recorder still requests every configured topic so an unexpectedly
    powered peer can leave useful evidence.  A props-off run is complete
    without messages from the two aircraft that are deliberately powered off.
    """

    topics = config["topics"]
    _topics(config, robot_name)
    rosbag_config = config.get("rosbag", {})
    required_global_keys = rosbag_config.get("required_global_topic_keys")
    optional_global_keys = rosbag_config.get("optional_global_topic_keys")
    if not isinstance(required_global_keys, list) or not required_global_keys:
        raise ValueError("rosbag.required_global_topic_keys must be a non-empty list")
    if not isinstance(optional_global_keys, list):
        raise ValueError("rosbag.optional_global_topic_keys must be a list")
    if not all(
        isinstance(key, str)
        for key in required_global_keys + optional_global_keys
    ):
        raise ValueError("rosbag global topic keys must be scalar strings")
    required_key_set = set(required_global_keys)
    optional_key_set = set(optional_global_keys)
    if (
        required_key_set & optional_key_set
        or required_key_set != {"poses", "events", "commands"}
        or optional_key_set != {"timing", "diagnostics"}
    ):
        raise ValueError(
            "rosbag required/optional global topic keys must be disjoint and "
            "keep poses/events/commands required and timing/diagnostics optional"
        )
    required = []
    for key in required_global_keys:
        required.append(_validated_topic(topics.get(key), f"topics.{key}"))
    for key in (
        "individual_poses",
        "status",
        "motor_outputs",
        "connection_statistics",
        "outgoing_queue_depth",
        "outgoing_outstanding_count",
        "cmd_full_state",
    ):
        configured = topics.get(key)
        if not isinstance(configured, Mapping) or robot_name not in configured:
            raise ValueError(
                f"No {key} topic configured for robot {robot_name!r}"
            )
        required.append(
            _validated_topic(
                configured[robot_name], f"topics.{key}.{robot_name}"
            )
        )
    if len(set(required)) != len(required):
        raise ValueError("required ROS topics must be unique; aliases are forbidden")
    return required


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


def _write_json(path: Path, value: Mapping[str, Any]) -> None:
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(
        json.dumps(value, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    temporary.replace(path)


def _copy_consistently(source: Path, destination: Path) -> None:
    if destination.exists() and source.read_bytes() != destination.read_bytes():
        raise FileExistsError(
            f"Existing trial snapshot differs from requested source: {destination}"
        )
    if not destination.exists():
        shutil.copy2(source, destination)


def existing_bag_run_sidecars(trial_root: Path) -> list[Path]:
    """Return bag-owned sidecars that make this trial unavailable for another run."""

    return [
        trial_root / name
        for name in BAG_RUN_SIDECARS
        if (trial_root / name).exists()
    ]


def require_unused_bag_run_sidecars(trial_root: Path) -> None:
    """Reject dry-run or real reuse while allowing unrelated flight-recorder files."""

    occupied = existing_bag_run_sidecars(trial_root)
    if occupied:
        raise FileExistsError(
            "Refusing to reuse Stage 2B rosbag run sidecars: "
            + ", ".join(str(path) for path in occupied)
        )


def _directory_size(path: Path) -> int:
    return sum(item.stat().st_size for item in path.rglob("*") if item.is_file())


def _sha256_files(path: Path) -> dict[str, str]:
    result = {}
    for item in sorted(candidate for candidate in path.rglob("*") if candidate.is_file()):
        digest = hashlib.sha256()
        with item.open("rb") as stream:
            for block in iter(lambda: stream.read(1024 * 1024), b""):
                digest.update(block)
        result[str(item.relative_to(path))] = digest.hexdigest()
    return result


def _iso_now() -> str:
    return datetime.now().astimezone().isoformat()


@contextlib.contextmanager
def exclusive_trial_rosbag_lock(
    trial_root: Path,
    lock_filename: str = DEFAULT_LOCK_FILENAME,
) -> Iterator[Path]:
    """Own one trial's rosbag slot and remove only this process' lock on exit."""

    if not lock_filename or Path(lock_filename).name != lock_filename:
        raise ValueError("rosbag.lock_filename must be one non-empty file name")
    lock_path = trial_root / lock_filename
    owner = json.dumps(
        {"pid": os.getpid(), "created_at": _iso_now()}, ensure_ascii=False
    ) + "\n"
    try:
        descriptor = os.open(
            lock_path,
            os.O_WRONLY | os.O_CREAT | os.O_EXCL,
            0o600,
        )
    except FileExistsError as exc:
        try:
            existing_owner = lock_path.read_text(encoding="utf-8").strip()
        except OSError:
            existing_owner = "unreadable"
        raise FileExistsError(
            f"Another rosbag recorder owns trial lock {lock_path}: {existing_owner}"
        ) from exc
    try:
        with os.fdopen(descriptor, "w", encoding="utf-8") as stream:
            stream.write(owner)
            stream.flush()
            os.fsync(stream.fileno())
    except BaseException:
        lock_path.unlink(missing_ok=True)
        raise

    try:
        yield lock_path
    finally:
        try:
            if lock_path.read_text(encoding="utf-8") == owner:
                lock_path.unlink()
        except FileNotFoundError:
            pass


def topic_message_counts(
    topics_with_message_count: Any,
) -> dict[str, int]:
    """Extract and combine rosbag2 topic counts from metadata entries."""

    if not isinstance(topics_with_message_count, list):
        return {}
    counts: dict[str, int] = {}
    for entry in topics_with_message_count:
        if not isinstance(entry, Mapping):
            continue
        metadata = entry.get("topic_metadata", {})
        if not isinstance(metadata, Mapping):
            continue
        name = metadata.get("name")
        if not name:
            continue
        try:
            count = int(entry.get("message_count", 0))
        except (TypeError, ValueError):
            count = 0
        topic = str(name)
        counts[topic] = counts.get(topic, 0) + max(0, count)
    return counts


def topic_message_types(
    topics_with_message_count: Any,
) -> dict[str, list[str]]:
    """Extract every declared ROS type for each metadata topic."""

    if not isinstance(topics_with_message_count, list):
        return {}
    result: dict[str, set[str]] = {}
    for entry in topics_with_message_count:
        if not isinstance(entry, Mapping):
            continue
        metadata = entry.get("topic_metadata", {})
        if not isinstance(metadata, Mapping):
            continue
        name = metadata.get("name")
        message_type = metadata.get("type")
        if not isinstance(name, str) or not name:
            continue
        if not isinstance(message_type, str) or not message_type:
            continue
        result.setdefault(name, set()).add(message_type)
    return {
        topic: sorted(message_types)
        for topic, message_types in sorted(result.items())
    }


def classify_topic_counts(
    configured_topics: Sequence[str],
    required_topics: Sequence[str],
    counts: Mapping[str, int],
) -> dict[str, Any]:
    """Classify missing/zero topics without reading files or process state."""

    configured = _unique_topics(configured_topics)
    required = _unique_topics(required_topics)
    configured_set = set(configured)
    normalized_counts: dict[str, int] = {}
    for name, count in counts.items():
        try:
            normalized_count = max(0, int(count))
        except (TypeError, ValueError):
            normalized_count = 0
        normalized_counts[str(name)] = normalized_count
    required_not_configured = [topic for topic in required if topic not in configured_set]
    return {
        "topic_message_counts": dict(sorted(normalized_counts.items())),
        "recorded_topics": sorted(normalized_counts),
        "nonzero_recorded_topics": sorted(
            topic for topic, count in normalized_counts.items() if count > 0
        ),
        "missing_configured_topics": [
            topic for topic in configured if topic not in normalized_counts
        ],
        "zero_message_configured_topics": [
            topic for topic in configured if normalized_counts.get(topic, -1) == 0
        ],
        "required_topics_not_configured": required_not_configured,
        "missing_required_topics": [
            topic for topic in required if topic not in normalized_counts
        ],
        "zero_message_required_topics": [
            topic for topic in required if normalized_counts.get(topic, -1) == 0
        ],
    }


def manifest_is_complete(metadata_exists: bool, classification: Mapping[str, Any]) -> bool:
    """A bag is complete only when metadata exists and every required topic is nonzero."""

    return bool(
        metadata_exists
        and not classification["required_topics_not_configured"]
        and not classification["missing_required_topics"]
        and not classification["zero_message_required_topics"]
        and not classification.get("required_type_topics_not_required", [])
        and not classification.get("missing_required_topic_types", [])
        and not classification.get("mismatched_required_topic_types", {})
    )


def final_manifest_state(return_code: int | None, complete: bool) -> str:
    """Map recorder outcome to the only allowed terminal manifest states."""

    if return_code != 0:
        return "failed"
    return "finished" if complete else "incomplete"


def rosbag_storage_files(bag_path: Path, storage_id: str) -> list[Path]:
    """List rosbag storage files that prove the selected writer has opened output."""

    if not bag_path.is_dir():
        return []
    suffixes = {
        "sqlite3": (".db3",),
        "mcap": (".mcap",),
    }.get(str(storage_id).lower())
    candidates = [item for item in bag_path.iterdir() if item.is_file()]
    if suffixes is not None:
        candidates = [item for item in candidates if item.suffix.lower() in suffixes]
    else:
        candidates = [
            item for item in candidates
            if item.name != "metadata.yaml" and not item.name.startswith(".")
        ]
    return sorted(candidates)


def wait_for_rosbag_ready(
    process: subprocess.Popen[Any],
    bag_path: Path,
    storage_id: str,
    *,
    timeout_s: float,
    poll_interval_s: float,
) -> list[Path]:
    """Wait until storage exists while continuously requiring a live child process."""

    if timeout_s <= 0.0:
        raise ValueError("rosbag.readiness_timeout_s must be positive")
    if poll_interval_s <= 0.0:
        raise ValueError("rosbag.readiness_poll_interval_s must be positive")
    deadline = time.monotonic() + timeout_s
    while True:
        return_code = process.poll()
        if return_code is not None:
            raise RuntimeError(
                f"ros2 bag record exited with code {return_code} before storage was ready"
            )
        storage_files = rosbag_storage_files(bag_path, storage_id)
        if storage_files:
            return storage_files
        if time.monotonic() >= deadline:
            raise TimeoutError(
                f"ros2 bag record did not create {storage_id} storage under "
                f"{bag_path} within {timeout_s:.2f}s"
            )
        time.sleep(poll_interval_s)


def manifest_from_bag(
    bag_path: Path,
    configured_topics: list[str],
    storage_id: str,
    *,
    required_topics: list[str] | None = None,
    required_topic_types: Mapping[str, str] | None = None,
    compute_sha256: bool = False,
) -> dict[str, Any]:
    """Build a stable manifest from a finished rosbag2 directory."""

    configured = _unique_topics(configured_topics)
    required = _unique_topics(
        configured if required_topics is None else required_topics
    )
    required_types: dict[str, str] = {}
    for topic, message_type in dict(required_topic_types or {}).items():
        if (
            not isinstance(topic, str)
            or not topic
            or not isinstance(message_type, str)
            or not message_type
        ):
            raise ValueError(
                "required_topic_types must contain non-empty string names and types"
            )
        required_types[topic] = message_type
    metadata_path = bag_path / "metadata.yaml"
    metadata_exists = metadata_path.is_file()
    counts: dict[str, int] = {}
    recorded_types: dict[str, list[str]] = {}
    metadata_error: str | None = None
    manifest: dict[str, Any] = {
        "bag_path": str(bag_path),
        "storage_id": storage_id,
        "metadata_exists": metadata_exists,
        "metadata_error": None,
        "start_time": None,
        "end_time": None,
        "size_bytes": _directory_size(bag_path) if bag_path.exists() else 0,
        # Keep `topics` for backwards compatibility. New consumers should use
        # the explicit configured/required fields below.
        "topics": configured,
        "configured_topics": configured,
        "required_topics": required,
        "recorded_topics": [],
        "nonzero_recorded_topics": [],
        "topic_message_counts": {},
        "missing_configured_topics": configured.copy(),
        "zero_message_configured_topics": [],
        "required_topics_not_configured": [
            topic for topic in required if topic not in set(configured)
        ],
        "missing_required_topics": required.copy(),
        "zero_message_required_topics": [],
        "required_topic_types": dict(sorted(required_types.items())),
        "recorded_topic_types": {},
        "required_type_topics_not_required": [
            topic for topic in required_types if topic not in set(required)
        ],
        "missing_required_topic_types": sorted(required_types),
        "mismatched_required_topic_types": {},
        "storage_files": [
            str(item.relative_to(bag_path))
            for item in rosbag_storage_files(bag_path, storage_id)
        ],
        "complete": False,
        "optional_sha256": None,
    }
    if metadata_exists:
        try:
            raw = yaml.safe_load(metadata_path.read_text(encoding="utf-8")) or {}
            if not isinstance(raw, Mapping):
                raise ValueError("metadata root is not a mapping")
            info = raw.get("rosbag2_bagfile_information", raw)
            if not isinstance(info, Mapping):
                raise ValueError("rosbag2_bagfile_information is not a mapping")
            manifest["storage_id"] = info.get("storage_identifier", storage_id)
            starting = info.get("starting_time", {}) or {}
            duration = info.get("duration", {}) or {}
            start_ns = (
                starting.get("nanoseconds_since_epoch")
                if isinstance(starting, Mapping) else None
            )
            duration_ns = (
                duration.get("nanoseconds")
                if isinstance(duration, Mapping) else None
            )
            manifest["start_time"] = (
                int(start_ns) if start_ns is not None else None
            )
            if start_ns is not None and duration_ns is not None:
                manifest["end_time"] = int(start_ns) + int(duration_ns)
            entries = info.get("topics_with_message_count", [])
            counts = topic_message_counts(entries)
            recorded_types = topic_message_types(entries)
        except (OSError, TypeError, ValueError, yaml.YAMLError) as exc:
            metadata_error = f"{type(exc).__name__}: {exc}"
    classification = classify_topic_counts(configured, required, counts)
    classification.update({
        "required_topic_types": dict(sorted(required_types.items())),
        "recorded_topic_types": recorded_types,
        "required_type_topics_not_required": [
            topic for topic in required_types if topic not in set(required)
        ],
        "missing_required_topic_types": sorted(
            topic for topic in required_types if topic not in recorded_types
        ),
        "mismatched_required_topic_types": {
            topic: {
                "expected": expected,
                "actual": recorded_types[topic],
            }
            for topic, expected in sorted(required_types.items())
            if topic in recorded_types and recorded_types[topic] != [expected]
        },
    })
    manifest.update(classification)
    manifest["metadata_error"] = metadata_error
    manifest["complete"] = manifest_is_complete(
        metadata_exists and metadata_error is None,
        classification,
    )
    manifest["storage_files"] = [
        str(item.relative_to(bag_path))
        for item in rosbag_storage_files(bag_path, str(manifest["storage_id"]))
    ]
    if compute_sha256 and bag_path.exists():
        manifest["optional_sha256"] = _sha256_files(bag_path)
    return manifest


def _stop_child(process: subprocess.Popen[Any]) -> int:
    """Stop only the rosbag child started by this recorder and return its code."""

    return_code = process.poll()
    if return_code is not None:
        return return_code
    process.send_signal(signal.SIGINT)
    try:
        return process.wait(timeout=30.0)
    except subprocess.TimeoutExpired:
        process.terminate()
        try:
            return process.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            process.kill()
            return process.wait(timeout=5.0)


def _record_locked(
    args: argparse.Namespace,
    config_path: Path,
    config: Mapping[str, Any],
    trial_root: Path,
    robot_name: str,
    props_off_config: Path,
) -> None:
    """Prepare and, unless dry-run, run rosbag while the trial lock is held."""

    bag_path = trial_root / "rosbag2"
    if bag_path.exists():
        raise FileExistsError(f"Refusing to overwrite existing rosbag: {bag_path}")
    require_unused_bag_run_sidecars(trial_root)

    _copy_consistently(
        config_path, trial_root / "cmd_full_state_identification.yaml"
    )
    props_off_snapshot = trial_root / props_off_config.name
    _copy_consistently(props_off_config, props_off_snapshot)
    props_off_evidence = {
        "robot_name": robot_name,
        "source_path": str(props_off_config),
        "snapshot_path": str(props_off_snapshot.relative_to(trial_root)),
        "sha256": hashlib.sha256(props_off_snapshot.read_bytes()).hexdigest(),
    }
    motor_evidence_contract = load_motor_evidence_contract(
        config, robot_name, props_off_config
    )

    commit, git_status = _git_snapshot()
    snapshot_dir = trial_root / "program_snapshot"
    snapshot_dir.mkdir(exist_ok=True)
    sources = (
        Path(__file__),
        Path(__file__).with_name("stage2b_recorder.py"),
        Path(__file__).with_name("motor_evidence.py"),
        Path(__file__).with_name("transport_experiment_recorder.py"),
        HOVER_TESTS_DIR / "identification" / "cmd_full_state_identification.py",
        HOVER_TESTS_DIR / "identification" / "full_state_reference.py",
        HOVER_TESTS_DIR / "identification" / "props_off_harness.py",
        HOVER_TESTS_DIR / "identification" / "props_off_ros_adapter.py",
        HOVER_TESTS_DIR / "stage2b_props_off_validation.py",
        HOVER_TESTS_DIR / "analysis" / "analysis_cmd_full_state_response.py",
    )
    for source in sources:
        if source.exists():
            _copy_consistently(source, snapshot_dir / source.name)

    topics = _topics(config, robot_name)
    required_topics = required_topics_for_robot(config, robot_name)
    rosbag_config = config.get("rosbag", {})
    if rosbag_config.get("require_metadata_for_complete", True) is not True:
        raise ValueError("rosbag metadata completion gate cannot be disabled")
    if rosbag_config.get("require_nonzero_required_topics", True) is not True:
        raise ValueError("rosbag required-topic nonzero gate cannot be disabled")
    storage_id = str(rosbag_config.get("storage_id", "sqlite3"))
    command = [
        "ros2", "bag", "record", "--storage", storage_id,
        "--output", str(bag_path), *topics,
    ]
    (trial_root / "rosbag_command.txt").write_text(
        " ".join(command) + "\n", encoding="utf-8"
    )
    (trial_root / "git_commit.txt").write_text(commit + "\n", encoding="utf-8")
    (trial_root / "git_status.txt").write_text(git_status, encoding="utf-8")

    created_at = _iso_now()
    manifest = manifest_from_bag(
        bag_path,
        topics,
        storage_id,
        required_topics=required_topics,
        required_topic_types={
            motor_evidence_contract["topic"]: motor_evidence_contract[
                "message_type"
            ]
        },
    )
    manifest.update({
        "state": "dry_run" if args.dry_run else "starting",
        "ready_for_flight": False,
        "process_pid": None,
        "return_code": None,
        "created_at": created_at,
        "recording_started_at": None,
        "recording_ended_at": None,
        "experiment_id": args.experiment_id,
        "trial_id": args.trial_id,
        "robot_name": robot_name,
        "notes": args.notes,
        "recorder_version": RECORDER_VERSION,
        "git_commit": commit,
        "props_off_crazyflies_config": props_off_evidence,
        "motor_evidence_contract": motor_evidence_contract,
        "motor_value_gate": {
            "evaluated_by_rosbag_metadata": False,
            "required_topic_nonzero": motor_evidence_contract["topic"],
            "actual_zero_gate_variables": motor_evidence_contract[
                "zero_gate_variables"
            ],
            "diagnostic_only_variables": motor_evidence_contract[
                "diagnostic_only_variables"
            ],
            "note": (
                "rosbag completion proves raw messages exist; the props-off "
                "harness must separately confirm the fresh actual-ratio zero window; "
                "this is not physical RPM/current evidence"
            ),
        },
    })
    manifest_path = trial_root / "rosbag_manifest.json"
    _write_json(manifest_path, manifest)

    print(f"Trial directory: {trial_root}")
    print("Command:", " ".join(command))
    if args.dry_run:
        print("Dry run complete; rosbag was not started.")
        return

    process: subprocess.Popen[Any] | None = None
    return_code: int | None = None
    process_pid: int | None = None
    recording_started_at: str | None = None
    pending_error: Exception | None = None
    try:
        process = subprocess.Popen(command)
        storage_files = wait_for_rosbag_ready(
            process,
            bag_path,
            storage_id,
            timeout_s=float(
                rosbag_config.get(
                    "readiness_timeout_s", DEFAULT_READINESS_TIMEOUT_S
                )
            ),
            poll_interval_s=float(
                rosbag_config.get(
                    "readiness_poll_interval_s",
                    DEFAULT_READINESS_POLL_INTERVAL_S,
                )
            ),
        )
        if process.poll() is not None:
            raise RuntimeError(
                "ros2 bag record exited while publishing the readiness manifest"
            )
        process_pid = int(process.pid)
        recording_started_at = _iso_now()
        manifest.update({
            "state": "recording",
            "ready_for_flight": True,
            "process_pid": process_pid,
            "recording_started_at": recording_started_at,
            "storage_files": [
                str(item.relative_to(bag_path)) for item in storage_files
            ],
        })
        _write_json(manifest_path, manifest)
        return_code = process.wait()
    except KeyboardInterrupt:
        print("Stopping rosbag cleanly...")
        if process is not None:
            return_code = _stop_child(process)
    except Exception as exc:
        pending_error = exc
        if process is not None:
            return_code = _stop_child(process)
    finally:
        if process is not None and return_code is None:
            return_code = process.poll()
            if return_code is None:
                return_code = _stop_child(process)
        finished = manifest_from_bag(
            bag_path,
            topics,
            storage_id,
            required_topics=required_topics,
            required_topic_types={
                motor_evidence_contract["topic"]: motor_evidence_contract[
                    "message_type"
                ]
            },
            compute_sha256=(
                args.sha256 or bool(rosbag_config.get("compute_sha256", False))
            ),
        )
        finished.update({
            "state": final_manifest_state(return_code, bool(finished["complete"])),
            "ready_for_flight": False,
            "process_pid": process_pid,
            "return_code": return_code,
            "created_at": created_at,
            "recording_started_at": recording_started_at,
            "recording_ended_at": _iso_now(),
            "experiment_id": args.experiment_id,
            "trial_id": args.trial_id,
            "robot_name": robot_name,
            "notes": args.notes,
            "recorder_version": RECORDER_VERSION,
            "git_commit": commit,
            "props_off_crazyflies_config": props_off_evidence,
            "motor_evidence_contract": motor_evidence_contract,
            "motor_value_gate": manifest["motor_value_gate"],
        })
        _write_json(manifest_path, finished)
    if pending_error is not None:
        raise pending_error
    if return_code != 0:
        raise SystemExit(f"ros2 bag record exited with code {return_code}")
    if not finished["complete"]:
        raise SystemExit(
            "ros2 bag record exited successfully but required topics are incomplete; "
            f"see {manifest_path}"
        )


def main() -> None:
    args = _parse_args()
    config_path = args.config.expanduser().resolve()
    config = load_experiment_config(config_path)
    if config.get("experiment", {}).get("kind") != "cmd_full_state_identification":
        raise ValueError(
            "Stage 2B bag recorder requires "
            "experiment.kind=cmd_full_state_identification"
        )

    robot_name = str(args.robot or config.get("vehicle", {}).get("default_robot", ""))
    if robot_name not in config.get("robots", {}):
        raise ValueError(f"Unknown Stage 2B robot {robot_name!r}")
    # Validate required-topic selection before creating any trial artifacts.
    required_topics_for_robot(config, robot_name)
    props_off_configs = validate_stage2b_props_off_configs(config)
    props_off_config = props_off_configs[robot_name]

    trial_root = _trial_root(
        config, args.experiment_id, args.trial_id, args.output_dir
    )
    trial_root.mkdir(parents=True, exist_ok=True)
    rosbag_config = config.get("rosbag", {})
    lock_filename = str(
        rosbag_config.get("lock_filename", DEFAULT_LOCK_FILENAME)
    )
    with exclusive_trial_rosbag_lock(trial_root, lock_filename):
        _record_locked(
            args,
            config_path,
            config,
            trial_root,
            robot_name,
            props_off_config,
        )


if __name__ == "__main__":
    main()
