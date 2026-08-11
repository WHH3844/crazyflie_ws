import argparse
import csv
import hashlib
import json
import queue
import sys
import threading
from collections import defaultdict
from pathlib import Path

import pytest
import yaml


HOVER_TESTS = Path(__file__).resolve().parents[1]
PACKAGE_ROOT = HOVER_TESTS.parent
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))

from hover_tests.recording.record_cmd_full_state_identification_bag import (
    BAG_RUN_SIDECARS,
    _copy_consistently,
    _record_locked,
    _topics,
    classify_topic_counts,
    existing_bag_run_sidecars,
    exclusive_trial_rosbag_lock,
    final_manifest_state,
    manifest_from_bag,
    manifest_is_complete,
    required_topics_for_robot,
    require_unused_bag_run_sidecars,
    rosbag_storage_files,
    topic_message_counts,
    topic_message_types,
    wait_for_rosbag_ready,
)
from hover_tests.recording.stage2b_recorder import (
    FULL_STATE_COMMAND_FIELDS,
    STAGE2B_STREAM_FIELDS,
    reference_sample_to_full_state,
    validate_full_state_message,
)
from crazyflie_interfaces.msg import FullState
from hover_tests.identification.full_state_reference import (
    ProfileConfig,
    generate_reference,
)
from hover_tests.recording.transport_experiment_recorder import (
    AsyncCSVWriter,
    POSES_FIELDS,
    TransportExperimentRecorder,
    load_experiment_config,
)


CONFIG = PACKAGE_ROOT / "config" / "cmd_full_state_identification.yaml"


def test_stage2b_metadata_does_not_copy_contradictory_generic_swarm_yaml(
    tmp_path, monkeypatch
):
    recorder = TransportExperimentRecorder.__new__(TransportExperimentRecorder)
    recorder.output_dir = tmp_path
    recorder.config_path = CONFIG
    recorder.config_snapshot_name = "cmd_full_state_identification.yaml"
    recorder.write_generic_crazyflies_snapshot = False
    recorder.experiment_id = "props_off"
    recorder.trial_id = "nokov1_001"
    recorder.experiment_kind = "cmd_full_state_identification"
    recorder.config = load_experiment_config(CONFIG)
    monkeypatch.setattr(recorder, "_audit_firmware_toc", lambda repo_root: None)

    recorder._write_metadata()

    assert not (tmp_path / "crazyflies.yaml").exists()
    metadata = json.loads((tmp_path / "metadata.json").read_text(encoding="utf-8"))
    assert metadata["generic_crazyflies_snapshot_written"] is False


def test_recorder_never_replaces_a_peer_config_snapshot(tmp_path):
    source = tmp_path / "source.yaml"
    destination = tmp_path / "snapshot.yaml"
    source.write_text("approved: true\n", encoding="utf-8")
    destination.write_text("approved: false\n", encoding="utf-8")

    with pytest.raises(FileExistsError, match="snapshot differs"):
        TransportExperimentRecorder._copy_snapshot_consistently(
            source, destination
        )
    assert destination.read_text(encoding="utf-8") == "approved: false\n"


def test_payload_has_fixed_columns_and_keeps_extra_poses():
    assert "extra_poses" in POSES_FIELDS
    assert {
        "payload_present", "payload_x", "payload_y", "payload_z",
        "payload_qx", "payload_qy", "payload_qz", "payload_qw",
    }.issubset(POSES_FIELDS)


def test_stage2b_writer_shutdown_drains_queue(tmp_path):
    writer = AsyncCSVWriter(
        tmp_path,
        STAGE2B_STREAM_FIELDS,
        queue_capacity=8,
        batch_size=8,
        flush_interval_s=60.0,
    )
    row = {field: index for index, field in enumerate(FULL_STATE_COMMAND_FIELDS)}
    assert writer.enqueue("full_state_commands", row)
    writer.close()
    assert writer.snapshot()["written_total"] == 1
    with (tmp_path / "full_state_commands.csv").open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 1
    assert rows[0]["robot_name"] == str(FULL_STATE_COMMAND_FIELDS.index("robot_name"))


def test_async_writer_queue_full_is_counted_without_blocking():
    writer = AsyncCSVWriter.__new__(AsyncCSVWriter)
    writer.queue = queue.Queue(maxsize=1)
    writer.queue_capacity = 1
    writer._lock = threading.Lock()
    writer.drop_counts = defaultdict(int)
    writer.enqueued_total = 0
    writer.written_total = 0
    writer.error = None
    writer._closed = False
    assert writer.enqueue("full_state_commands", {"stream_sequence": 1}) is True
    assert writer.enqueue("full_state_commands", {"stream_sequence": 2}) is False
    assert writer.snapshot()["drop_count_total"] == 1


def test_rosbag_manifest_reads_rosbag2_metadata(tmp_path):
    bag = tmp_path / "rosbag2"
    bag.mkdir()
    (bag / "rosbag2_0.db3").write_bytes(b"stage2b")
    metadata = {
        "rosbag2_bagfile_information": {
            "storage_identifier": "sqlite3",
            "starting_time": {"nanoseconds_since_epoch": 1000},
            "duration": {"nanoseconds": 250},
            "topics_with_message_count": [
                {"topic_metadata": {"name": "/nokov1/cmd_full_state"}, "message_count": 10}
            ],
        }
    }
    (bag / "metadata.yaml").write_text(
        yaml.safe_dump(metadata), encoding="utf-8"
    )
    manifest = manifest_from_bag(
        bag,
        ["/nokov1/cmd_full_state"],
        "sqlite3",
        required_topics=["/nokov1/cmd_full_state"],
        compute_sha256=True,
    )
    assert manifest["metadata_exists"] is True
    assert manifest["start_time"] == 1000
    assert manifest["end_time"] == 1250
    assert manifest["recorded_topics"] == ["/nokov1/cmd_full_state"]
    assert manifest["topic_message_counts"] == {"/nokov1/cmd_full_state": 10}
    assert manifest["missing_configured_topics"] == []
    assert manifest["zero_message_configured_topics"] == []
    assert manifest["missing_required_topics"] == []
    assert manifest["zero_message_required_topics"] == []
    assert manifest["complete"] is True
    assert "rosbag2_0.db3" in manifest["optional_sha256"]


def test_topic_message_counts_combines_duplicates_and_normalizes_bad_counts():
    entries = [
        {"topic_metadata": {"name": "/poses"}, "message_count": 2},
        {"topic_metadata": {"name": "/poses"}, "message_count": "3"},
        {"topic_metadata": {"name": "/zero"}, "message_count": "invalid"},
        {"topic_metadata": {}, "message_count": 99},
    ]
    assert topic_message_counts(entries) == {"/poses": 5, "/zero": 0}


def test_motor_topic_type_is_exact_and_mismatch_keeps_manifest_incomplete(tmp_path):
    bag = tmp_path / "rosbag2"
    bag.mkdir()
    (bag / "rosbag2_0.db3").write_bytes(b"stage2b")
    topic = "/nokov1/motor_outputs"
    expected_type = "crazyflie_interfaces/msg/LogDataGeneric"

    def write_metadata(message_type):
        metadata = {
            "rosbag2_bagfile_information": {
                "storage_identifier": "sqlite3",
                "topics_with_message_count": [
                    {
                        "topic_metadata": {
                            "name": topic,
                            "type": message_type,
                        },
                        "message_count": 5,
                    }
                ],
            }
        }
        (bag / "metadata.yaml").write_text(
            yaml.safe_dump(metadata), encoding="utf-8"
        )

    write_metadata("std_msgs/msg/Float32MultiArray")
    wrong = manifest_from_bag(
        bag,
        [topic],
        "sqlite3",
        required_topics=[topic],
        required_topic_types={topic: expected_type},
    )
    assert wrong["topic_message_counts"] == {topic: 5}
    assert wrong["mismatched_required_topic_types"] == {
        topic: {
            "expected": expected_type,
            "actual": ["std_msgs/msg/Float32MultiArray"],
        }
    }
    assert wrong["complete"] is False

    write_metadata(expected_type)
    correct = manifest_from_bag(
        bag,
        [topic],
        "sqlite3",
        required_topics=[topic],
        required_topic_types={topic: expected_type},
    )
    assert correct["recorded_topic_types"] == {topic: [expected_type]}
    assert correct["mismatched_required_topic_types"] == {}
    assert correct["missing_required_topic_types"] == []
    assert correct["complete"] is True
    assert topic_message_types([
        {"topic_metadata": {"name": topic, "type": expected_type}},
        {"topic_metadata": {"name": topic, "type": expected_type}},
    ]) == {topic: [expected_type]}


def test_topic_count_classification_distinguishes_configured_and_required():
    classification = classify_topic_counts(
        ["/poses", "/nokov1/cmd_full_state", "/nokov2/cmd_full_state", "/events"],
        ["/poses", "/nokov1/cmd_full_state", "/events"],
        {"/poses": 20, "/nokov1/cmd_full_state": 0},
    )
    assert classification["missing_configured_topics"] == [
        "/nokov2/cmd_full_state", "/events"
    ]
    assert classification["zero_message_configured_topics"] == [
        "/nokov1/cmd_full_state"
    ]
    assert classification["missing_required_topics"] == ["/events"]
    assert classification["zero_message_required_topics"] == [
        "/nokov1/cmd_full_state"
    ]
    assert manifest_is_complete(True, classification) is False


def test_required_topic_policy_selects_only_global_and_one_aircraft_evidence():
    config = {
        "rosbag": {
            "required_global_topic_keys": ["poses", "events", "commands"],
            "optional_global_topic_keys": ["timing", "diagnostics"],
        },
        "topics": {
            "poses": "/poses",
            "individual_poses": {
                "nokov1": "/nokov1/pose",
                "nokov2": "/nokov2/pose",
                "nokov3": "/nokov3/pose",
            },
            "status": {
                "nokov1": "/nokov1/status",
                "nokov2": "/nokov2/status",
                "nokov3": "/nokov3/status",
            },
            "motor_outputs": {
                "nokov1": "/nokov1/motor_outputs",
                "nokov2": "/nokov2/motor_outputs",
                "nokov3": "/nokov3/motor_outputs",
            },
            "connection_statistics": {
                "nokov1": "/nokov1/connection_statistics",
                "nokov2": "/nokov2/connection_statistics",
                "nokov3": "/nokov3/connection_statistics",
            },
            "outgoing_queue_depth": {
                "nokov1": "/nokov1/outgoing_queue_depth",
                "nokov2": "/nokov2/outgoing_queue_depth",
                "nokov3": "/nokov3/outgoing_queue_depth",
            },
            "outgoing_outstanding_count": {
                "nokov1": "/nokov1/outgoing_outstanding_count",
                "nokov2": "/nokov2/outgoing_outstanding_count",
                "nokov3": "/nokov3/outgoing_outstanding_count",
            },
            "cmd_full_state": {
                "nokov1": "/nokov1/cmd_full_state",
                "nokov2": "/nokov2/cmd_full_state",
                "nokov3": "/nokov3/cmd_full_state",
            },
            "events": "/events",
            "commands": "/commands",
            "timing": "/timing",
            "diagnostics": "/diagnostics",
        }
    }
    required = required_topics_for_robot(config, "nokov2")
    assert required == [
        "/poses", "/events", "/commands",
        "/nokov2/pose", "/nokov2/status", "/nokov2/motor_outputs",
        "/nokov2/connection_statistics", "/nokov2/outgoing_queue_depth",
        "/nokov2/outgoing_outstanding_count", "/nokov2/cmd_full_state",
    ]
    configured = _topics(config)
    assert "/nokov1/pose" in configured
    assert "/nokov3/status" in configured
    assert "/nokov1/cmd_full_state" in configured
    assert "/nokov3/cmd_full_state" in configured
    assert not {
        "/nokov1/pose", "/nokov3/pose",
        "/nokov1/status", "/nokov3/status",
        "/nokov1/motor_outputs", "/nokov3/motor_outputs",
        "/nokov1/connection_statistics", "/nokov3/connection_statistics",
        "/nokov1/outgoing_queue_depth", "/nokov3/outgoing_queue_depth",
        "/nokov1/outgoing_outstanding_count",
        "/nokov3/outgoing_outstanding_count",
        "/nokov1/cmd_full_state", "/nokov3/cmd_full_state",
    }.intersection(required)


def test_required_topic_policy_rejects_missing_selected_topic():
    config = {
        "rosbag": {
            "required_global_topic_keys": ["poses", "events", "commands"],
            "optional_global_topic_keys": ["timing", "diagnostics"],
        },
        "topics": {
            "poses": "/poses",
            "individual_poses": {"nokov1": "/nokov1/pose"},
            "status": {"nokov1": "/nokov1/status"},
            "motor_outputs": {"nokov1": "/nokov1/motor_outputs"},
            "connection_statistics": {"nokov1": "/nokov1/connection_statistics"},
            "outgoing_queue_depth": {"nokov1": "/nokov1/outgoing_queue_depth"},
            "outgoing_outstanding_count": {
                "nokov1": "/nokov1/outgoing_outstanding_count"
            },
            "cmd_full_state": {"nokov1": "/nokov1/cmd_full_state"},
            "events": "/events",
            "commands": "/commands",
            "timing": "/timing",
            "diagnostics": "/diagnostics",
        }
    }
    with pytest.raises(ValueError, match="No individual_poses topic.*nokov2"):
        required_topics_for_robot(config, "nokov2")


def test_topic_policy_rejects_relative_duplicate_and_overlapping_globals():
    config = load_experiment_config(CONFIG)
    config["topics"]["timing"] = "relative/timing"
    with pytest.raises(ValueError, match="absolute ROS topic"):
        _topics(config)

    config = load_experiment_config(CONFIG)
    config["topics"]["status"]["nokov3"] = config["topics"]["status"]["nokov2"]
    with pytest.raises(ValueError, match="aliases are forbidden"):
        _topics(config)

    config = load_experiment_config(CONFIG)
    config["rosbag"]["optional_global_topic_keys"].append("poses")
    with pytest.raises(ValueError, match="disjoint"):
        required_topics_for_robot(config, "nokov2")


def test_nokov2_dry_run_snapshots_selected_props_off_config_and_hash(tmp_path):
    config = load_experiment_config(CONFIG)
    trial_root = tmp_path / "trial"
    trial_root.mkdir()
    props_off_config = (
        PACKAGE_ROOT / "config" / "stage2b_nokov2_crazyflies.yaml"
    )
    args = argparse.Namespace(
        dry_run=True,
        experiment_id="props_off_audit",
        trial_id="nokov2_001",
        notes="offline unit test",
        sha256=False,
    )
    _record_locked(
        args,
        CONFIG,
        config,
        trial_root,
        "nokov2",
        props_off_config,
    )

    snapshot = trial_root / "stage2b_nokov2_crazyflies.yaml"
    assert snapshot.read_bytes() == props_off_config.read_bytes()
    assert not (trial_root / "crazyflies.yaml").exists()
    manifest = json.loads(
        (trial_root / "rosbag_manifest.json").read_text(encoding="utf-8")
    )
    assert manifest["props_off_crazyflies_config"] == {
        "robot_name": "nokov2",
        "source_path": str(props_off_config),
        "snapshot_path": "stage2b_nokov2_crazyflies.yaml",
        "sha256": hashlib.sha256(props_off_config.read_bytes()).hexdigest(),
    }
    assert "/nokov1/pose" in manifest["configured_topics"]
    assert "/nokov1/pose" not in manifest["required_topics"]
    assert "/nokov2/pose" in manifest["required_topics"]
    assert "/nokov2/motor_outputs" in manifest["required_topics"]
    assert "/nokov1/motor_outputs" not in manifest["configured_topics"]
    assert manifest["motor_evidence_contract"]["frequency_hz"] == 10
    assert manifest["motor_value_gate"]["evaluated_by_rosbag_metadata"] is False
    assert manifest["required_topic_types"] == {
        "/nokov2/motor_outputs": "crazyflie_interfaces/msg/LogDataGeneric"
    }
    program_snapshot = trial_root / "program_snapshot"
    for source_name in (
        "props_off_harness.py",
        "props_off_ros_adapter.py",
        "stage2b_props_off_validation.py",
        "motor_evidence.py",
    ):
        assert (program_snapshot / source_name).is_file()

    conflicting_dir = tmp_path / "conflicting"
    conflicting_dir.mkdir()
    conflicting = conflicting_dir / snapshot.name
    conflicting.write_text("different props-off identity\n", encoding="utf-8")
    with pytest.raises(FileExistsError, match="snapshot differs"):
        _copy_consistently(conflicting, snapshot)


def test_manifest_requires_metadata_and_nonzero_required_but_not_other_commands(tmp_path):
    bag = tmp_path / "rosbag2"
    configured = [
        "/poses", "/nokov1/cmd_full_state", "/nokov2/cmd_full_state"
    ]
    required = ["/poses", "/nokov1/cmd_full_state"]

    absent = manifest_from_bag(
        bag, configured, "sqlite3", required_topics=required
    )
    assert absent["start_time"] is None
    assert absent["metadata_exists"] is False
    assert absent["complete"] is False
    assert absent["missing_required_topics"] == required

    bag.mkdir()
    (bag / "rosbag2_0.db3").write_bytes(b"stage2b")
    metadata = {
        "rosbag2_bagfile_information": {
            "storage_identifier": "sqlite3",
            "topics_with_message_count": [
                {"topic_metadata": {"name": "/poses"}, "message_count": 5},
                {
                    "topic_metadata": {"name": "/nokov1/cmd_full_state"},
                    "message_count": 3,
                },
                {
                    "topic_metadata": {"name": "/nokov2/cmd_full_state"},
                    "message_count": 0,
                },
            ],
        }
    }
    (bag / "metadata.yaml").write_text(
        yaml.safe_dump(metadata), encoding="utf-8"
    )
    complete = manifest_from_bag(
        bag, configured, "sqlite3", required_topics=required
    )
    assert complete["zero_message_configured_topics"] == [
        "/nokov2/cmd_full_state"
    ]
    assert complete["zero_message_required_topics"] == []
    assert complete["complete"] is True


def test_terminal_manifest_state_requires_zero_rc_and_complete():
    assert final_manifest_state(0, True) == "finished"
    assert final_manifest_state(0, False) == "incomplete"
    assert final_manifest_state(2, True) == "failed"
    assert final_manifest_state(None, True) == "failed"


def test_trial_rosbag_lock_is_exclusive_and_cleaned(tmp_path):
    with exclusive_trial_rosbag_lock(tmp_path) as lock_path:
        assert lock_path.is_file()
        with pytest.raises(FileExistsError, match="owns trial lock"):
            with exclusive_trial_rosbag_lock(tmp_path):
                raise AssertionError("second recorder acquired the same lock")
    assert not lock_path.exists()


@pytest.mark.parametrize("sidecar_name", BAG_RUN_SIDECARS)
def test_existing_bag_sidecar_refuses_trial_reuse(tmp_path, sidecar_name):
    sidecar = tmp_path / sidecar_name
    sidecar.write_text("belongs to an earlier bag run\n", encoding="utf-8")
    assert existing_bag_run_sidecars(tmp_path) == [sidecar]
    with pytest.raises(FileExistsError, match="Refusing to reuse"):
        require_unused_bag_run_sidecars(tmp_path)


def test_storage_readiness_requires_storage_file_not_only_directory(tmp_path):
    bag = tmp_path / "rosbag2"
    bag.mkdir()
    (bag / "metadata.yaml").write_text("{}\n", encoding="utf-8")
    assert rosbag_storage_files(bag, "sqlite3") == []
    storage = bag / "rosbag2_0.db3"
    storage.write_bytes(b"stage2b")
    assert rosbag_storage_files(bag, "sqlite3") == [storage]


def test_wait_for_rosbag_ready_requires_live_process_and_storage(tmp_path):
    class FakeProcess:
        def __init__(self, return_code):
            self.return_code = return_code

        def poll(self):
            return self.return_code

    bag = tmp_path / "rosbag2"
    bag.mkdir()
    storage = bag / "rosbag2_0.db3"
    storage.write_bytes(b"stage2b")
    assert wait_for_rosbag_ready(
        FakeProcess(None),
        bag,
        "sqlite3",
        timeout_s=0.1,
        poll_interval_s=0.01,
    ) == [storage]

    storage.unlink()
    with pytest.raises(RuntimeError, match="exited with code 3"):
        wait_for_rosbag_ready(
            FakeProcess(3),
            bag,
            "sqlite3",
            timeout_s=0.1,
            poll_interval_s=0.01,
        )


def test_full_state_validation_rejects_nonfinite_nonunit_and_crtp_overflow():
    message = FullState()
    message.pose.orientation.w = 1.0
    validate_full_state_message(message)
    message.pose.position.x = float("nan")
    try:
        validate_full_state_message(message)
        raise AssertionError("NaN was accepted")
    except ValueError as exc:
        assert "finite" in str(exc)
    message.pose.position.x = 0.0
    message.pose.orientation.w = 0.5
    try:
        validate_full_state_message(message)
        raise AssertionError("non-unit quaternion was accepted")
    except ValueError as exc:
        assert "unit length" in str(exc)
    message.pose.orientation.w = 1.0
    message.acc.x = 40.0
    try:
        validate_full_state_message(message)
        raise AssertionError("CRTP overflow was accepted")
    except ValueError as exc:
        assert "int16" in str(exc)


def test_reference_sample_maps_to_full_state_xyzw_and_header():
    sample = generate_reference(
        ProfileConfig(sample_rate_hz=50.0),
        initial_position=(1.0, 2.0, 0.8),
        orientation=(0.0, 0.0, 0.5, 0.8660254037844386),
    ).sample_at(4.0)
    message = reference_sample_to_full_state(
        sample, header_stamp_sec=12.345678901, frame_id="world"
    )
    assert message.header.stamp.sec == 12
    assert abs(message.header.stamp.nanosec - 345678901) <= 1
    assert message.header.frame_id == "world"
    assert message.pose.position.x == sample.position[0]
    assert message.twist.linear.x == sample.velocity[0]
    assert message.acc.x == sample.acceleration[0]
    assert message.pose.orientation.z == sample.orientation[2]
    assert message.pose.orientation.w == sample.orientation[3]
