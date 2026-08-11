import copy
import math
import sys
from pathlib import Path

import pytest
import yaml
from crazyflie_interfaces.msg import LogDataGeneric


HOVER_TESTS = Path(__file__).resolve().parents[1]
PACKAGE_ROOT = HOVER_TESTS.parent
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))

from hover_tests.recording.motor_evidence import (
    MOTOR_DIAGNOSTIC_VARIABLES,
    MOTOR_LOG_FREQUENCY_HZ,
    MOTOR_LOG_PAYLOAD_BYTES,
    MOTOR_LOG_VARIABLES,
    MOTOR_ZERO_GATE_VARIABLES,
    MotorEvidenceCollector,
    decode_motor_log_sample,
    load_motor_evidence_contract,
    validate_motor_logging_yaml,
)
from hover_tests.recording.stage2b_recorder import (
    MOTOR_OUTPUT_FIELDS,
    Stage2BRecorder,
)
from hover_tests.recording.transport_experiment_recorder import (
    load_experiment_config,
)


CONFIG = PACKAGE_ROOT / "config" / "cmd_full_state_identification.yaml"


def _contract(robot_name="nokov1"):
    return load_motor_evidence_contract(
        load_experiment_config(CONFIG), robot_name
    )


def test_motor_contract_is_exact_selected_and_fits_one_log_block():
    contract = _contract("nokov2")
    assert contract["robot_name"] == "nokov2"
    assert contract["topic"] == "/nokov2/motor_outputs"
    assert contract["frequency_hz"] == MOTOR_LOG_FREQUENCY_HZ == 10
    assert contract["variables_in_value_order"] == list(MOTOR_LOG_VARIABLES)
    assert contract["zero_gate_variables"] == list(MOTOR_ZERO_GATE_VARIABLES)
    assert contract["diagnostic_only_variables"] == list(
        MOTOR_DIAGNOSTIC_VARIABLES
    )
    assert contract["payload_bytes"] == MOTOR_LOG_PAYLOAD_BYTES == 24
    assert contract["required_value_count"] == 8
    assert contract["zero_confirmation_samples"] == 5
    assert set(MOTOR_OUTPUT_FIELDS).issuperset(
        {
            "motor_m1", "motor_m2", "motor_m3", "motor_m4",
            "motor_m1req", "motor_m2req", "motor_m3req", "motor_m4req",
            "actual_outputs_all_zero", "requested_outputs_all_zero",
        }
    )


def test_motor_yaml_rejects_wrong_order_frequency_and_multi_robot():
    path = PACKAGE_ROOT / "config" / "stage2b_nokov1_crazyflies.yaml"
    content = yaml.safe_load(path.read_text(encoding="utf-8"))

    wrong_order = copy.deepcopy(content)
    variables = wrong_order["all"]["firmware_logging"]["custom_topics"][
        "motor_outputs"
    ]["vars"]
    variables[0], variables[1] = variables[1], variables[0]
    with pytest.raises(ValueError, match="preserve the audited value order"):
        validate_motor_logging_yaml(
            wrong_order, "nokov1", source_label="wrong_order.yaml"
        )

    wrong_frequency = copy.deepcopy(content)
    wrong_frequency["all"]["firmware_logging"]["custom_topics"][
        "motor_outputs"
    ]["frequency"] = 5
    with pytest.raises(ValueError, match="frequency.*integer 10"):
        validate_motor_logging_yaml(
            wrong_frequency, "nokov1", source_label="wrong_frequency.yaml"
        )

    multi_robot = copy.deepcopy(content)
    multi_robot["robots"]["nokov2"] = copy.deepcopy(
        multi_robot["robots"]["nokov1"]
    )
    with pytest.raises(ValueError, match="select only nokov1"):
        validate_motor_logging_yaml(
            multi_robot, "nokov1", source_label="multi_robot.yaml"
        )


def test_decode_is_fail_closed_for_missing_nonfinite_or_wrong_identity():
    contract = _contract()
    missing = decode_motor_log_sample(
        contract,
        local_sequence=1,
        robot_name="nokov1",
        topic=contract["topic"],
        receive_ros_sec=1.0,
        receive_monotonic_sec=1.0,
        firmware_timestamp_ms=100,
        values=[0.0] * 7,
    )
    assert missing.valid is False
    assert missing.actual_outputs_all_zero is False
    assert "value count" in missing.error

    nonfinite = decode_motor_log_sample(
        contract,
        local_sequence=2,
        robot_name="nokov1",
        topic=contract["topic"],
        receive_ros_sec=1.1,
        receive_monotonic_sec=1.1,
        firmware_timestamp_ms=200,
        values=[0.0, 0.0, math.nan, 0.0, 0.0, 0.0, 0.0, 0.0],
    )
    assert nonfinite.valid is False
    assert nonfinite.actual_outputs_all_zero is False

    wrong_robot = decode_motor_log_sample(
        contract,
        local_sequence=3,
        robot_name="nokov2",
        topic=contract["topic"],
        receive_ros_sec=1.2,
        receive_monotonic_sec=1.2,
        firmware_timestamp_ms=300,
        values=[0.0] * 8,
    )
    assert wrong_robot.valid is False
    assert "robot does not match" in wrong_robot.error


def test_zero_gate_uses_actual_outputs_and_treats_request_values_as_diagnostic():
    collector = MotorEvidenceCollector(_contract())
    collector.append_values(
        firmware_timestamp_ms=100,
        values=[0.0] * 8,
        receive_ros_sec=0.9,
        receive_monotonic_sec=0.9,
    )
    marker = collector.mark_request(1.0)

    # This sample is post-request but deliberately inside the 200 ms guard.
    collector.append_values(
        firmware_timestamp_ms=200,
        values=[0.0] * 8,
        receive_ros_sec=1.1,
        receive_monotonic_sec=1.1,
    )
    for index in range(5):
        receive = 1.21 + index * 0.10
        # m1req..m4req may retain stale nonzero controller requests after
        # motorsStop(); they are captured but must not reject actual-zero proof.
        collector.append_values(
            firmware_timestamp_ms=300 + index * 100,
            values=[0.0, 0.0, 0.0, 0.0, 1200.0, -50.0, 4.0, 8.0],
            receive_ros_sec=receive,
            receive_monotonic_sec=receive,
        )
    report = collector.zero_report(marker, now_monotonic_sec=1.62)
    assert report.passed is True
    assert report.confirmed_local_sequences == (3, 4, 5, 6, 7)
    assert report.confirmed_firmware_timestamps_ms == (300, 400, 500, 600, 700)
    assert report.nonzero_actual_sample_count_after_marker == 0
    assert report.nonzero_requested_diagnostic_count_after_marker == 5


def test_zero_window_missing_nonzero_duplicate_and_stale_are_fail_closed():
    contract = _contract()
    collector = MotorEvidenceCollector(contract)
    marker = collector.mark_request(2.0)
    missing = collector.zero_report(marker, now_monotonic_sec=2.3)
    assert missing.passed is False
    assert missing.reason == "no post-request motor samples"

    for index, timestamp in enumerate((300, 400, 400, 500, 600), start=0):
        receive = 2.21 + index * 0.10
        values = [0.0] * 8
        if index == 0:
            values[0] = 1.0
        collector.append_values(
            firmware_timestamp_ms=timestamp,
            values=values,
            receive_ros_sec=receive,
            receive_monotonic_sec=receive,
        )
    duplicate = collector.zero_report(marker, now_monotonic_sec=2.62)
    assert duplicate.passed is False
    assert "insufficient consecutive distinct" in duplicate.reason
    assert duplicate.nonzero_actual_sample_count_after_marker == 1

    # Four additional distinct zero samples make the latest run long enough.
    for index, timestamp in enumerate((700, 800, 900, 1000), start=0):
        receive = 2.71 + index * 0.10
        collector.append_values(
            firmware_timestamp_ms=timestamp,
            values=[0.0] * 8,
            receive_ros_sec=receive,
            receive_monotonic_sec=receive,
        )
    stale = collector.zero_report(marker, now_monotonic_sec=3.50)
    assert stale.passed is False
    assert stale.reason == "latest motor sample is stale"


def test_stage2b_recorder_subscribes_to_selected_motor_topic_only(tmp_path):
    class FakeNow:
        nanoseconds = 1_000_000_000

    class FakeClock:
        def now(self):
            return FakeNow()

    class FakePublisher:
        def __init__(self):
            self.messages = []

        def publish(self, message):
            self.messages.append(message)

    class FakeNode:
        def __init__(self):
            self.subscriptions = []

        def create_publisher(self, *args):
            return FakePublisher()

        def create_subscription(self, message_type, topic, callback, qos):
            subscription = (message_type, topic, callback, qos)
            self.subscriptions.append(subscription)
            return subscription

        def create_timer(self, period, callback):
            return (period, callback)

        def get_clock(self):
            return FakeClock()

        def get_topic_names_and_types(self):
            return []

    node = FakeNode()
    config = load_experiment_config(CONFIG)
    recorder = Stage2BRecorder(
        node,
        config,
        CONFIG,
        "props_off_unit",
        "selected_motor_only",
        "nokov3",
        output_dir=tmp_path / "trial",
    )
    try:
        motor_subscriptions = [
            (message_type, topic)
            for message_type, topic, _callback, _qos in node.subscriptions
            if message_type is LogDataGeneric
        ]
        assert motor_subscriptions == [
            (LogDataGeneric, "/nokov3/motor_outputs")
        ]
    finally:
        recorder.close()
