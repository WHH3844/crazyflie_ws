from dataclasses import replace
import csv
import json
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import yaml

from hover_tests.identification.disarmed_log_stability import (
    LinkSample,
    QueueSample,
    StabilityPolicy,
    StatusSample,
    StreamSample,
    analyze_disarmed_stability,
    policy_from_config,
    profile_from_config,
    synthetic_nominal_report,
)
from hover_tests.identification.disarmed_log_stability_ros import (
    EXPECTED_LOGGING_SERVER_PARAMETERS,
    SubscriptionOnlyObserver,
    _write_sample_csv,
    _logging_graph_ready,
    _reject_historical_trial_path,
    _validate_profile_files,
)


PACKAGE_ROOT = Path(__file__).resolve().parents[3]
CONFIG = PACKAGE_ROOT / "crazyflie_transport/config/cmd_full_state_identification.yaml"
WRAPPER = PACKAGE_ROOT / "crazyflie_transport/hover_tests/stage2b_disarmed_log_stability.py"
ADAPTER = PACKAGE_ROOT / "crazyflie_transport/hover_tests/identification/disarmed_log_stability_ros.py"


def _evidence(require_motor=True):
    policy = StabilityPolicy(duration_s=10.0, warmup_s=1.0)
    start, end = 100.0, 110.0
    pose = [StreamSample(start + i / 10.0) for i in range(101)]
    status = [
        StatusSample(
            start + i, 0x0001, 4.0, 0,
            rssi=40,
            num_rx_broadcast=0,
            num_tx_broadcast=0,
            num_rx_unicast=98,
            num_tx_unicast=100,
            latency_unicast_ms=5,
        )
        for i in range(11)
    ]
    link = [
        LinkSample(
            start + i, 100, 98,
            sent_ping_count=88,
            receive_count=12,
        )
        for i in range(11)
    ]
    queue = [QueueSample(start + i / 20.0, 0, 0) for i in range(201)]
    motor = [
        StreamSample(
            start + i / 10.0,
            firmware_timestamp_ms=20_000 + i * 100,
            value_count=8,
            actual_outputs_all_zero=True,
        )
        for i in range(101)
    ] if require_motor else []
    return {
        "profile": "motor_no_mocap" if require_motor else "baseline_no_mocap",
        "policy": policy,
        "start_monotonic_s": start,
        "end_monotonic_s": end,
        "pose_samples": pose,
        "status_samples": status,
        "link_samples": link,
        "queue_samples": queue,
        "motor_samples": motor,
        "require_motor_outputs": require_motor,
    }


def _mocap_evidence():
    evidence = _evidence(True)
    reference = (1.0, 2.0, 0.5)
    evidence["profile"] = "motor_broadcast_mocap"
    evidence["require_mocap"] = True
    evidence["pose_samples"] = [
        replace(sample, position_xyz=reference)
        for sample in evidence["pose_samples"]
    ]
    evidence["mocap_samples"] = [
        StreamSample(100.0 + index / 100.0, position_xyz=reference)
        for index in range(1001)
    ]
    evidence["status_samples"] = [
        replace(sample, num_rx_broadcast=95, num_tx_broadcast=100)
        for sample in evidence["status_samples"]
    ]
    return evidence


def test_nominal_motor_and_baseline_profiles_are_scope_limited():
    for require_motor in (False, True):
        report = analyze_disarmed_stability(**_evidence(require_motor))
        assert report.passed is True
        assert report.props_off_released is False
        assert report.b001_released is False
        assert report.firmware_reset_detection_available is require_motor


def test_synthetic_default_contract_passes():
    report = synthetic_nominal_report()
    assert report.passed is True
    assert report.sample_counts["motor"] > 0


def test_mocap_layer_requires_raw_stream_broadcast_delivery_and_position_match():
    nominal = analyze_disarmed_stability(**_mocap_evidence())
    assert nominal.passed is True
    assert nominal.sample_counts["mocap"] >= 800
    assert nominal.minimum_broadcast_receive_rate == 0.95
    assert nominal.maximum_raw_onboard_position_error_m == 0.0

    missing = _mocap_evidence()
    missing["mocap_samples"] = missing["mocap_samples"][:20]
    report = analyze_disarmed_stability(**missing)
    assert report.passed is False
    assert any("mocap sample count" in failure for failure in report.failures)

    low_delivery = _mocap_evidence()
    statuses = list(low_delivery["status_samples"])
    statuses[5] = replace(
        statuses[5], num_rx_broadcast=79, num_tx_broadcast=100
    )
    low_delivery["status_samples"] = statuses
    report = analyze_disarmed_stability(**low_delivery)
    assert report.passed is False
    assert any("broadcast receive rate" in failure for failure in report.failures)

    divergent = _mocap_evidence()
    divergent["pose_samples"] = [
        replace(sample, position_xyz=(1.2, 2.0, 0.5))
        for sample in divergent["pose_samples"]
    ]
    report = analyze_disarmed_stability(**divergent)
    assert report.passed is False
    assert any("raw/onboard position error" in failure for failure in report.failures)


def test_motor_timestamp_regression_is_a_reset_failure():
    evidence = _evidence(True)
    samples = list(evidence["motor_samples"])
    samples[50] = replace(samples[50], firmware_timestamp_ms=1)
    evidence["motor_samples"] = samples
    report = analyze_disarmed_stability(**evidence)
    assert report.passed is False
    assert any("reset suspected" in failure for failure in report.failures)


def test_armed_status_and_unknown_firmware_bits_fail_closed():
    evidence = _evidence(False)
    statuses = list(evidence["status_samples"])
    statuses[5] = replace(statuses[5], supervisor_info=0x0802)
    evidence["status_samples"] = statuses
    report = analyze_disarmed_stability(**evidence)
    assert report.passed is False
    assert any("became armed" in failure for failure in report.failures)
    assert any("outside audited mask" in failure for failure in report.failures)


def test_low_ack_rate_and_nonzero_final_queue_fail():
    evidence = _evidence(False)
    evidence["link_samples"] = [
        LinkSample(
            100.0 + i, 100, 50,
            sent_ping_count=88,
            receive_count=12,
        )
        for i in range(11)
    ]
    queues = list(evidence["queue_samples"])
    queues[-3:] = [
        replace(sample, queue_depth=1, outstanding_count=1)
        for sample in queues[-3:]
    ]
    evidence["queue_samples"] = queues
    report = analyze_disarmed_stability(**evidence)
    assert report.passed is False
    assert any("ACK rate" in failure for failure in report.failures)
    assert any("final queue" in failure for failure in report.failures)


def test_one_bad_ack_window_cannot_be_hidden_by_good_aggregate_rate():
    evidence = _evidence(False)
    links = list(evidence["link_samples"])
    links[5] = replace(links[5], sent_count=100, ack_count=79)
    evidence["link_samples"] = links
    report = analyze_disarmed_stability(**evidence)
    assert report.aggregate_ack_rate > 0.80
    assert report.minimum_window_ack_rate == 0.79
    assert report.below_threshold_ack_windows == 1
    assert report.passed is False
    assert any("per-window" in failure for failure in report.failures)


def test_missing_link_or_status_radio_diagnostics_fail_closed():
    evidence = _evidence(False)
    links = list(evidence["link_samples"])
    links[5] = replace(links[5], sent_ping_count=None)
    evidence["link_samples"] = links
    statuses = list(evidence["status_samples"])
    statuses[5] = replace(statuses[5], latency_unicast_ms=None)
    evidence["status_samples"] = statuses
    report = analyze_disarmed_stability(**evidence)
    assert report.passed is False
    assert any("link statistics" in failure for failure in report.failures)
    assert any("status radio diagnostics" in failure for failure in report.failures)


def test_live_callbacks_and_csv_preserve_radio_diagnostics(tmp_path):
    observer = object.__new__(SubscriptionOnlyObserver)
    observer.expected_uri = "radio://0/80/2M/E7E7E7E701"
    observer.pose_samples = []
    observer.status_samples = []
    observer.link_samples = []
    observer.queue_samples = []
    observer.motor_samples = []
    observer.mocap_samples = []
    observer.now = lambda: 123.5
    observer._status_callback(SimpleNamespace(
        supervisor_info=1,
        battery_voltage=4.1,
        pm_state=0,
        rssi=47,
        num_rx_broadcast=3,
        num_tx_broadcast=4,
        num_rx_unicast=90,
        num_tx_unicast=100,
        latency_unicast=27,
    ))
    observer._link_callback(SimpleNamespace(stats=[SimpleNamespace(
        uri=observer.expected_uri,
        sent_count=96,
        sent_ping_count=84,
        receive_count=11,
        ack_count=87,
    )]))
    output = tmp_path / "samples.csv"
    _write_sample_csv(output, observer)
    rows = list(csv.DictReader(output.open(encoding="utf-8")))
    status = next(row for row in rows if row["kind"] == "status")
    link = next(row for row in rows if row["kind"] == "link")
    assert status["rssi"] == "47"
    assert status["latency_unicast_ms"] == "27"
    assert link["link_sent_ping_count"] == "84"
    assert link["link_receive_count"] == "11"


def test_missing_or_gapped_motor_stream_fails_when_required():
    evidence = _evidence(True)
    evidence["motor_samples"] = evidence["motor_samples"][:20]
    report = analyze_disarmed_stability(**evidence)
    assert report.passed is False
    assert any("motor sample count" in failure for failure in report.failures)
    assert any("motor maximum gap" in failure for failure in report.failures)


def test_baseline_rejects_unexpected_motor_block():
    evidence = _evidence(False)
    evidence["motor_samples"] = [
        StreamSample(
            105.0,
            firmware_timestamp_ms=1000,
            value_count=8,
            actual_outputs_all_zero=True,
        )
    ]
    report = analyze_disarmed_stability(**evidence)
    assert report.passed is False
    assert any("unexpectedly received motor" in failure for failure in report.failures)


def test_invalid_policy_is_rejected():
    try:
        StabilityPolicy(warmup_s=60.0)
    except ValueError as error:
        assert "warmup_s" in str(error)
    else:
        raise AssertionError("invalid warmup was accepted")


def test_current_config_has_three_exact_layered_profiles():
    config = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))
    policy = policy_from_config(config)
    assert policy.duration_s == 60.0
    assert policy.minimum_ack_rate == 0.80
    baseline = profile_from_config(
        config, "baseline_no_mocap", package_root=PACKAGE_ROOT
    )
    motor = profile_from_config(
        config, "motor_no_mocap", package_root=PACKAGE_ROOT
    )
    mocap = profile_from_config(
        config, "motor_broadcast_mocap", package_root=PACKAGE_ROOT
    )
    assert baseline["require_motor_outputs"] is False
    assert baseline["mocap_enabled"] is False
    assert motor["require_motor_outputs"] is True
    assert motor["mocap_enabled"] is False
    assert mocap["require_motor_outputs"] is True
    assert mocap["mocap_enabled"] is True
    files = _validate_profile_files(config, baseline)
    assert files["crazyflies_yaml_file"].endswith(
        "stage2b_nokov1_logging_baseline_crazyflies.yaml"
    )
    assert files["server_safety_yaml_file"].endswith(
        "stage2b_logging_stability_server.yaml"
    )


def test_stability_policy_rejects_python_bool_numeric_coercion():
    config = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))
    config["disarmed_logging_stability"]["maximum_queue_depth"] = True
    try:
        policy_from_config(config)
    except ValueError as error:
        assert "maximum_queue_depth" in str(error)
    else:
        raise AssertionError("boolean queue limit was accepted as integer one")


def test_logging_profiles_and_overlay_keep_control_disabled():
    baseline = yaml.safe_load(
        (PACKAGE_ROOT / "crazyflie_transport/config/stage2b_nokov1_logging_baseline_crazyflies.yaml").read_text(encoding="utf-8")
    )
    motor = yaml.safe_load(
        (PACKAGE_ROOT / "crazyflie_transport/config/stage2b_nokov1_logging_motor_crazyflies.yaml").read_text(encoding="utf-8")
    )
    overlay = yaml.safe_load(
        (PACKAGE_ROOT / "crazyflie_transport/config/stage2b_logging_stability_server.yaml").read_text(encoding="utf-8")
    )["/crazyflie_server"]["ros__parameters"]
    assert set(baseline["robots"]) == {"nokov1"}
    assert set(motor["robots"]) == {"nokov1"}
    assert "custom_topics" not in baseline["all"]["firmware_logging"]
    assert set(motor["all"]["firmware_logging"]["custom_topics"]) == {
        "motor_outputs"
    }
    assert overlay["safety"]["enable_broadcast_control"] is False
    assert overlay["safety"]["require_exact_full_state_ack"] is True
    assert overlay["safety"]["use_unicast_external_pose"] is False


def test_live_observer_source_has_no_control_entity_or_arm_import():
    source = ADAPTER.read_text(encoding="utf-8")
    assert "create_publisher(" not in source
    assert "create_client(" not in source
    assert "call_arm" not in source
    assert "NotifySetpointsStop" not in source
    assert "from crazyflie_interfaces.srv" not in source
    assert "from rclpy.qos import qos_profile_sensor_data" in source
    assert "self._mocap_callback,\n                    qos_profile_sensor_data," in source


def test_real_wrapper_dry_run_writes_scope_limited_evidence(tmp_path):
    output = tmp_path / "dryrun"
    result = subprocess.run(
        [
            sys.executable,
            str(WRAPPER),
            "--dry-run",
            "--profile",
            "motor_no_mocap",
            "--output-dir",
            str(output),
        ],
        text=True,
        capture_output=True,
        check=False,
    )
    assert result.returncode == 0, result.stderr
    assert "No ROS node, radio, publisher, service client, arm" in result.stdout
    summary = json.loads(
        (output / "disarmed_log_stability_summary.json").read_text(encoding="utf-8")
    )
    assert summary["hardware_io"] is False
    assert summary["report"]["passed"] is True
    assert summary["report"]["props_off_released"] is False
    assert summary["report"]["b001_released"] is False


def test_historical_trial_009_is_never_an_output_target(tmp_path):
    try:
        _reject_historical_trial_path(tmp_path / "payload_001" / "trial_009")
    except ValueError as error:
        assert "never target trial_009" in str(error)
    else:
        raise AssertionError("trial_009 output path was accepted")


def _ready_logging_graph():
    return {
        "selected_robot": "nokov1",
        "topics": {
            "nokov1": {
                "topic": "/nokov1/cmd_full_state",
                "present": True,
                "type_matches": True,
            }
        },
        "server_parameters": {
            name: {
                "value": value,
                "present": True,
                "read_only": True,
            }
            for name, value in EXPECTED_LOGGING_SERVER_PARAMETERS.items()
        },
        "robot_inventory": {
            name: {"isolation_matches": True}
            for name in ("nokov1", "nokov2", "nokov3")
        },
        "live_firmware_readback": {
            name: {"matches": True, "read_only": True}
            for name in (
                "stabilizer.controller", "firmware.revision0",
                "firmware.revision1", "firmware.modified",
                "cpu.id0", "cpu.id1", "cpu.id2",
            )
        },
    }


def test_logging_graph_requires_broadcast_pose_overlay_and_read_only_values():
    graph = _ready_logging_graph()
    assert _logging_graph_ready(graph, "nokov1") is True
    graph["server_parameters"]["safety.use_unicast_external_pose"]["value"] = True
    assert _logging_graph_ready(graph, "nokov1") is False
    graph = _ready_logging_graph()
    graph["live_firmware_readback"]["firmware.revision1"]["read_only"] = False
    assert _logging_graph_ready(graph, "nokov1") is False


class _Endpoint:
    def __init__(self, name):
        self.node_name = name.strip("/")
        self.node_namespace = "/"


class _GraphNode:
    def __init__(self, providers):
        self.providers = providers

    def get_publishers_info_by_topic(self, topic):
        return [_Endpoint(name) for name in self.providers.get(topic, ())]

    def get_node_names_and_namespaces(self):
        return [("crazyflie_server", "/")]


def _observer_for_graph(providers, require_motor):
    observer = object.__new__(SubscriptionOnlyObserver)
    observer.node = _GraphNode(providers)
    observer.robot_name = "nokov1"
    observer.require_motor_outputs = require_motor
    observer._topics = {
        "individual_poses": {"nokov1": "/nokov1/pose"},
        "status": {"nokov1": "/nokov1/status"},
        "connection_statistics": {"nokov1": "/nokov1/connection_statistics"},
        "outgoing_queue_depth": {"nokov1": "/nokov1/outgoing_queue_depth"},
        "outgoing_outstanding_count": {
            "nokov1": "/nokov1/outgoing_outstanding_count"
        },
        "motor_outputs": {"nokov1": "/nokov1/motor_outputs"},
    }
    return observer


def test_live_endpoint_gate_rejects_control_publisher_and_wrong_motor_layer():
    telemetry = {
        topic: ("/crazyflie_server",)
        for topic in (
            "/nokov1/pose", "/nokov1/status",
            "/nokov1/connection_statistics", "/nokov1/outgoing_queue_depth",
            "/nokov1/outgoing_outstanding_count",
        )
    }
    baseline = _observer_for_graph(telemetry, False)
    assert baseline.control_publishers_absent()[0] is True
    assert baseline.graph_shape(mocap_enabled=False)[0] is True

    telemetry["/nokov1/cmd_full_state"] = ("/external_controller",)
    assert baseline.control_publishers_absent()[0] is False
    del telemetry["/nokov1/cmd_full_state"]
    telemetry["/nokov1/motor_outputs"] = ("/crazyflie_server",)
    assert baseline.graph_shape(mocap_enabled=False)[0] is False


def test_motor_mocap_layer_requires_exact_server_and_mocap_publishers():
    providers = {
        topic: ("/crazyflie_server",)
        for topic in (
            "/nokov1/pose", "/nokov1/status", "/nokov1/motor_outputs",
            "/nokov1/connection_statistics", "/nokov1/outgoing_queue_depth",
            "/nokov1/outgoing_outstanding_count",
        )
    }
    providers["/poses"] = ("/motion_capture_tracking",)
    observer = _observer_for_graph(providers, True)
    assert observer.graph_shape(mocap_enabled=True)[0] is True
    providers["/poses"] = ("/motion_capture_tracking_node",)
    assert observer.graph_shape(mocap_enabled=True)[0] is False
    providers["/poses"] = ("/wrong_pose_source",)
    assert observer.graph_shape(mocap_enabled=True)[0] is False
