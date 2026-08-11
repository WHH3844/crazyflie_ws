import shutil
import subprocess
import sys
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[2]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))

from hover_tests.identification import props_off_ros_adapter as adapter
from hover_tests.identification.low_level_landing import StatusSample
from hover_tests.identification.props_off_harness import (
    QueueDrainObservation,
)
from hover_tests.recording.motor_evidence import (
    MotorEvidenceMarker,
    MotorLogSample,
    MotorZeroEvidenceReport,
    load_motor_evidence_contract,
)


CONFIG_PATH = PACKAGE_ROOT / "config" / "cmd_full_state_identification.yaml"


def _config():
    return yaml.safe_load(CONFIG_PATH.read_text(encoding="utf-8"))


def _policy():
    return adapter.load_props_off_policy(_config())


def _pose(sequence, timestamp, robot="nokov1", x=0.2):
    return adapter.PoseObservation(
        sequence,
        robot,
        timestamp,
        (x, -0.1, 0.08),
        (0.0, 0.0, 0.0, 1.0),
    )


def _individual_pose(sequence, timestamp, x=0.2):
    return adapter.IndividualPoseObservation(
        sequence,
        timestamp,
        (x, -0.1, 0.08),
        (0.0, 0.0, 0.0, 1.0),
    )


def _status(sequence, timestamp, *, info=adapter.CAN_BE_ARMED, battery=4.0):
    return adapter.StatusObservation(
        sample_id=sequence,
        receive_monotonic_s=timestamp,
        supervisor_info=info,
        battery_voltage=battery,
        pm_state=adapter.PM_STATE_BATTERY,
        rssi=40,
        num_rx_broadcast=1,
        num_tx_broadcast=1,
        num_rx_unicast=10,
        num_tx_unicast=10,
        latency_unicast=2,
    )


def _motor(sequence, timestamp, *, zero=True, requested_zero=False):
    actual = (0.0,) * 4 if zero else (100.0,) * 4
    requested = (0.0,) * 4 if requested_zero else (321.0,) * 4
    return MotorLogSample(
        local_sequence=sequence,
        robot_name="nokov1",
        topic="/nokov1/motor_outputs",
        receive_ros_sec=timestamp,
        receive_monotonic_sec=timestamp,
        firmware_timestamp_ms=sequence * 100,
        values=actual + requested,
        valid=True,
        actual_outputs_all_zero=zero,
        requested_outputs_all_zero=requested_zero,
        error="",
    )


def _queue(sequence, timestamp, *, depth=0, outstanding=0):
    return QueueDrainObservation(
        sample_id=f"queue-{sequence}",
        robot_name="nokov1",
        timestamp_s=timestamp,
        queue_depth=depth,
        outstanding_count=outstanding,
        valid=True,
    )


def _connection(sequence, timestamp, *, uri="radio://0/80/2M/E7E7E7E701"):
    return adapter.ConnectionObservation(
        sample_id=sequence,
        receive_monotonic_s=timestamp,
        uris=(uri,),
        sent_count=100,
        ack_count=95,
        receive_count=95,
        enqueued_count=102,
    )


def _preflight_inputs(now=10.0, publisher_count=0):
    config = _config()
    topics = config["topics"]
    topic_types = adapter.required_topic_types_for_robot(config, "nokov1")
    service_types = {
        "/nokov1/arm": ("crazyflie_interfaces/srv/Arm",),
        "/nokov1/send_full_state": (
            "crazyflie_interfaces/srv/SendFullState",
        ),
        "/nokov1/notify_setpoints_stop": (
            "crazyflie_interfaces/srv/NotifySetpointsStop",
        ),
    }
    return adapter.PreflightInputs(
        graph={"ready": True},
        topic_types={name: (kind,) for name, kind in topic_types.items()},
        service_types=service_types,
        node_identities=(
            "/crazyflie_server",
            "/stage2b_props_off_nokov1",
            "/rosbag2_recorder",
            "/motion_capture",
        ),
        service_providers={
            "/nokov1/arm": ("/crazyflie_server",),
            "/nokov1/send_full_state": ("/crazyflie_server",),
            "/nokov1/notify_setpoints_stop": ("/crazyflie_server",),
        },
        topic_publisher_providers={
            topics["poses"]: ("/motion_capture",),
            topics["individual_poses"]["nokov1"]: ("/crazyflie_server",),
            topics["status"]["nokov1"]: ("/crazyflie_server",),
            topics["motor_outputs"]["nokov1"]: ("/crazyflie_server",),
            topics["connection_statistics"]["nokov1"]: (
                "/crazyflie_server",
            ),
            topics["outgoing_queue_depth"]["nokov1"]: (
                "/crazyflie_server",
            ),
            topics["outgoing_outstanding_count"]["nokov1"]: (
                "/crazyflie_server",
            ),
            topics["events"]: ("/stage2b_props_off_nokov1",),
            topics["commands"]: ("/stage2b_props_off_nokov1",),
        },
        command_subscription_providers=(
            "/crazyflie_server",
            "/stage2b_props_off_nokov1",
            "/rosbag2_recorder",
        ),
        recording_subscription_providers={
            topics["events"]: ("/rosbag2_recorder",),
            topics["commands"]: ("/rosbag2_recorder",),
        },
        adapter_node_identity="/stage2b_props_off_nokov1",
        endpoint_inventory_error="",
        publisher_counts={
            "/nokov1/cmd_full_state": publisher_count,
            "/all/cmd_full_state": 0,
            "/all/arm": 0,
        },
        poses=tuple(_pose(i, now - 0.19 + i * 0.01) for i in range(20)),
        individual_poses=tuple(
            _individual_pose(i, now - 0.08 + i * 0.02) for i in range(5)
        ),
        statuses=(
            _status(1, now - 1.0),
            _status(2, now - 0.05),
        ),
        motors=tuple(_motor(i, now - 0.5 + i * 0.1) for i in range(1, 6)),
        queues=tuple(_queue(i, now - 0.15 + i * 0.05) for i in range(3)),
        connections=(_connection(1, now - 0.05),),
        manifest={},
        manifest_path=Path("/tmp/not-used-by-monkeypatch.json"),
    )


def _passing_report(inputs, now=10.0):
    policy = _policy()
    return adapter.PreflightReport(
        passed=True,
        failures=(),
        hold_reference=adapter.build_hold_reference(
            inputs.poses,
            robot_name="nokov1",
            now_s=now,
            policy=policy,
        ),
        status=StatusSample("status-2", now - 0.05, adapter.CAN_BE_ARMED, True),
        motor=inputs.motors[-1],
        queue=inputs.queues[-1],
        connection=inputs.connections[-1],
        details={"passed": True},
    )


def test_import_has_no_rclpy_or_ros_side_effect():
    script = (
        "import sys; "
        f"sys.path.insert(0, {str(PACKAGE_ROOT)!r}); "
        "import hover_tests.identification.props_off_ros_adapter; "
        "print('rclpy' in sys.modules)"
    )
    result = subprocess.run(
        [sys.executable, "-c", script],
        check=True,
        text=True,
        capture_output=True,
    )
    assert result.stdout.strip() == "False"


def test_policy_keeps_props_off_execute_separate_from_b001():
    config = _config()
    policy = adapter.load_props_off_policy(config)
    assert policy["scope"] == "single_aircraft_props_off_only"
    assert policy["execute_enabled"] is True
    assert policy["radio_loss_hardware_injection_enabled"] is False
    assert config["experiment"]["execute_enabled"] is False
    assert adapter.harness_config_from_policy(policy, "nokov1").preflight_status_samples == 2


def test_hardware_execute_incident_latch_precedes_ros_and_runtime(
    monkeypatch, tmp_path, capsys
):
    def forbidden(*args, **kwargs):
        raise AssertionError("hardware setup must not run while incident latch is closed")

    blocked = _config()
    blocked["props_off_validation"]["execute_enabled"] = False
    blocked["props_off_validation"]["execute_block_reason"] = (
        "synthetic incident latch"
    )
    blocked_path = tmp_path / "blocked.yaml"
    blocked_path.write_text(yaml.safe_dump(blocked), encoding="utf-8")
    monkeypatch.setattr(adapter, "_live_static_validation", forbidden)
    code = adapter.main(
        [
            "--execute",
            "--config",
            str(blocked_path),
            "--robot",
            "nokov1",
            "--experiment-id",
            "stage2b_props_off_001",
            "--trial-id",
            "must_not_start",
        ],
        runtime_factory=forbidden,
    )
    output = capsys.readouterr().out
    assert code == 2
    assert "BLOCKED" in output
    assert "synthetic incident latch" in output
    assert "No ROS node, radio connection, publisher, or arm client" in output


def test_dry_run_failure_never_prints_passed(monkeypatch, tmp_path, capsys):
    destination = tmp_path / "evidence"
    monkeypatch.setattr(
        adapter,
        "write_dry_run_evidence",
        lambda *args, **kwargs: (
            destination,
            {"simulation": {"passed": False}},
        ),
    )
    code = adapter.main(
        [
            "--dry-run",
            "--config",
            str(CONFIG_PATH),
            "--output-dir",
            str(destination),
        ]
    )
    output = capsys.readouterr().out
    assert code == 2
    assert "FAILED" in output
    assert "dry-run passed" not in output.lower()


@pytest.mark.parametrize("robot", ("nokov1", "nokov2", "nokov3"))
def test_static_firmware_archive_and_selected_raw_file_are_exact(robot):
    report = adapter.validate_firmware_readback_evidence(_config(), robot)
    assert report["passed"], report["failures"]


def test_static_firmware_chain_fails_if_sha256sums_hash_changes(monkeypatch):
    original = adapter._sha256

    def injected(path):
        if Path(path).name == "SHA256SUMS":
            return "0" * 64
        return original(Path(path))

    monkeypatch.setattr(adapter, "_sha256", injected)
    report = adapter.validate_firmware_readback_evidence(_config(), "nokov1")
    assert not report["passed"]
    assert "firmware SHA256SUMS hash mismatch" in report["failures"]


def test_status_preflight_requires_two_distinct_samples_and_rejects_future():
    policy = _policy()
    with pytest.raises(ValueError, match="distinct"):
        adapter.assess_preflight_status_window(
            (_status(1, 9.0), _status(1, 9.5)), now_s=10.0, policy=policy
        )
    with pytest.raises(ValueError, match="stale"):
        adapter.status_sample_from_observation(
            _status(1, 10.01), now_s=10.0, policy=policy, allow_armed=False
        )


def test_armed_status_need_not_retain_can_be_armed_but_bad_bits_fail():
    policy = _policy()
    armed = adapter.status_sample_from_observation(
        _status(2, 10.0, info=adapter.IS_ARMED | 0x0008 | 0x0200),
        now_s=10.0,
        policy=policy,
        allow_armed=True,
    )
    assert armed.armed
    with pytest.raises(ValueError, match="tumbled"):
        adapter.status_sample_from_observation(
            _status(3, 10.0, info=adapter.CAN_BE_ARMED | adapter.IS_TUMBLED),
            now_s=10.0,
            policy=policy,
            allow_armed=False,
        )


def test_pose_gate_freezes_latest_raw_xyzw_and_rejects_nan_onboard():
    policy = _policy()
    samples = [_pose(i, 9.81 + i * 0.01, x=0.2 + i * 1e-5) for i in range(20)]
    hold = adapter.build_hold_reference(
        samples, robot_name="nokov1", now_s=10.0, policy=policy
    )
    assert hold.position == samples[-1].position
    assert hold.orientation_xyzw == samples[-1].orientation_xyzw
    onboard = [_individual_pose(i, 9.92 + i * 0.02) for i in range(5)]
    onboard[-1] = _individual_pose(4, 10.0, x=float("nan"))
    with pytest.raises(ValueError, match="non-finite"):
        adapter.assess_estimator_pose_chain(
            onboard,
            samples,
            now_s=10.0,
            robot_name="nokov1",
            policy=policy,
        )


def test_motor_gate_uses_actual_only_and_queue_ids_are_globally_distinct():
    contract = load_motor_evidence_contract(_config(), "nokov1")
    latest, report = adapter.assess_preflight_motor_window(
        [_motor(i, 9.5 + i * 0.1, requested_zero=False) for i in range(1, 6)],
        now_s=10.1,
        contract=contract,
    )
    assert latest.actual_outputs_all_zero
    assert report["requested_values_semantics"] == "diagnostic_only_may_be_stale"
    queues = (_queue(1, 9.9), _queue(2, 9.95), _queue(1, 10.0))
    with pytest.raises(ValueError, match="distinct"):
        adapter.assess_queue_zero_window(
            queues,
            now_s=10.0,
            robot_name="nokov1",
            policy=_policy(),
        )


def test_connection_gate_requires_exact_uri_and_ack_rate():
    with pytest.raises(ValueError, match="exactly selected URI"):
        adapter.assess_connection(
            [_connection(1, 10.0, uri="radio://wrong")],
            now_s=10.0,
            expected_uri="radio://0/80/2M/E7E7E7E701",
            policy=_policy(),
        )
    low = adapter.ConnectionObservation(1, 10.0, ("uri",), 100, 79, 90, 100)
    with pytest.raises(ValueError, match="ACK rate"):
        adapter.assess_connection(
            [low], now_s=10.0, expected_uri="uri", policy=_policy()
        )


def test_full_preflight_passes_then_external_command_publisher_blocks(monkeypatch):
    monkeypatch.setattr(
        adapter,
        "validate_props_off_recording_manifest",
        lambda *args, **kwargs: {"passed": True, "failures": []},
    )
    config = _config()
    policy = _policy()
    contract = load_motor_evidence_contract(config, "nokov1")
    inputs = _preflight_inputs()
    report = adapter.evaluate_live_preflight(
        config=config,
        config_path=CONFIG_PATH,
        policy=policy,
        robot_name="nokov1",
        experiment_id="exp",
        trial_id="trial",
        motor_contract=contract,
        inputs=inputs,
        now_s=10.0,
        firmware_report={"passed": True, "failures": []},
        check_process=False,
        graph_ready_fn=lambda graph: True,
    )
    assert report.passed, report.failures
    blocked = adapter.PreflightInputs(
        **{**inputs.__dict__, "publisher_counts": {**inputs.publisher_counts, "/nokov1/cmd_full_state": 1}}
    )
    report = adapter.evaluate_live_preflight(
        config=config,
        config_path=CONFIG_PATH,
        policy=policy,
        robot_name="nokov1",
        experiment_id="exp",
        trial_id="trial",
        motor_contract=contract,
        inputs=blocked,
        now_s=10.0,
        firmware_report={"passed": True, "failures": []},
        check_process=False,
        graph_ready_fn=lambda graph: True,
    )
    assert not report.passed
    assert any("publisher count must be 0" in failure for failure in report.failures)


@pytest.mark.parametrize(
    "changes, expected",
    (
        (
            {"node_identities": (
                "/crazyflie_server", "/crazyflie_server",
                "/stage2b_props_off_nokov1", "/rosbag2_recorder",
            )},
            "exactly one /crazyflie_server",
        ),
        (
            {"service_providers": {
                "/nokov1/arm": ("/crazyflie_server", "/stale_server"),
                "/nokov1/send_full_state": ("/crazyflie_server",),
                "/nokov1/notify_setpoints_stop": ("/crazyflie_server",),
            }},
            "/nokov1/arm must be provided exactly once",
        ),
        (
            {"command_subscription_providers": (
                "/crazyflie_server", "/stage2b_props_off_nokov1",
                "/rosbag2_recorder", "/stale_server",
            )},
            "must have exactly the audited server and adapter recorder",
        ),
        (
            {"endpoint_inventory_error": "injected graph failure"},
            "endpoint graph inventory failed",
        ),
        (
            {"recording_subscription_providers": {
                "/events": ("/not_rosbag",),
                "/commands": ("/rosbag2_recorder",),
            }},
            "must be subscribed exactly once by /rosbag2_recorder",
        ),
    ),
)
def test_endpoint_ownership_fails_closed(changes, expected):
    inputs = replace(_preflight_inputs(), **changes)
    report = adapter.assess_endpoint_ownership(
        config=_config(),
        robot_name="nokov1",
        node_identities=inputs.node_identities,
        service_providers=inputs.service_providers,
        topic_publisher_providers=inputs.topic_publisher_providers,
        command_subscription_providers=inputs.command_subscription_providers,
        recording_subscription_providers=inputs.recording_subscription_providers,
        adapter_node_identity=inputs.adapter_node_identity,
        inventory_error=inputs.endpoint_inventory_error,
    )
    assert report["passed"] is False
    assert any(expected in failure for failure in report["failures"])


def test_command_rosbag_subscription_is_required_only_after_publisher_exists():
    inputs = replace(
        _preflight_inputs(),
        command_subscription_providers=(
            "/crazyflie_server",
            "/stage2b_props_off_nokov1",
        ),
    )
    common = {
        "config": _config(),
        "robot_name": "nokov1",
        "node_identities": inputs.node_identities,
        "service_providers": inputs.service_providers,
        "topic_publisher_providers": inputs.topic_publisher_providers,
        "command_subscription_providers": inputs.command_subscription_providers,
        "recording_subscription_providers": (
            inputs.recording_subscription_providers
        ),
        "adapter_node_identity": inputs.adapter_node_identity,
        "inventory_error": inputs.endpoint_inventory_error,
    }
    assert adapter.assess_endpoint_ownership(**common)["passed"] is True
    report = adapter.assess_endpoint_ownership(
        **common, require_command_rosbag_subscription=True
    )
    assert report["passed"] is False


def test_runtime_endpoint_inventory_uses_provider_level_graph_apis():
    config = _config()
    topics = config["topics"]

    def info(identity):
        return SimpleNamespace(
            node_name=identity.rsplit("/", 1)[-1],
            node_namespace="/",
        )

    publishers = {
        topics["poses"]: [info("/motion_capture")],
        **{
            topics[key]["nokov1"]: [info("/crazyflie_server")]
            for key in (
                "individual_poses", "status", "motor_outputs",
                "connection_statistics", "outgoing_queue_depth",
                "outgoing_outstanding_count",
            )
        },
        topics["events"]: [info("/stage2b_props_off_nokov1")],
        topics["commands"]: [info("/stage2b_props_off_nokov1")],
    }
    subscriptions = {
        topics["cmd_full_state"]["nokov1"]: [
            info("/crazyflie_server"),
            info("/stage2b_props_off_nokov1"),
            info("/rosbag2_recorder"),
        ],
        topics["events"]: [info("/rosbag2_recorder")],
        topics["commands"]: [info("/rosbag2_recorder")],
    }

    class GraphNode:
        def get_name(self):
            return "stage2b_props_off_nokov1"

        def get_namespace(self):
            return "/"

        def get_node_names_and_namespaces(self):
            return [
                ("crazyflie_server", "/"),
                ("stage2b_props_off_nokov1", "/"),
                ("rosbag2_recorder", "/"),
                ("motion_capture", "/"),
            ]

        def get_service_names_and_types_by_node(self, name, namespace):
            if name == "crazyflie_server":
                return [
                    ("/nokov1/arm", ["crazyflie_interfaces/srv/Arm"]),
                    ("/nokov1/send_full_state", [
                        "crazyflie_interfaces/srv/SendFullState"
                    ]),
                    ("/nokov1/notify_setpoints_stop", [
                        "crazyflie_interfaces/srv/NotifySetpointsStop"
                    ]),
                ]
            return []

        def get_publishers_info_by_topic(self, topic):
            return publishers.get(topic, [])

        def get_subscriptions_info_by_topic(self, topic):
            return subscriptions.get(topic, [])

    runtime = object.__new__(adapter.RclpyPropsOffRuntime)
    runtime.config = config
    runtime.robot_name = "nokov1"
    runtime.node = GraphNode()
    inventory = runtime._endpoint_ownership_inventory()
    report = adapter.assess_endpoint_ownership(
        config=config,
        robot_name="nokov1",
        node_identities=inventory["node_identities"],
        service_providers=inventory["service_providers"],
        topic_publisher_providers=inventory["topic_publisher_providers"],
        command_subscription_providers=inventory[
            "command_subscription_providers"
        ],
        recording_subscription_providers=inventory[
            "recording_subscription_providers"
        ],
        adapter_node_identity=inventory["adapter_node_identity"],
        inventory_error=inventory["error"],
    )
    assert report["passed"], report["failures"]


def test_manifest_binds_robot_config_and_motor_contract(tmp_path):
    config = _config()
    contract = load_motor_evidence_contract(config, "nokov1")
    trial = tmp_path / "trial"
    trial.mkdir()
    bag = trial / "rosbag2"
    bag.mkdir()
    manifest_path = trial / "rosbag_manifest.json"
    shutil.copy2(CONFIG_PATH, trial / CONFIG_PATH.name)
    required = adapter.required_topic_types_for_robot(config, "nokov1")
    props_path = Path(contract["props_off_config_path"])
    manifest = {
        "experiment_id": "exp",
        "trial_id": "trial",
        "robot_name": "nokov1",
        "state": "recording",
        "ready_for_flight": True,
        "topics": list(required),
        "process_pid": 123,
        "bag_path": str(bag),
        "props_off_crazyflies_config": {
            "robot_name": "nokov1",
            "source_path": str(props_path),
            "sha256": adapter._sha256(props_path),
        },
        "motor_evidence_contract": contract,
    }
    report = adapter.validate_props_off_recording_manifest(
        manifest,
        manifest_path=manifest_path,
        config=config,
        config_path=CONFIG_PATH,
        robot_name="nokov1",
        experiment_id="exp",
        trial_id="trial",
        motor_contract=contract,
        check_process=False,
    )
    assert report["passed"], report["failures"]
    manifest["robot_name"] = "nokov2"
    assert not adapter.validate_props_off_recording_manifest(
        manifest,
        manifest_path=manifest_path,
        config=config,
        config_path=CONFIG_PATH,
        robot_name="nokov1",
        experiment_id="exp",
        trial_id="trial",
        motor_contract=contract,
        check_process=False,
    )["passed"]


class FakeRuntime:
    robot_name = "nokov1"

    def __init__(self, *, now=10.0, fail_arm=False, publisher_ok=True):
        self.t = now
        self.fail_arm = fail_arm
        self.publisher_ok = publisher_ok
        self.armed = False
        self.stream_closed = False
        self.arm_calls = []
        self.published = []
        self.command_evidence_count = 0
        self.event_evidence_count = 0
        self.status_sequence = 2
        self.motor_sequence = 5
        self.queue_sequence = 3
        self.current_status = _status(2, now - 0.01)
        self.current_motor = _motor(5, now - 0.01)
        self.current_queue = _queue(3, now - 0.01)
        self.marker = None
        self.manifest_bound = False
        self.bag_gate_calls = 0
        self.flight_interfaces_created = True

    def now(self):
        return self.t

    def spin_once(self, timeout_s):
        self.t += max(float(timeout_s), 0.005)
        self.status_sequence += 1
        info = adapter.IS_ARMED if self.armed else adapter.CAN_BE_ARMED
        self.current_status = _status(self.status_sequence, self.t, info=info)
        self.motor_sequence += 1
        self.current_motor = _motor(self.motor_sequence, self.t, zero=not self.armed)
        self.queue_sequence += 1
        self.current_queue = _queue(self.queue_sequence, self.t)

    def control_publisher_gate(self):
        return (self.publisher_ok, "fake publisher gate")

    def bind_recording_manifest(self, manifest):
        self.manifest_bound = True

    def rosbag_process_gate(self):
        self.bag_gate_calls += 1
        return (self.manifest_bound, "fake rosbag gate")

    def recording_subscription_gate(self):
        return (True, "fake recording subscription gate")

    def endpoint_ownership_gate(self):
        return (True, "fake endpoint ownership gate")

    def preflight_inputs(self, graph, manifest, manifest_path):
        current = _preflight_inputs(now=self.t)
        return replace(
            current,
            graph=graph,
            manifest=manifest,
            manifest_path=manifest_path,
            statuses=(current.statuses[0], self.current_status),
            motors=(*current.motors[:-1], self.current_motor),
            queues=(*current.queues[:-1], self.current_queue),
        )

    def call_arm(self, arm, timeout_s, *, before_call=None):
        if before_call is not None:
            before_call()
        self.arm_calls.append(bool(arm))
        self.t += 0.001
        if arm and self.fail_arm:
            self.fail_arm = False
            raise RuntimeError("injected post-arm call exception")
        self.armed = bool(arm)
        self.spin_once(0.005)
        if arm:
            return SimpleNamespace(accepted=True, firmware_response_received=True)
        return SimpleNamespace(
            accepted=True,
            firmware_response_received=True,
            low_level_quiesced=True,
            stop_link_acked=True,
            cancelled_queued_low_level_packets=2,
            outgoing_queue_depth=0,
            outgoing_outstanding_count=0,
            message="fake exact stop ACK",
        )

    def call_notify(self, remain_valid_ms, timeout_s):
        self.t += 0.001
        return SimpleNamespace(accepted=True, link_acked=True, message="fake notify ACK")

    def publish_full_state(self, decision, timeout_s):
        if self.stream_closed:
            raise RuntimeError("published after stream close")
        self.published.append(decision.stream_sequence)
        return SimpleNamespace(
            accepted=True,
            link_acked=True,
            stream_sequence=decision.stream_sequence,
            outgoing_queue_depth=0,
            outgoing_outstanding_count=0,
            message="fake exact FullState ACK",
        )

    def close_full_state_stream(self):
        self.stream_closed = True

    def latest_status(self):
        return self.current_status

    def latest_motor(self):
        return self.current_motor

    def latest_queue(self):
        return self.current_queue

    def mark_motor_zero_request(self, now_s):
        self.marker = MotorEvidenceMarker(now_s, self.motor_sequence)
        return self.marker

    def motor_zero_report(self, marker, now_s):
        passed = now_s - marker.request_monotonic_sec >= 0.21
        sequences = tuple(range(marker.local_sequence_at_request + 1, marker.local_sequence_at_request + 6))
        return MotorZeroEvidenceReport(
            passed=passed,
            reason="confirmed" if passed else "waiting",
            robot_name="nokov1",
            topic="/nokov1/motor_outputs",
            marker_sequence=marker.local_sequence_at_request,
            request_monotonic_sec=marker.request_monotonic_sec,
            eligible_sample_count=5 if passed else 0,
            consecutive_zero_sample_count=5 if passed else 0,
            required_zero_sample_count=5,
            confirmed_local_sequences=sequences if passed else (),
            confirmed_firmware_timestamps_ms=tuple(value * 100 for value in sequences) if passed else (),
            latest_sample_age_s=0.0 if passed else None,
            invalid_sample_count_after_marker=0,
            nonzero_actual_sample_count_after_marker=0,
            nonzero_requested_diagnostic_count_after_marker=5,
        )

    def record_command_evidence(self, hold, duration_s):
        self.command_evidence_count += 1

    def record_event(self, event, details):
        self.event_evidence_count += 1

    def close(self):
        pass


def test_nominal_di_runner_publishes_ten_then_one_disarm_and_notify(tmp_path):
    runtime = FakeRuntime()
    inputs = _preflight_inputs(now=runtime.now())
    report = _passing_report(inputs, now=runtime.now())
    journal = adapter.EvidenceJournal(tmp_path)
    phrase = _policy()["motor_stop_confirmation_phrase"]
    result = adapter.execute_props_off_sequence(
        runtime,
        policy=_policy(),
        preflight_inputs=inputs,
        preflight_report=report,
        experiment_id="exp",
        trial_id="trial",
        journal=journal,
        input_fn=lambda prompt: phrase,
    )
    journal.finish(result)
    assert result["passed"], result
    assert runtime.published == list(range(10))
    assert runtime.arm_calls == [True, False]
    assert runtime.command_evidence_count == 1
    assert runtime.event_evidence_count == 1
    assert runtime.stream_closed


class FullStateEvidenceFailureRuntime(FakeRuntime):
    def __init__(self, failure_kind):
        super().__init__()
        self.failure_kind = failure_kind

    def publish_full_state(self, decision, timeout_s):
        response = super().publish_full_state(decision, timeout_s)
        if self.failure_kind == "timeout":
            return None
        if self.failure_kind == "no_ack":
            response.link_acked = False
            response.message = "injected ACK timeout"
        elif self.failure_kind == "wrong_sequence":
            response.stream_sequence = int(decision.stream_sequence) + 1
        return response


@pytest.mark.parametrize("failure_kind", ("timeout", "no_ack", "wrong_sequence"))
def test_full_state_exact_link_evidence_failure_stops_and_disarms(
    tmp_path, failure_kind
):
    runtime = FullStateEvidenceFailureRuntime(failure_kind)
    inputs = _preflight_inputs(now=runtime.now())
    journal = adapter.EvidenceJournal(tmp_path)
    result = adapter.execute_props_off_sequence(
        runtime,
        policy=_policy(),
        preflight_inputs=inputs,
        preflight_report=_passing_report(inputs, now=runtime.now()),
        experiment_id="exp",
        trial_id="trial",
        journal=journal,
        input_fn=lambda prompt: "",
    )
    journal.finish(result)
    assert result["passed"] is False
    assert result["final_phase"] == "STOP_UNCONFIRMED"
    assert runtime.arm_calls == [True, False]
    assert runtime.published == [0]
    assert runtime.stream_closed is True
    assert "exact FullState link evidence failed" in result["failure"]


def test_post_arm_exception_closes_stream_and_attempts_disarm_only_once(tmp_path):
    runtime = FakeRuntime(fail_arm=True)
    inputs = _preflight_inputs(now=runtime.now())
    report = _passing_report(inputs, now=runtime.now())
    journal = adapter.EvidenceJournal(tmp_path)
    result = adapter.execute_props_off_sequence(
        runtime,
        policy=_policy(),
        preflight_inputs=inputs,
        preflight_report=report,
        experiment_id="exp",
        trial_id="trial",
        journal=journal,
        input_fn=lambda prompt: "",
    )
    journal.finish(result)
    assert not result["passed"]
    assert result["final_phase"] == "STOP_UNCONFIRMED"
    assert runtime.arm_calls == [True, False]
    assert runtime.stream_closed
    assert not runtime.published
    assert "DISCONNECT" in result["required_operator_action"]


class CloseFailureRuntime(FakeRuntime):
    def publish_full_state(self, decision, timeout_s):
        raise RuntimeError("injected publish failure after arm")

    def close_full_state_stream(self):
        self.stream_closed = True
        raise RuntimeError("injected destroy_publisher failure")


def test_stream_close_exception_cannot_skip_fallback_disarm(tmp_path):
    runtime = CloseFailureRuntime()
    inputs = _preflight_inputs(now=runtime.now())
    journal = adapter.EvidenceJournal(tmp_path)
    result = adapter.execute_props_off_sequence(
        runtime,
        policy=_policy(),
        preflight_inputs=inputs,
        preflight_report=_passing_report(inputs, now=runtime.now()),
        experiment_id="exp",
        trial_id="trial",
        journal=journal,
        input_fn=lambda prompt: "",
    )
    journal.finish(result)
    assert result["passed"] is False
    assert result["final_phase"] == "STOP_UNCONFIRMED"
    assert runtime.arm_calls == [True, False]
    assert runtime.stream_closed is True
    assert "stream close failed" in result["failure"]


class ArmBoundaryMutationRuntime(FakeRuntime):
    def record_command_evidence(self, hold, duration_s):
        super().record_command_evidence(hold, duration_s)
        self.status_sequence += 1
        self.current_status = _status(
            self.status_sequence,
            self.t,
            info=adapter.CAN_BE_ARMED | adapter.IS_TUMBLED,
        )


def test_immediate_tumbled_status_after_command_evidence_prevents_arm(tmp_path):
    runtime = ArmBoundaryMutationRuntime()
    inputs = _preflight_inputs(now=runtime.now())
    journal = adapter.EvidenceJournal(tmp_path)
    result = adapter.execute_props_off_sequence(
        runtime,
        policy=_policy(),
        preflight_inputs=inputs,
        preflight_report=_passing_report(inputs, now=runtime.now()),
        experiment_id="exp",
        trial_id="trial",
        journal=journal,
        input_fn=lambda prompt: "",
    )
    journal.finish(result)
    assert result["passed"] is False
    assert result["final_phase"] == "SAFE_ABORTED"
    assert runtime.arm_calls == []
    assert runtime.published == []


class PublisherAfterEvidenceRuntime(FakeRuntime):
    def record_command_evidence(self, hold, duration_s):
        super().record_command_evidence(hold, duration_s)
        self.publisher_ok = False


def test_command_publisher_toctou_before_arm_never_arms(tmp_path):
    runtime = PublisherAfterEvidenceRuntime()
    inputs = _preflight_inputs(now=runtime.now())
    journal = adapter.EvidenceJournal(tmp_path)
    result = adapter.execute_props_off_sequence(
        runtime,
        policy=_policy(),
        preflight_inputs=inputs,
        preflight_report=_passing_report(inputs, now=runtime.now()),
        experiment_id="exp",
        trial_id="trial",
        journal=journal,
        input_fn=lambda prompt: "",
    )
    journal.finish(result)
    assert result["passed"] is False
    assert result["final_phase"] == "SAFE_ABORTED"
    assert runtime.command_evidence_count == 1
    assert runtime.arm_calls == []
    assert runtime.published == []


def test_prearm_publisher_gate_prevents_arm_and_command_evidence(tmp_path):
    runtime = FakeRuntime(publisher_ok=False)
    inputs = _preflight_inputs(now=runtime.now())
    journal = adapter.EvidenceJournal(tmp_path)
    result = adapter.execute_props_off_sequence(
        runtime,
        policy=_policy(),
        preflight_inputs=inputs,
        preflight_report=_passing_report(inputs, now=runtime.now()),
        experiment_id="exp",
        trial_id="trial",
        journal=journal,
        input_fn=lambda prompt: "",
    )
    journal.finish(result)
    assert result["final_phase"] == "SAFE_ABORTED"
    assert runtime.arm_calls == []
    assert runtime.command_evidence_count == 0


class TickInjectionRuntime(FakeRuntime):
    def __init__(self):
        super().__init__()
        self.gate_calls = 0

    def control_publisher_gate(self):
        self.gate_calls += 1
        # Initial pre-arm checks and the first two stream ticks pass; a second
        # publisher discovered during the finite stream must force disarm.
        return (self.gate_calls < 7, "injected extra publisher")


class RecordingDropRuntime(FakeRuntime):
    def __init__(self):
        super().__init__()
        self.recording_gate_calls = 0

    def recording_subscription_gate(self):
        self.recording_gate_calls += 1
        return (
            self.recording_gate_calls < 8,
            "injected rosbag subscription disappearance",
        )


class EndpointDropRuntime(FakeRuntime):
    def __init__(self):
        super().__init__()
        self.endpoint_gate_calls = 0

    def endpoint_ownership_gate(self):
        self.endpoint_gate_calls += 1
        return (
            self.endpoint_gate_calls < 7,
            "injected duplicate crazyflie_server",
        )


def test_endpoint_ownership_loss_closes_stream_and_disarms_once(tmp_path):
    runtime = EndpointDropRuntime()
    inputs = _preflight_inputs(now=runtime.now())
    journal = adapter.EvidenceJournal(tmp_path)
    result = adapter.execute_props_off_sequence(
        runtime,
        policy=_policy(),
        preflight_inputs=inputs,
        preflight_report=_passing_report(inputs, now=runtime.now()),
        experiment_id="exp",
        trial_id="trial",
        journal=journal,
        input_fn=lambda prompt: "",
    )
    journal.finish(result)
    assert result["passed"] is False
    assert result["final_phase"] == "STOP_UNCONFIRMED"
    assert runtime.arm_calls == [True, False]
    assert runtime.stream_closed is True


def test_recording_subscription_loss_closes_stream_and_disarms_once(tmp_path):
    runtime = RecordingDropRuntime()
    inputs = _preflight_inputs(now=runtime.now())
    journal = adapter.EvidenceJournal(tmp_path)
    result = adapter.execute_props_off_sequence(
        runtime,
        policy=_policy(),
        preflight_inputs=inputs,
        preflight_report=_passing_report(inputs, now=runtime.now()),
        experiment_id="exp",
        trial_id="trial",
        journal=journal,
        input_fn=lambda prompt: "",
    )
    journal.finish(result)
    assert result["passed"] is False
    assert result["final_phase"] == "STOP_UNCONFIRMED"
    assert runtime.arm_calls == [True, False]
    assert runtime.stream_closed is True
    assert len(runtime.published) < 10


def test_per_tick_publisher_toctou_closes_stream_and_disarms_once(tmp_path):
    runtime = TickInjectionRuntime()
    inputs = _preflight_inputs(now=runtime.now())
    journal = adapter.EvidenceJournal(tmp_path)
    result = adapter.execute_props_off_sequence(
        runtime,
        policy=_policy(),
        preflight_inputs=inputs,
        preflight_report=_passing_report(inputs, now=runtime.now()),
        experiment_id="exp",
        trial_id="trial",
        journal=journal,
        input_fn=lambda prompt: "",
    )
    journal.finish(result)
    assert not result["passed"]
    assert result["final_phase"] == "STOP_UNCONFIRMED"
    assert runtime.arm_calls == [True, False]
    assert runtime.stream_closed
    assert len(runtime.published) < 10


class DeadRosbagRuntime(FakeRuntime):
    def rosbag_process_gate(self):
        self.bag_gate_calls += 1
        # Survive pre-arm, arm confirmation and a few ticks, then disappear.
        return (self.bag_gate_calls < 9, "injected dead rosbag process")


def test_rosbag_process_death_during_stream_closes_and_disarms_once(tmp_path):
    runtime = DeadRosbagRuntime()
    inputs = _preflight_inputs(now=runtime.now())
    journal = adapter.EvidenceJournal(tmp_path)
    result = adapter.execute_props_off_sequence(
        runtime,
        policy=_policy(),
        preflight_inputs=inputs,
        preflight_report=_passing_report(inputs, now=runtime.now()),
        experiment_id="exp",
        trial_id="trial",
        journal=journal,
        input_fn=lambda prompt: "",
    )
    journal.finish(result)
    assert not result["passed"]
    assert runtime.arm_calls == [True, False]
    assert runtime.stream_closed
    assert len(runtime.published) < 10


class RepeatedFirmwareTimestampRuntime(FakeRuntime):
    def spin_once(self, timeout_s):
        super().spin_once(timeout_s)
        self.current_motor = replace(
            self.current_motor, firmware_timestamp_ms=777
        )


def test_post_inspection_ground_window_rejects_duplicate_firmware_timestamps():
    runtime = RepeatedFirmwareTimestampRuntime()
    runtime.bind_recording_manifest({})
    with pytest.raises(RuntimeError, match="ordered/distinct"):
        adapter.confirm_fresh_ground_windows(
            runtime,
            policy=_policy(),
            boundary_s=runtime.now(),
        )


class PostPromptGateRuntime:
    robot_name = "nokov1"

    def __init__(self):
        self.created = False

    def refresh_graph(self):
        return {"ready": False, "error": "injected changed UID"}

    def create_flight_interfaces(self):
        self.created = True


def test_bad_post_prompt_graph_never_creates_flight_interfaces(monkeypatch):
    runtime = PostPromptGateRuntime()
    inputs = _preflight_inputs()
    failed = adapter.PreflightReport(
        False, ("live firmware UID changed",), None, None, None, None, None, {}
    )

    def fake_collect(selected_runtime, **kwargs):
        assert kwargs["graph"].get("error")
        return failed, inputs

    monkeypatch.setattr(adapter, "collect_live_preflight", fake_collect)
    graph, report, _ = adapter.post_prompt_revalidate_and_create_interfaces(
        runtime,
        manifest={},
        manifest_path=Path("/tmp/manifest.json"),
        config=_config(),
        config_path=CONFIG_PATH,
        policy=_policy(),
        robot_name="nokov1",
        experiment_id="exp",
        trial_id="trial",
        motor_contract=load_motor_evidence_contract(_config(), "nokov1"),
        firmware_report={"passed": True},
        check_process=False,
    )
    assert not report.passed
    assert graph["error"]
    assert runtime.created is False


class PostInterfaceFreshRuntime:
    robot_name = "nokov1"

    def __init__(self):
        self.t = 10.0
        self.created = False
        self.refresh_count = 0

    def now(self):
        return self.t

    def refresh_graph(self):
        self.refresh_count += 1
        return {"ready": True, "generation": self.refresh_count}

    def create_flight_interfaces(self):
        self.created = True
        self.t += 0.5


def test_post_interface_boundary_requires_a_second_fresh_preflight(monkeypatch):
    runtime = PostInterfaceFreshRuntime()
    inputs = _preflight_inputs(now=runtime.now())
    passing = _passing_report(inputs, now=runtime.now())
    failed = adapter.PreflightReport(
        False, ("post-interface Status became tumbled",),
        None, None, None, None, None, {},
    )
    calls = []

    def fake_collect(selected_runtime, **kwargs):
        calls.append(kwargs)
        if len(calls) == 1:
            assert kwargs.get("after_monotonic_s") is None
            return passing, inputs
        assert kwargs["after_monotonic_s"] == 10.5
        assert kwargs["expected_selected_command_publishers"] == 1
        return failed, inputs

    monkeypatch.setattr(adapter, "collect_live_preflight", fake_collect)
    graph, report, _ = adapter.post_prompt_revalidate_and_create_interfaces(
        runtime,
        manifest={},
        manifest_path=Path("/tmp/manifest.json"),
        config=_config(),
        config_path=CONFIG_PATH,
        policy=_policy(),
        robot_name="nokov1",
        experiment_id="exp",
        trial_id="trial",
        motor_contract=load_motor_evidence_contract(_config(), "nokov1"),
        firmware_report={"passed": True},
        check_process=False,
    )
    assert runtime.created is True
    assert runtime.refresh_count == 2
    assert graph["generation"] == 2
    assert report.passed is False


def test_live_evidence_files_refuse_overwrite(tmp_path):
    first = adapter.EvidenceJournal(tmp_path)
    first.finish({"passed": True})
    with pytest.raises(FileExistsError, match="refusing to overwrite"):
        adapter.EvidenceJournal(tmp_path)
