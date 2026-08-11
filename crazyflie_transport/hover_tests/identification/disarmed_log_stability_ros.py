#!/usr/bin/env python3
"""Subscription-only live adapter for Stage 2B logging isolation."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import tempfile
import time
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence

import yaml

from hover_tests.identification.disarmed_log_stability import (
    LinkSample,
    QueueSample,
    StatusSample,
    StreamSample,
    analyze_disarmed_stability,
    policy_from_config,
    profile_from_config,
    synthetic_nominal_report,
)


PACKAGE_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_CONFIG = (
    PACKAGE_ROOT
    / "crazyflie_transport/config/cmd_full_state_identification.yaml"
)
EXPECTED_LOGGING_SERVER_PARAMETERS = {
    "firmware_params.query_all_values_on_connect": True,
    "firmware_params.lock_runtime_updates_on_connect": True,
    "warnings.communication.min_unicast_ack_rate": 0.8,
    "warnings.communication.publish_stats": True,
    "warnings.communication.publish_queue_depth": True,
    "warnings.communication.queue_depth_frequency": 20.0,
    "safety.stop_ack_timeout_ms": 250,
    "safety.arming_response_timeout_ms": 250,
    "safety.full_state_ack_timeout_ms": 20,
    "safety.stop_disarm_max_attempts": 3,
    "safety.enable_broadcast_control": False,
    "safety.latch_low_level_stop_until_restart": True,
    "safety.require_stop_latch_before_notify": True,
    "safety.require_confirmed_arm_before_control": True,
    "safety.require_exact_full_state_ack": True,
    "safety.use_unicast_external_pose": False,
}
CONTROL_TOPICS = (
    "/all/cmd_full_state",
    "/{robot}/cmd_full_state",
    "/{robot}/cmd_vel_legacy",
    "/{robot}/cmd_velocity_world",
    "/{robot}/cmd_hover",
    "/{robot}/cmd_position",
)


def _load_config(path: Path) -> dict[str, Any]:
    content = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(content, dict):
        raise ValueError("Stage 2B config must be a YAML mapping")
    return content


def _nested(mapping: Mapping[str, Any], dotted_name: str) -> Any:
    value: Any = mapping
    for component in dotted_name.split("."):
        if not isinstance(value, Mapping) or component not in value:
            raise ValueError(f"missing configuration field {dotted_name}")
        value = value[component]
    return value


def _exact(actual: Any, expected: Any) -> bool:
    return type(actual) is type(expected) and actual == expected


def _validate_profile_files(
    config: Mapping[str, Any], profile: Mapping[str, Any]
) -> dict[str, str]:
    selected_path = Path(str(profile["crazyflies_yaml_file"])).resolve()
    selected = _load_config(selected_path)
    if not _exact(selected.get("fileversion"), 3):
        raise ValueError("logging profile must use crazyflies fileversion 3")
    robots = selected.get("robots")
    if not isinstance(robots, Mapping) or set(robots) != {"nokov1"}:
        raise ValueError("logging profile must contain only nokov1")
    robot = robots["nokov1"]
    if (
        not isinstance(robot, Mapping)
        or robot.get("enabled") is not True
        or robot.get("uri") != "radio://0/80/2M/E7E7E7E701"
        or robot.get("type") != "cf21_mocap_deck"
    ):
        raise ValueError("logging profile nokov1 identity is not audited")
    logging = _nested(selected, "all.firmware_logging")
    if logging.get("enabled") is not True:
        raise ValueError("logging profile must enable firmware logging")
    if not _exact(_nested(logging, "default_topics.pose.frequency"), 10):
        raise ValueError("logging profile must use pose=10Hz")
    if not _exact(_nested(logging, "default_topics.status.frequency"), 1):
        raise ValueError("logging profile must use Status=1Hz")
    custom = logging.get("custom_topics", {})
    expected_motor = bool(profile["require_motor_outputs"])
    if expected_motor:
        expected_variables = [
            "motor.m1", "motor.m2", "motor.m3", "motor.m4",
            "motor.m1req", "motor.m2req", "motor.m3req", "motor.m4req",
        ]
        if not isinstance(custom, Mapping) or set(custom) != {"motor_outputs"}:
            raise ValueError("motor profile must contain only motor_outputs custom log")
        motor_block = custom["motor_outputs"]
        if (
            not isinstance(motor_block, Mapping)
            or set(motor_block) != {"frequency", "vars"}
            or not _exact(motor_block.get("frequency"), 10)
            or motor_block.get("vars") != expected_variables
        ):
            raise ValueError("motor_outputs block differs from the audited 10Hz order")
    elif custom:
        raise ValueError("baseline profile must not create a custom log block")
    firmware_params = _nested(selected, "all.firmware_params")
    exact_firmware_values = {
        "commander.enHighLevel": 1,
        "stabilizer.estimator": 2,
        "stabilizer.controller": 1,
        "locSrv.extPosStdDev": 0.001,
        "locSrv.extQuatStdDev": 0.05,
    }
    for name, expected in exact_firmware_values.items():
        if not _exact(_nested(firmware_params, name), expected):
            raise ValueError(f"logging profile firmware parameter {name} is not audited")
    if _nested(selected, "all.reference_frame") != "world":
        raise ValueError("logging profile reference_frame must be world")

    section = config["disarmed_logging_stability"]
    overlay_value = section.get("server_safety_yaml_file")
    if not isinstance(overlay_value, str) or not overlay_value.strip():
        raise ValueError("logging server_safety_yaml_file must be a path")
    overlay_path = Path(overlay_value).expanduser()
    if not overlay_path.is_absolute():
        overlay_path = PACKAGE_ROOT / overlay_path
    overlay_path = overlay_path.resolve()
    if overlay_path.name != "stage2b_logging_stability_server.yaml":
        raise ValueError("logging observation must use its audited server overlay")
    overlay = _nested(
        _load_config(overlay_path), "/crazyflie_server.ros__parameters"
    )
    for name, expected in EXPECTED_LOGGING_SERVER_PARAMETERS.items():
        actual = _nested(overlay, name)
        if type(actual) is not type(expected) or actual != expected:
            raise ValueError(f"logging server overlay {name} must be {expected!r}")
    return {
        "crazyflies_yaml_file": str(selected_path),
        "server_safety_yaml_file": str(overlay_path),
    }


def _logging_graph_ready(graph: Mapping[str, Any], robot_name: str) -> bool:
    if graph.get("error") or graph.get("selected_robot") != robot_name:
        return False
    topics = graph.get("topics")
    selected_topic = topics.get(robot_name) if isinstance(topics, Mapping) else None
    if (
        not isinstance(selected_topic, Mapping)
        or selected_topic.get("topic") != f"/{robot_name}/cmd_full_state"
        or selected_topic.get("present") is not True
        or selected_topic.get("type_matches") is not True
    ):
        return False
    parameters = graph.get("server_parameters")
    if not isinstance(parameters, Mapping):
        return False
    for name, expected in EXPECTED_LOGGING_SERVER_PARAMETERS.items():
        item = parameters.get(name)
        if not isinstance(item, Mapping):
            return False
        actual = item.get("value")
        if type(actual) is not type(expected) or actual != expected:
            return False
        if item.get("present") is not True or item.get("read_only") is not True:
            return False
    inventory = graph.get("robot_inventory")
    if not isinstance(inventory, Mapping) or set(inventory) != {
        "nokov1", "nokov2", "nokov3"
    }:
        return False
    if not all(
        isinstance(value, Mapping) and value.get("isolation_matches") is True
        for value in inventory.values()
    ):
        return False
    firmware = graph.get("live_firmware_readback")
    return isinstance(firmware, Mapping) and len(firmware) == 7 and all(
        isinstance(value, Mapping)
        and value.get("matches") is True
        and value.get("read_only") is True
        for value in firmware.values()
    )


def _atomic_json(path: Path, content: Mapping[str, Any]) -> None:
    temporary = path.with_suffix(path.suffix + ".tmp")
    with temporary.open("x", encoding="utf-8") as stream:
        json.dump(content, stream, ensure_ascii=False, indent=2, sort_keys=True)
        stream.write("\n")
        stream.flush()
    temporary.replace(path)


def _reject_historical_trial_path(path: Path) -> None:
    if "trial_009" in path.parts:
        raise ValueError("Stage 2B logging evidence must never target trial_009")


class SubscriptionOnlyObserver:
    """Own subscriptions only; this class has no publisher or service client."""

    def __init__(
        self,
        *,
        config: Mapping[str, Any],
        robot_name: str,
        require_motor_outputs: bool,
        require_mocap: bool,
    ) -> None:
        import rclpy
        from crazyflie_interfaces.msg import (
            ConnectionStatisticsArray,
            LogDataGeneric,
            Status,
        )
        from geometry_msgs.msg import PoseStamped
        from motion_capture_tracking_interfaces.msg import NamedPoseArray
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import UInt64

        self._rclpy = rclpy
        if not rclpy.ok():
            rclpy.init(args=None)
            self._owns_context = True
        else:
            self._owns_context = False
        self.node = rclpy.create_node(f"stage2b_log_stability_{robot_name}")
        self.robot_name = robot_name
        self.expected_uri = str(config["robots"][robot_name]["uri"])
        self.require_motor_outputs = require_motor_outputs
        self.require_mocap = require_mocap
        self.pose_samples: list[StreamSample] = []
        self.mocap_samples: list[StreamSample] = []
        self.status_samples: list[StatusSample] = []
        self.link_samples: list[LinkSample] = []
        self.queue_samples: list[QueueSample] = []
        self.motor_samples: list[StreamSample] = []
        self._depth: Optional[tuple[int, float, int]] = None
        self._outstanding: Optional[tuple[int, float, int]] = None
        self._depth_sequence = 0
        self._outstanding_sequence = 0
        self._last_queue_pair: Optional[tuple[int, int]] = None
        topics = config["topics"]
        self._topics = topics
        self._subscriptions = [
            self.node.create_subscription(
                PoseStamped,
                topics["individual_poses"][robot_name],
                self._pose_callback,
                10,
            ),
            self.node.create_subscription(
                Status,
                topics["status"][robot_name],
                self._status_callback,
                10,
            ),
            self.node.create_subscription(
                ConnectionStatisticsArray,
                topics["connection_statistics"][robot_name],
                self._link_callback,
                10,
            ),
            self.node.create_subscription(
                UInt64,
                topics["outgoing_queue_depth"][robot_name],
                self._depth_callback,
                10,
            ),
            self.node.create_subscription(
                UInt64,
                topics["outgoing_outstanding_count"][robot_name],
                self._outstanding_callback,
                10,
            ),
        ]
        if require_motor_outputs:
            self._subscriptions.append(
                self.node.create_subscription(
                    LogDataGeneric,
                    topics["motor_outputs"][robot_name],
                    self._motor_callback,
                    10,
                )
            )
        if require_mocap:
            self._subscriptions.append(
                self.node.create_subscription(
                    NamedPoseArray,
                    str(topics["poses"]),
                    self._mocap_callback,
                    qos_profile_sensor_data,
                )
            )

    def now(self) -> float:
        return time.monotonic()

    def spin_once(self, timeout_s: float) -> None:
        self._rclpy.spin_once(self.node, timeout_sec=max(0.0, timeout_s))

    def _pose_callback(self, message: Any) -> None:
        pose = message.pose
        values = (
            pose.position.x, pose.position.y, pose.position.z,
            pose.orientation.x, pose.orientation.y,
            pose.orientation.z, pose.orientation.w,
        )
        self.pose_samples.append(
            StreamSample(
                self.now(),
                valid=all(math.isfinite(float(v)) for v in values),
                position_xyz=(
                    float(pose.position.x),
                    float(pose.position.y),
                    float(pose.position.z),
                ),
            )
        )

    def _mocap_callback(self, message: Any) -> None:
        selected = [
            item for item in message.poses
            if str(item.name) == self.robot_name
        ]
        if len(selected) != 1:
            self.mocap_samples.append(
                StreamSample(self.now(), valid=False)
            )
            return
        pose = selected[0].pose
        values = (
            pose.position.x, pose.position.y, pose.position.z,
            pose.orientation.x, pose.orientation.y,
            pose.orientation.z, pose.orientation.w,
        )
        self.mocap_samples.append(
            StreamSample(
                self.now(),
                valid=all(math.isfinite(float(value)) for value in values),
                position_xyz=(
                    float(pose.position.x),
                    float(pose.position.y),
                    float(pose.position.z),
                ),
            )
        )

    def _status_callback(self, message: Any) -> None:
        zero_fields = (
            message.battery_voltage, message.rssi, message.num_rx_broadcast,
            message.num_tx_broadcast, message.num_rx_unicast,
            message.num_tx_unicast, message.latency_unicast,
        )
        placeholder = all(float(value) == 0.0 for value in zero_fields)
        self.status_samples.append(
            StatusSample(
                self.now(),
                int(message.supervisor_info),
                float(message.battery_voltage),
                int(message.pm_state),
                valid=not placeholder,
                rssi=int(message.rssi),
                num_rx_broadcast=int(message.num_rx_broadcast),
                num_tx_broadcast=int(message.num_tx_broadcast),
                num_rx_unicast=int(message.num_rx_unicast),
                num_tx_unicast=int(message.num_tx_unicast),
                latency_unicast_ms=int(message.latency_unicast),
            )
        )

    def _link_callback(self, message: Any) -> None:
        stats = [item for item in message.stats if str(item.uri) == self.expected_uri]
        if len(stats) != 1:
            self.link_samples.append(
                LinkSample(
                    self.now(), 0, 0, valid=False,
                    sent_ping_count=0, receive_count=0,
                )
            )
            return
        selected = stats[0]
        self.link_samples.append(
            LinkSample(
                self.now(), int(selected.sent_count), int(selected.ack_count),
                True,
                sent_ping_count=int(selected.sent_ping_count),
                receive_count=int(selected.receive_count),
            )
        )

    def _depth_callback(self, message: Any) -> None:
        self._depth_sequence += 1
        self._depth = (self._depth_sequence, self.now(), int(message.data))
        self._append_queue_pair()

    def _outstanding_callback(self, message: Any) -> None:
        self._outstanding_sequence += 1
        self._outstanding = (
            self._outstanding_sequence, self.now(), int(message.data)
        )
        self._append_queue_pair()

    def _append_queue_pair(self) -> None:
        if self._depth is None or self._outstanding is None:
            return
        pair = (self._depth[0], self._outstanding[0])
        if pair == self._last_queue_pair:
            return
        if self._last_queue_pair is not None and (
            pair[0] == self._last_queue_pair[0]
            or pair[1] == self._last_queue_pair[1]
        ):
            return
        if abs(self._depth[1] - self._outstanding[1]) > 0.10:
            return
        self._last_queue_pair = pair
        self.queue_samples.append(
            QueueSample(
                max(self._depth[1], self._outstanding[1]),
                self._depth[2], self._outstanding[2], True,
            )
        )

    def _motor_callback(self, message: Any) -> None:
        values = tuple(float(value) for value in message.values)
        valid = len(values) == 8 and all(math.isfinite(value) for value in values)
        self.motor_samples.append(
            StreamSample(
                self.now(),
                valid=valid,
                firmware_timestamp_ms=int(message.timestamp),
                value_count=len(values),
                actual_outputs_all_zero=(
                    valid and all(value == 0.0 for value in values[:4])
                ),
            )
        )

    def control_publishers_absent(self) -> tuple[bool, dict[str, list[str]]]:
        providers: dict[str, list[str]] = {}
        for template in CONTROL_TOPICS:
            topic = template.format(robot=self.robot_name)
            endpoints = self.node.get_publishers_info_by_topic(topic)
            providers[topic] = sorted(
                f"/{item.node_namespace.strip('/')}/{item.node_name}".replace("//", "/")
                for item in endpoints
            )
        return all(not values for values in providers.values()), providers

    @staticmethod
    def _provider_names(endpoints: Sequence[Any]) -> list[str]:
        return sorted(
            f"/{item.node_namespace.strip('/')}/{item.node_name}".replace("//", "/")
            for item in endpoints
        )

    def graph_shape(self, *, mocap_enabled: bool) -> tuple[bool, dict[str, Any]]:
        identities = [
            (name, namespace)
            for name, namespace in self.node.get_node_names_and_namespaces()
            if name == "crazyflie_server" and namespace == "/"
        ]
        poses_publishers = self.node.get_publishers_info_by_topic("/poses")
        poses_provider_names = self._provider_names(poses_publishers)
        mocap_matches = (
            # crazyflie/launch/launch.py explicitly remaps the executable's
            # default name to /motion_capture_tracking.  Gate the live graph
            # against the launched node identity, not the executable name.
            poses_provider_names == ["/motion_capture_tracking"]
            if mocap_enabled else not poses_provider_names
        )
        selected_topics = {
            "pose": self._topics["individual_poses"][self.robot_name],
            "status": self._topics["status"][self.robot_name],
            "connection": self._topics["connection_statistics"][self.robot_name],
            "queue": self._topics["outgoing_queue_depth"][self.robot_name],
            "outstanding": self._topics["outgoing_outstanding_count"][self.robot_name],
        }
        if self.require_motor_outputs:
            selected_topics["motor"] = self._topics["motor_outputs"][self.robot_name]
        providers = {
            name: self._provider_names(
                self.node.get_publishers_info_by_topic(str(topic))
            )
            for name, topic in selected_topics.items()
        }
        telemetry_matches = all(
            names == ["/crazyflie_server"] for names in providers.values()
        )
        motor_providers = self._provider_names(
            self.node.get_publishers_info_by_topic(
                str(self._topics["motor_outputs"][self.robot_name])
            )
        )
        motor_matches = (
            motor_providers == ["/crazyflie_server"]
            if self.require_motor_outputs else not motor_providers
        )
        passed = (
            len(identities) == 1
            and mocap_matches
            and telemetry_matches
            and motor_matches
        )
        return passed, {
            "crazyflie_server_count": len(identities),
            "poses_publishers": poses_provider_names,
            "expected_mocap_enabled": mocap_enabled,
            "telemetry_publishers": providers,
            "motor_publishers": motor_providers,
        }

    def close(self) -> None:
        self.node.destroy_node()
        if self._owns_context and self._rclpy.ok():
            self._rclpy.shutdown()


def _write_sample_csv(path: Path, observer: SubscriptionOnlyObserver) -> None:
    with path.open("x", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(
            stream,
            fieldnames=(
                "kind", "receive_monotonic_s", "valid",
                "supervisor_info", "battery_voltage", "pm_state", "rssi",
                "num_rx_broadcast", "num_tx_broadcast", "num_rx_unicast",
                "num_tx_unicast", "latency_unicast_ms",
                "link_sent_count", "link_ack_count", "link_sent_ping_count",
                "link_receive_count", "queue_depth", "outstanding_count",
                "firmware_timestamp_ms", "motor_value_count",
                "actual_outputs_all_zero",
                "position_x", "position_y", "position_z",
            ),
        )
        writer.writeheader()
        for sample in observer.pose_samples:
            position = sample.position_xyz or (None, None, None)
            writer.writerow({
                "kind": "pose",
                "receive_monotonic_s": sample.receive_monotonic_s,
                "valid": sample.valid,
                "position_x": position[0],
                "position_y": position[1],
                "position_z": position[2],
            })
        for sample in observer.mocap_samples:
            position = sample.position_xyz or (None, None, None)
            writer.writerow({
                "kind": "mocap",
                "receive_monotonic_s": sample.receive_monotonic_s,
                "valid": sample.valid,
                "position_x": position[0],
                "position_y": position[1],
                "position_z": position[2],
            })
        for sample in observer.status_samples:
            writer.writerow({
                "kind": "status", "receive_monotonic_s": sample.receive_monotonic_s,
                "valid": sample.valid, "supervisor_info": sample.supervisor_info,
                "battery_voltage": sample.battery_voltage,
                "pm_state": sample.pm_state, "rssi": sample.rssi,
                "num_rx_broadcast": sample.num_rx_broadcast,
                "num_tx_broadcast": sample.num_tx_broadcast,
                "num_rx_unicast": sample.num_rx_unicast,
                "num_tx_unicast": sample.num_tx_unicast,
                "latency_unicast_ms": sample.latency_unicast_ms,
            })
        for sample in observer.link_samples:
            writer.writerow({
                "kind": "link", "receive_monotonic_s": sample.receive_monotonic_s,
                "valid": sample.valid, "link_sent_count": sample.sent_count,
                "link_ack_count": sample.ack_count,
                "link_sent_ping_count": sample.sent_ping_count,
                "link_receive_count": sample.receive_count,
            })
        for sample in observer.queue_samples:
            writer.writerow({
                "kind": "queue", "receive_monotonic_s": sample.receive_monotonic_s,
                "valid": sample.valid, "queue_depth": sample.queue_depth,
                "outstanding_count": sample.outstanding_count,
            })
        for sample in observer.motor_samples:
            writer.writerow({
                "kind": "motor", "receive_monotonic_s": sample.receive_monotonic_s,
                "valid": sample.valid,
                "firmware_timestamp_ms": sample.firmware_timestamp_ms,
                "motor_value_count": sample.value_count,
                "actual_outputs_all_zero": sample.actual_outputs_all_zero,
            })


def _parse_args(argv: Optional[Sequence[str]]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Stage 2B disarmed logging isolation. Never arms or publishes a control command."
        )
    )
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--dry-run", action="store_true")
    mode.add_argument("--observe", action="store_true")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--robot", choices=("nokov1",), default="nokov1")
    parser.add_argument(
        "--profile",
        choices=("baseline_no_mocap", "motor_no_mocap", "motor_broadcast_mocap"),
        default="baseline_no_mocap",
    )
    parser.add_argument("--output-dir", type=Path, default=None)
    return parser.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = _parse_args(argv)
    config_path = args.config.expanduser().resolve()
    config = _load_config(config_path)
    policy = policy_from_config(config)
    profile = profile_from_config(config, args.profile, package_root=PACKAGE_ROOT)
    audited_files = _validate_profile_files(config, profile)
    profile = {**profile, **audited_files}

    if not args.observe:
        report = synthetic_nominal_report(
            profile=args.profile,
            require_motor_outputs=profile["require_motor_outputs"],
            require_mocap=profile["mocap_enabled"],
            policy=policy,
        )
        if args.output_dir is None:
            destination = Path(
                tempfile.mkdtemp(prefix="stage2b_log_stability_dryrun_")
            )
        else:
            destination = args.output_dir.expanduser().resolve()
            _reject_historical_trial_path(destination)
            destination.mkdir(parents=True, exist_ok=False)
        summary = {
            "mode": "offline_dry_run",
            "hardware_io": False,
            "profile_contract": profile,
            "report": report.to_dict(),
        }
        _atomic_json(destination / "disarmed_log_stability_summary.json", summary)
        print(f"Disarmed logging dry-run {'PASSED' if report.passed else 'FAILED'}: {destination}")
        print("No ROS node, radio, publisher, service client, arm, or command was created.")
        print("Props-off and B001 remain BLOCKED.")
        return 0 if report.passed else 2

    if args.output_dir is None:
        raise ValueError("--observe requires a new explicit --output-dir")
    destination = args.output_dir.expanduser().resolve()
    _reject_historical_trial_path(destination)
    destination.mkdir(parents=True, exist_ok=False)

    from hover_tests.identification.cmd_full_state_identification import inspect_ros_graph

    graph = inspect_ros_graph(config, args.robot)
    graph_ready = _logging_graph_ready(graph, args.robot)
    if not graph_ready:
        summary = {
            "mode": "live_subscription_only",
            "hardware_io": True,
            "arm_service_created": False,
            "control_publisher_created": False,
            "profile_contract": profile,
            "graph": graph,
            "report": {
                "scope": "stage2b_disarmed_logging_stability_only",
                "passed": False,
                "failures": [
                    "live immutable server/firmware graph contract failed"
                ],
                "props_off_released": False,
                "b001_released": False,
            },
        }
        _atomic_json(destination / "disarmed_log_stability_summary.json", summary)
        print(f"Disarmed logging observation FAILED: {destination}")
        print("No observation node was created because the graph contract failed.")
        return 2
    observer = SubscriptionOnlyObserver(
        config=config,
        robot_name=args.robot,
        require_motor_outputs=profile["require_motor_outputs"],
        require_mocap=profile["mocap_enabled"],
    )
    control_history: list[dict[str, Any]] = []
    graph_shape_history: list[dict[str, Any]] = []
    interrupted = False
    runtime_error: Optional[str] = None
    discovery_deadline = observer.now() + 2.0
    last_shape: dict[str, Any] = {}
    discovery_ready = False
    try:
        while observer.now() < discovery_deadline:
            observer.spin_once(0.02)
            control_ok, providers = observer.control_publishers_absent()
            shape_ok, shape = observer.graph_shape(
                mocap_enabled=profile["mocap_enabled"]
            )
            last_shape = shape
            if not control_ok:
                control_history.append({"time_s": observer.now(), "providers": providers})
                interrupted = True
                break
            if shape_ok:
                discovery_ready = True
                break
            time.sleep(0.05)
        if not discovery_ready and not interrupted:
            graph_shape_history.append({"time_s": observer.now(), **last_shape})
            interrupted = True

        start = observer.now()
        next_graph_guard = start
        while not interrupted and observer.now() - start < policy.duration_s:
            observer.spin_once(0.02)
            if observer.now() < next_graph_guard:
                continue
            next_graph_guard = observer.now() + 0.10
            control_ok, providers = observer.control_publishers_absent()
            shape_ok, shape = observer.graph_shape(
                mocap_enabled=profile["mocap_enabled"]
            )
            if not control_ok:
                control_history.append({"time_s": observer.now(), "providers": providers})
                interrupted = True
                break
            if not shape_ok:
                graph_shape_history.append({"time_s": observer.now(), **shape})
                interrupted = True
                break
    except (Exception, KeyboardInterrupt) as error:
        runtime_error = repr(error)
        interrupted = True
    finally:
        start = locals().get("start", observer.now())
        end = observer.now()

    report = analyze_disarmed_stability(
        profile=args.profile,
        policy=policy,
        start_monotonic_s=start,
        end_monotonic_s=end,
        pose_samples=observer.pose_samples,
        status_samples=observer.status_samples,
        link_samples=observer.link_samples,
        queue_samples=observer.queue_samples,
        motor_samples=observer.motor_samples,
        mocap_samples=observer.mocap_samples,
        require_motor_outputs=profile["require_motor_outputs"],
        require_mocap=profile["mocap_enabled"],
    )
    failures = list(report.failures)
    if not graph_ready:
        failures.append("live immutable server/firmware graph contract failed")
    if interrupted and runtime_error is None:
        failures.append("control publisher or graph isolation changed during observation")
    if runtime_error is not None:
        failures.append(f"observer runtime error: {runtime_error}")
    summary = {
        "mode": "live_subscription_only",
        "hardware_io": True,
        "arm_service_created": False,
        "control_publisher_created": False,
        "profile_contract": profile,
        "config_sha256": hashlib.sha256(config_path.read_bytes()).hexdigest(),
        "crazyflies_yaml_sha256": hashlib.sha256(
            Path(profile["crazyflies_yaml_file"]).read_bytes()
        ).hexdigest(),
        "server_safety_yaml_sha256": hashlib.sha256(
            Path(profile["server_safety_yaml_file"]).read_bytes()
        ).hexdigest(),
        "graph": graph,
        "control_gate_failures": control_history,
        "graph_shape_failures": graph_shape_history,
        "runtime_error": runtime_error,
        "report": {**report.to_dict(), "passed": not failures, "failures": failures},
        "props_off_released": False,
        "b001_released": False,
    }
    try:
        _write_sample_csv(destination / "disarmed_log_stability_samples.csv", observer)
        _atomic_json(destination / "disarmed_log_stability_summary.json", summary)
    finally:
        observer.close()
    print(f"Disarmed logging observation {'PASSED' if not failures else 'FAILED'}: {destination}")
    print("This result cannot release props-off or B001.")
    return 0 if not failures else 2
