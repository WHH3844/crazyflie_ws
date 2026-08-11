#!/usr/bin/env python3
"""Stage 2B FullState identification entry point.

The default path is a ROS-safe, non-flight dry-run.  The ordering-safe low-level
ground exit is implemented in source and exercised offline, but real execution
remains a hard error until the rebuilt host passes single-aircraft props-off and
low-height tether validation and a reviewed flight executor is implemented.
"""

from __future__ import annotations

import argparse
import dataclasses
import hashlib
import json
import math
import os
import shutil
import sys
import tempfile
import yaml
from datetime import datetime
from pathlib import Path
from typing import Any, Mapping

CRAZYFLIE_TRANSPORT_ROOT = Path(__file__).resolve().parents[2]
if str(CRAZYFLIE_TRANSPORT_ROOT) not in sys.path:
    sys.path.insert(0, str(CRAZYFLIE_TRANSPORT_ROOT))

from hover_tests.identification.full_state_reference import (
    ProfileConfig,
    check_reference_consistency,
    generate_reference,
)
from hover_tests.identification.full_state_message import (
    populate_full_state_message,
    validate_full_state_sample,
)
from hover_tests.identification.low_level_landing import (
    AUDITED_SUPERVISOR_KNOWN_MASK,
    LandingSafetyConfig,
    LowLevelLandingController,
    MocapSample,
    NotifyResult,
    QuinticLandingProfile,
    StatusSample,
    StopDisarmResult,
    SUPERVISOR_INFO_IS_ARMED,
    check_profile_consistency,
)
from hover_tests.recording.stage2b_recorder import (
    STAGE2B_STREAM_FIELDS,
    self_test_rows,
)
from hover_tests.recording.transport_experiment_recorder import (
    AsyncCSVWriter,
    load_experiment_config,
)


PACKAGE_DIR = Path(__file__).resolve().parents[2]
DEFAULT_CONFIG = PACKAGE_DIR / "config" / "cmd_full_state_identification.yaml"
DEFAULT_STAGE2B_SERVER_SAFETY_CONFIG = (
    PACKAGE_DIR / "config" / "stage2b_server_safety.yaml"
)
STAGE2B_ROBOT_NAMES = ("nokov1", "nokov2", "nokov3")
EXPECTED_STAGE2B_ROBOT_URIS = {
    "nokov1": "radio://0/80/2M/E7E7E7E701",
    "nokov2": "radio://0/80/2M/E7E7E7E702",
    "nokov3": "radio://0/80/2M/E7E7E7E703",
}
EXPECTED_STAGE2B_CPU_UIDS = {
    "nokov1": (2359360, 875841297, 859255350),
    "nokov2": (2555957, 875841297, 859255350),
    "nokov3": (2293826, 875841297, 859255350),
}
EXPECTED_FIRMWARE_REVISION_PARTS = (1697829767, 26433)
DEFAULT_STAGE2B_PROPS_OFF_CONFIGS = {
    robot_name: (
        PACKAGE_DIR / "config" / f"stage2b_{robot_name}_crazyflies.yaml"
    )
    for robot_name in STAGE2B_ROBOT_NAMES
}
FULL_STATE_MSG = PACKAGE_DIR.parent / "crazyflie_interfaces" / "msg" / "FullState.msg"
EXPECTED_FULL_STATE_FIELDS = (
    "std_msgs/Header header",
    "geometry_msgs/Pose pose",
    "geometry_msgs/Twist twist",
    "geometry_msgs/Vector3 acc",
)
EXPECTED_FIRMWARE_RELEASE = "2025.09.1"
EXPECTED_FIRMWARE_REVISION = "6532d3876741"
EXPECTED_STATUS_DOCUMENTED_MASK = 0x007F
EXPECTED_STATUS_EXTENSION_BITS = {
    "crashed": 0x0080,
    "high_level_active": 0x0100,
    "trajectory_finished": 0x0200,
    "high_level_disabled": 0x0400,
}
EXPECTED_LANDING_PHASES = (
    "DESCENDING",
    "TOUCHDOWN_CONFIRM",
    "STOP_DISARM",
    "GROUND_VERIFY",
    "PRIORITY_CLEANUP",
    "FINISHED",
)
EXPECTED_STAGE2B_SERVER_PARAMETERS = {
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
UNIMPLEMENTED_RUNTIME_GATES = (
    "preflight_ground_z_distinct_median_std",
    "notify_setpoints_stop_request_mapping",
)


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Stage 2B cmd_full_state response identification. Defaults to a "
            "non-flight dry-run; --execute is safety-blocked by the source audit."
        )
    )
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        "--dry-run", action="store_true",
        help="Generate/validate references and test the recorder without flight (default).",
    )
    mode.add_argument(
        "--execute", action="store_true",
        help="Request real flight; currently rejected by the safety audit gate.",
    )
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--robot", choices=("nokov1", "nokov2", "nokov3"), default=None)
    parser.add_argument("--experiment-id", default="stage2b_001")
    parser.add_argument("--trial-id", default="B001")
    parser.add_argument("--output-dir", type=Path, default=None)
    parser.add_argument(
        "--rosbag-manifest", type=Path, default=None,
        help=(
            "Manifest written by the companion rosbag recorder. It is not used "
            "by dry-run and cannot bypass the current execute safety block."
        ),
    )
    parser.add_argument(
        "--no-graph-check", action="store_true",
        help="Skip the read-only ROS graph inventory during dry-run.",
    )
    return parser.parse_args()


def _require_mapping(value: Any, name: str) -> Mapping[str, Any]:
    if not isinstance(value, Mapping):
        raise ValueError(f"{name} must be a mapping")
    return value


def _uint16_mask(value: Any, name: str) -> int:
    if isinstance(value, bool):
        raise ValueError(f"{name} must be a uint16 integer mask")
    try:
        parsed = int(value, 0) if isinstance(value, str) else int(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} must be a uint16 integer mask") from exc
    if not 0 <= parsed <= 0xFFFF:
        raise ValueError(f"{name} must be within 0x0000..0xffff")
    return parsed


def _exact_config_value(actual: Any, expected: Any) -> bool:
    """Compare YAML values without Python's bool/int equality coercion."""

    return type(actual) is type(expected) and actual == expected


def stage2b_server_safety_config_path(config: Mapping[str, Any]) -> Path:
    """Resolve the explicitly configured Stage 2B-only server overlay."""

    safety = _require_mapping(config.get("safety"), "safety")
    configured = safety.get("server_safety_yaml_file")
    if not isinstance(configured, str) or not configured.strip():
        raise ValueError("safety.server_safety_yaml_file must be a non-empty path")
    path = Path(configured).expanduser()
    if not path.is_absolute():
        path = PACKAGE_DIR.parent / path
    return path.resolve()


def _nested_parameter(params: Mapping[str, Any], dotted_name: str) -> Any:
    value: Any = params
    for component in dotted_name.split("."):
        if not isinstance(value, Mapping) or component not in value:
            raise ValueError(
                f"Stage 2B server overlay is missing parameter {dotted_name}"
            )
        value = value[component]
    return value


def validate_stage2b_server_safety_overlay(config: Mapping[str, Any]) -> Path:
    """Prove the source overlay has every audited Stage 2B parameter."""

    path = stage2b_server_safety_config_path(config)
    if path != DEFAULT_STAGE2B_SERVER_SAFETY_CONFIG.resolve():
        raise ValueError(
            "safety.server_safety_yaml_file must select the audited "
            "crazyflie_transport/config/stage2b_server_safety.yaml"
        )
    if not path.is_file():
        raise ValueError(f"Stage 2B server safety overlay does not exist: {path}")
    content = yaml.safe_load(path.read_text(encoding="utf-8"))
    try:
        params = content["/crazyflie_server"]["ros__parameters"]
    except (KeyError, TypeError) as exc:
        raise ValueError(
            "Stage 2B server safety overlay must contain "
            "/crazyflie_server/ros__parameters"
        ) from exc
    params = _require_mapping(params, "Stage 2B server ros__parameters")
    for name, expected in EXPECTED_STAGE2B_SERVER_PARAMETERS.items():
        actual = _nested_parameter(params, name)
        if not _exact_config_value(actual, expected):
            raise ValueError(
                f"Stage 2B server overlay parameter {name} must be {expected!r}, "
                f"got {actual!r}"
            )
    return path


def stage2b_props_off_config_paths(
    config: Mapping[str, Any],
) -> dict[str, Path]:
    """Resolve the three audited, single-aircraft props-off configurations."""

    safety = _require_mapping(config.get("safety"), "safety")
    configured = _require_mapping(
        safety.get("props_off_crazyflies_yaml_files"),
        "safety.props_off_crazyflies_yaml_files",
    )
    if set(configured) != set(STAGE2B_ROBOT_NAMES):
        raise ValueError(
            "safety.props_off_crazyflies_yaml_files must contain exactly "
            "nokov1, nokov2, and nokov3"
        )
    resolved: dict[str, Path] = {}
    for robot_name in STAGE2B_ROBOT_NAMES:
        configured_path = configured[robot_name]
        if not isinstance(configured_path, str) or not configured_path.strip():
            raise ValueError(
                "safety.props_off_crazyflies_yaml_files."
                f"{robot_name} must be a non-empty path"
            )
        path = Path(configured_path).expanduser()
        if not path.is_absolute():
            path = PACKAGE_DIR.parent / path
        path = path.resolve()
        expected_path = DEFAULT_STAGE2B_PROPS_OFF_CONFIGS[robot_name].resolve()
        if path != expected_path:
            raise ValueError(
                f"props-off config for {robot_name} must select the audited "
                f"{expected_path.name}"
            )
        resolved[robot_name] = path
    return resolved


def validate_stage2b_props_off_configs(
    config: Mapping[str, Any],
) -> dict[str, Path]:
    """Validate identity and PID/mocap settings for each isolated aircraft."""

    paths = stage2b_props_off_config_paths(config)
    configured_robots = _require_mapping(config.get("robots"), "robots")
    for robot_name, path in paths.items():
        if not path.is_file():
            raise ValueError(f"Stage 2B props-off config does not exist: {path}")
        content = _require_mapping(
            yaml.safe_load(path.read_text(encoding="utf-8")), str(path)
        )
        if not _exact_config_value(content.get("fileversion"), 3):
            raise ValueError(f"{path.name} must use crazyflies fileversion 3")
        robots = _require_mapping(content.get("robots"), f"{path.name}.robots")
        if set(robots) != {robot_name}:
            raise ValueError(
                f"{path.name} must list only its target robot {robot_name}"
            )
        robot = _require_mapping(robots[robot_name], f"{path.name}.{robot_name}")
        expected_uri = EXPECTED_STAGE2B_ROBOT_URIS[robot_name]
        main_robot = _require_mapping(
            configured_robots.get(robot_name), f"robots.{robot_name}"
        )
        if main_robot.get("uri") != expected_uri:
            raise ValueError(f"robots.{robot_name}.uri must be {expected_uri}")
        if robot.get("enabled") is not True:
            raise ValueError(f"{path.name} must enable {robot_name}")
        if robot.get("uri") != expected_uri:
            raise ValueError(f"{path.name} must use URI {expected_uri}")
        if robot.get("type") != "cf21_mocap_deck":
            raise ValueError(f"{path.name} must use type cf21_mocap_deck")
        initial_position = robot.get("initial_position")
        if (
            not isinstance(initial_position, list)
            or len(initial_position) != 3
            or any(
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(float(value))
                for value in initial_position
            )
        ):
            raise ValueError(f"{path.name} must provide a finite xyz initial_position")

        robot_types = _require_mapping(
            content.get("robot_types"), f"{path.name}.robot_types"
        )
        robot_type = _require_mapping(
            robot_types.get("cf21_mocap_deck"),
            f"{path.name}.robot_types.cf21_mocap_deck",
        )
        mocap = _require_mapping(
            robot_type.get("motion_capture"),
            f"{path.name}.robot_types.cf21_mocap_deck.motion_capture",
        )
        if (
            mocap.get("tracking") != "vendor"
            or mocap.get("marker") != "mocap_deck"
            or mocap.get("dynamics") != "default"
        ):
            raise ValueError(f"{path.name} must use the audited vendor mocap settings")
        if robot_type.get("big_quad") is not False:
            raise ValueError(f"{path.name} must keep big_quad=false")
        battery = _require_mapping(
            robot_type.get("battery"),
            f"{path.name}.robot_types.cf21_mocap_deck.battery",
        )
        if (
            not _exact_config_value(battery.get("voltage_warning"), 3.8)
            or not _exact_config_value(battery.get("voltage_critical"), 3.7)
        ):
            raise ValueError(f"{path.name} must preserve audited battery thresholds")

        all_config = _require_mapping(content.get("all"), f"{path.name}.all")
        firmware_logging = _require_mapping(
            all_config.get("firmware_logging"),
            f"{path.name}.all.firmware_logging",
        )
        default_topics = _require_mapping(
            firmware_logging.get("default_topics"),
            f"{path.name}.all.firmware_logging.default_topics",
        )
        if firmware_logging.get("enabled") is not True:
            raise ValueError(f"{path.name} must enable firmware logging")
        if not _exact_config_value(
            _nested_parameter(default_topics, "pose.frequency"), 10
        ):
            raise ValueError(f"{path.name} must log pose at 10 Hz")
        if not _exact_config_value(
            _nested_parameter(default_topics, "status.frequency"), 1
        ):
            raise ValueError(f"{path.name} must log Status at 1 Hz")
        firmware_params = _require_mapping(
            all_config.get("firmware_params"),
            f"{path.name}.all.firmware_params",
        )
        if not _exact_config_value(
            _nested_parameter(firmware_params, "commander.enHighLevel"), 1
        ):
            raise ValueError(f"{path.name} must enable the high-level commander")
        if not _exact_config_value(
            _nested_parameter(firmware_params, "stabilizer.estimator"), 2
        ):
            raise ValueError(f"{path.name} must use estimator=2")
        if not _exact_config_value(
            _nested_parameter(firmware_params, "stabilizer.controller"), 1
        ):
            raise ValueError(f"{path.name} must use PID controller=1")
        ext_pos_stddev = _nested_parameter(
            firmware_params, "locSrv.extPosStdDev"
        )
        if type(ext_pos_stddev) is not float or ext_pos_stddev != 0.001:
            raise ValueError(f"{path.name} must use extPosStdDev=0.001")
        ext_quat_stddev = _nested_parameter(
            firmware_params, "locSrv.extQuatStdDev"
        )
        if type(ext_quat_stddev) is not float or ext_quat_stddev != 0.05:
            raise ValueError(f"{path.name} must use extQuatStdDev=0.05")
        if all_config.get("reference_frame") != "world":
            raise ValueError(f"{path.name} must use reference_frame=world")
        broadcasts = _require_mapping(
            all_config.get("broadcasts"), f"{path.name}.all.broadcasts"
        )
        if (
            not _exact_config_value(broadcasts.get("num_repeats"), 15)
            or not _exact_config_value(
                broadcasts.get("delay_between_repeats_ms"), 1
            )
        ):
            raise ValueError(f"{path.name} must preserve audited broadcast settings")
    return paths


def selected_full_state_topics(
    config: Mapping[str, Any], robot_name: str,
) -> dict[str, str]:
    """Return only the selected aircraft's FullState topic for graph gating."""

    topics = _require_mapping(config.get("topics"), "topics")
    configured = _require_mapping(
        topics.get("cmd_full_state"), "topics.cmd_full_state"
    )
    topic = configured.get(robot_name)
    if not isinstance(topic, str) or not topic:
        raise ValueError(f"no cmd_full_state topic configured for {robot_name}")
    return {robot_name: topic}


def validate_config(config: Mapping[str, Any]) -> None:
    """Fail before any ROS/Crazyswarm use if the Stage 2B YAML is inconsistent."""

    experiment = _require_mapping(config.get("experiment"), "experiment")
    if experiment.get("kind") != "cmd_full_state_identification":
        raise ValueError("experiment.kind must be cmd_full_state_identification")
    if experiment.get("dry_run_default") is not True:
        raise ValueError("experiment.dry_run_default must remain true")
    if experiment.get("require_operator_confirmation") is not True:
        raise ValueError("operator confirmation must remain enabled")
    if experiment.get("execute_enabled") is not False:
        raise ValueError("experiment.execute_enabled must remain false while audit is BLOCKED")
    if config.get("safety", {}).get("one_trial_at_a_time") is not True:
        raise ValueError("safety.one_trial_at_a_time must be true")
    if config.get("safety", {}).get("three_vehicle_execution_enabled") is not False:
        raise ValueError("three-vehicle execution must remain disabled")
    if config.get("firmware_reference_logging", {}).get("enabled") is not False:
        raise ValueError("first-round firmware reference logging must remain disabled")

    firmware = _require_mapping(config.get("firmware_contract"), "firmware_contract")
    if str(firmware.get("release", "")).strip() != EXPECTED_FIRMWARE_RELEASE:
        raise ValueError(
            f"firmware_contract.release must be exactly {EXPECTED_FIRMWARE_RELEASE}"
        )
    if str(firmware.get("revision", "")).strip().lower() != EXPECTED_FIRMWARE_REVISION:
        raise ValueError(
            f"firmware_contract.revision must be exactly {EXPECTED_FIRMWARE_REVISION}"
        )
    supervisor = _require_mapping(
        firmware.get("supervisor_info"), "firmware_contract.supervisor_info"
    )
    documented_mask = _uint16_mask(
        supervisor.get("status_msg_documented_mask"),
        "firmware_contract.supervisor_info.status_msg_documented_mask",
    )
    audited_mask = _uint16_mask(
        supervisor.get("audited_firmware_known_mask"),
        "firmware_contract.supervisor_info.audited_firmware_known_mask",
    )
    extension_config = _require_mapping(
        supervisor.get("audited_extension_bits"),
        "firmware_contract.supervisor_info.audited_extension_bits",
    )
    extension_bits = {
        str(name): _uint16_mask(
            value, f"firmware_contract.supervisor_info.audited_extension_bits.{name}"
        )
        for name, value in extension_config.items()
    }
    if documented_mask != EXPECTED_STATUS_DOCUMENTED_MASK:
        raise ValueError("Status.msg documented mask must be exactly 0x007f")
    if audited_mask != AUDITED_SUPERVISOR_KNOWN_MASK:
        raise ValueError("audited firmware known mask must be exactly 0x07ff")
    if extension_bits != EXPECTED_STATUS_EXTENSION_BITS:
        raise ValueError("audited supervisor extension bits do not match revision 6532d3876741")
    stream_hz = float(config["stream"]["identification_single_hz"])
    if stream_hz <= 0.0:
        raise ValueError("identification_single_hz must be positive")
    profile = config["profile"]
    if profile["axis"] not in ("x", "y", "z"):
        raise ValueError("profile.axis must be x, y, or z")
    for key in (
        "hold_before_s", "ramp_up_s", "constant_s", "ramp_down_s", "hold_after_s"
    ):
        if float(profile[key]) < 0.0:
            raise ValueError(f"profile.{key} must be non-negative")
    for robot_name, topic in config["topics"]["cmd_full_state"].items():
        if str(topic).rstrip("/") == "/all/cmd_full_state":
            raise ValueError(
                f"{robot_name} resolves to forbidden broadcast /all/cmd_full_state"
            )
        expected = f"/{robot_name}/cmd_full_state"
        if str(topic) != expected:
            raise ValueError(
                f"Stage 2B requires single-vehicle topic {expected}, got {topic}"
            )

    landing = _require_mapping(config.get("landing"), "landing")
    if landing.get("mode") != "low_level_full_state_only":
        raise ValueError("landing.mode must be low_level_full_state_only")
    if landing.get("high_level_land_enabled") is not False:
        raise ValueError("high-level land must remain disabled for Stage 2B")
    if landing.get("ground_z_source") != "preflight_distinct_mocap_median":
        raise ValueError("landing ground_z must come from preflight mocap calibration")
    if landing.get("runtime_executor_implemented") is not False:
        raise ValueError(
            "landing.runtime_executor_implemented must remain false until hardware gates pass"
        )
    if tuple(landing.get("unimplemented_runtime_gates", ())) != UNIMPLEMENTED_RUNTIME_GATES:
        raise ValueError("landing.unimplemented_runtime_gates must list the blocked integrations")
    ground_sample_count = landing.get("ground_z_sample_count")
    if (
        isinstance(ground_sample_count, bool)
        or not isinstance(ground_sample_count, int)
        or ground_sample_count < 2
    ):
        raise ValueError("landing.ground_z_sample_count must be an integer of at least 2")
    ground_max_std = float(landing["ground_z_max_std_m"])
    if not math.isfinite(ground_max_std) or ground_max_std <= 0.0:
        raise ValueError("landing.ground_z_max_std_m must be finite and positive")
    notify_valid_ms = landing.get("notify_setpoints_stop_valid_ms")
    if (
        isinstance(notify_valid_ms, bool)
        or not isinstance(notify_valid_ms, int)
        or notify_valid_ms < 0
    ):
        raise ValueError(
            "landing.notify_setpoints_stop_valid_ms must be a non-negative integer"
        )
    penetration = float(landing["reference_below_ground_m"])
    minimum_touchdown_penetration = float(
        landing["touchdown_min_reference_below_ground_m"]
    )
    maximum_penetration = float(landing["maximum_below_ground_reference_m"])
    if not 0.0 < minimum_touchdown_penetration <= penetration <= maximum_penetration:
        raise ValueError(
            "landing touchdown/reference below-ground depths must be positive and bounded"
        )
    for key in (
        "max_speed_mps",
        "max_accel_mps2",
        "min_duration_s",
        "touchdown_min_duration_s",
        "stop_disarm_timeout_s",
        "notify_timeout_s",
    ):
        if float(landing[key]) <= 0.0:
            raise ValueError(f"landing.{key} must be positive")
    safety = _require_mapping(config.get("safety"), "safety")
    if safety.get("require_cpp_backend") is not True:
        raise ValueError("Stage 2B requires the audited C++ backend")
    if safety.get("require_broadcast_control_disabled") is not True:
        raise ValueError("Stage 2B must require broadcast control to be disabled")
    if safety.get("require_latched_stop_until_restart") is not True:
        raise ValueError("Stage 2B must latch stop/disarm until server restart")
    if safety.get("require_stop_latch_before_notify") is not True:
        raise ValueError("Stage 2B must reject notify before the stop/disarm latch")
    if safety.get("require_confirmed_arm_before_control") is not True:
        raise ValueError(
            "Stage 2B must require a confirmed arm in the current server run"
        )
    validate_stage2b_server_safety_overlay(config)
    validate_stage2b_props_off_configs(config)


def profile_from_config(config: Mapping[str, Any]) -> ProfileConfig:
    profile = config["profile"]
    return ProfileConfig(
        axis=str(profile["axis"]),
        target_velocity_mps=float(profile["target_velocity_mps"]),
        hold_before_s=float(profile["hold_before_s"]),
        ramp_up_s=float(profile["ramp_up_s"]),
        constant_s=float(profile["constant_s"]),
        ramp_down_s=float(profile["ramp_down_s"]),
        hold_after_s=float(profile["hold_after_s"]),
        sample_rate_hz=float(config["stream"]["identification_single_hz"]),
    )


def landing_from_config(
    config: Mapping[str, Any], *, ground_z_m: float
) -> tuple[QuinticLandingProfile, LandingSafetyConfig]:
    landing = config["landing"]
    safety = config["safety"]
    profile = QuinticLandingProfile(
        start_z=float(config["vehicle"]["height_m"]),
        target_z=ground_z_m - float(landing["reference_below_ground_m"]),
        hold_xy=(0.0, 0.0),
        orientation_xyzw=(0.0, 0.0, 0.0, 1.0),
        max_speed_mps=float(landing["max_speed_mps"]),
        max_accel_mps2=float(landing["max_accel_mps2"]),
        min_duration_s=float(landing["min_duration_s"]),
    )
    landing_safety = LandingSafetyConfig(
        max_mocap_age_s=float(safety["max_mocap_age_s"]),
        max_status_age_s=float(safety["max_status_age_s"]),
        max_mocap_interval_s=float(landing["max_mocap_interval_s"]),
        touchdown_height_above_ground_m=float(
            landing["touchdown_height_above_ground_m"]
        ),
        touchdown_height_below_ground_m=float(
            landing["touchdown_height_below_ground_m"]
        ),
        touchdown_max_vertical_speed_mps=float(
            landing["touchdown_max_vertical_speed_mps"]
        ),
        touchdown_max_horizontal_speed_mps=float(
            landing["touchdown_max_horizontal_speed_mps"]
        ),
        touchdown_max_xy_error_m=float(landing["touchdown_max_xy_error_m"]),
        touchdown_min_samples=int(landing["touchdown_min_samples"]),
        touchdown_min_duration_s=float(landing["touchdown_min_duration_s"]),
        touchdown_confirmation_timeout_s=float(
            landing["touchdown_confirmation_timeout_s"]
        ),
        minimum_below_ground_reference_m=float(
            landing["touchdown_min_reference_below_ground_m"]
        ),
        maximum_below_ground_reference_m=float(
            landing["maximum_below_ground_reference_m"]
        ),
        min_mocap_z_m=float(safety.get("minimum_mocap_z_m", -0.20)),
        max_mocap_z_m=float(safety["maximum_height_m"]),
        max_xy_error_m=float(safety["max_position_error_m"]),
        stop_disarm_retry_interval_s=float(
            landing["stop_disarm_retry_interval_s"]
        ),
        stop_disarm_timeout_s=float(landing["stop_disarm_timeout_s"]),
        disarm_clear_samples=int(landing["disarm_clear_samples"]),
        audited_supervisor_known_mask=_uint16_mask(
            config["firmware_contract"]["supervisor_info"][
                "audited_firmware_known_mask"
            ],
            "firmware_contract.supervisor_info.audited_firmware_known_mask",
        ),
        notify_retry_interval_s=float(landing["notify_retry_interval_s"]),
        notify_timeout_s=float(landing["notify_timeout_s"]),
    )
    return profile, landing_safety


def _validate_ros_full_state_messages(samples: Any) -> int:
    """Construct real ROS messages without creating a node or publisher."""

    from builtin_interfaces.msg import Time
    from crazyflie_interfaces.msg import FullState

    count = 0
    for sample in samples:
        validate_full_state_sample(sample)
        stamp = Time()
        seconds = max(0.0, float(getattr(sample, "time_s", 0.0)))
        stamp.sec = int(seconds)
        stamp.nanosec = int(round((seconds - stamp.sec) * 1e9)) % 1_000_000_000
        populate_full_state_message(
            FullState(), sample, stamp=stamp, frame_id="/world"
        )
        count += 1
    return count


def simulate_landing_contract(
    config: Mapping[str, Any], *, sample_rate_hz: float
) -> dict[str, Any]:
    """Exercise the full ground-relative state order without ROS or hardware."""

    ground_z = float(config["landing"]["dry_run_nominal_ground_z_m"])
    profile, safety = landing_from_config(config, ground_z_m=ground_z)
    consistency = check_profile_consistency(profile)
    if not consistency.passed:
        raise RuntimeError(f"Landing reference consistency failed: {consistency}")
    controller = LowLevelLandingController(
        profile,
        ground_z_m=ground_z,
        start_time_s=0.0,
        safety=safety,
    )
    dt = 1.0 / sample_rate_hz
    maximum_steps = int(
        math.ceil(
            (profile.duration_s
             + safety.touchdown_confirmation_timeout_s
             + safety.stop_disarm_timeout_s
             + safety.notify_timeout_s
             + 2.0)
            * sample_rate_hz
        )
    )
    pending_stop_result = None
    pending_notify_result = None
    armed = True
    phases: list[str] = []
    stop_request_count = 0
    notify_request_count = 0
    mapped_command_count = 0

    from builtin_interfaces.msg import Time
    from crazyflie_interfaces.msg import FullState

    for sequence in range(maximum_steps):
        now = sequence * dt
        reference = profile.sample(now)
        actual_z = max(reference.position[2], ground_z)
        decision = controller.step(
            now_s=now,
            mocap=MocapSample(
                sample_id=f"dry-mocap-{sequence}",
                timestamp_s=now,
                position=(profile.hold_xy[0], profile.hold_xy[1], actual_z),
            ),
            status=StatusSample(
                sample_id=f"dry-status-{sequence}",
                timestamp_s=now,
                supervisor_info=SUPERVISOR_INFO_IS_ARMED if armed else 0,
                valid=True,
            ),
            stop_disarm_result=pending_stop_result,
            notify_result=pending_notify_result,
        )
        pending_stop_result = None
        pending_notify_result = None
        validate_full_state_sample(decision.command)
        stamp = Time()
        stamp.sec = int(max(0.0, now))
        stamp.nanosec = int(round((max(0.0, now) - stamp.sec) * 1e9)) % 1_000_000_000
        populate_full_state_message(
            FullState(), decision.command, stamp=stamp, frame_id="/world"
        )
        mapped_command_count += 1
        if not phases or phases[-1] != decision.phase.value:
            phases.append(decision.phase.value)
        if decision.request_stop_disarm:
            stop_request_count += 1
            armed = False
            pending_stop_result = StopDisarmResult(
                request_id=f"dry-stop-{stop_request_count}",
                timestamp_s=now + dt,
                accepted=True,
                firmware_response_received=True,
                low_level_quiesced=True,
                stop_link_acked=True,
            )
        if decision.request_notify:
            notify_request_count += 1
            pending_notify_result = NotifyResult(
                request_id=f"dry-notify-{notify_request_count}",
                timestamp_s=now + dt,
                accepted=True,
                link_acked=True,
                message="dry-run exact notify ACK fixture",
            )
        if decision.finished:
            failures = []
            if tuple(phases) != EXPECTED_LANDING_PHASES:
                failures.append(
                    "landing phase order differed from the audited nominal contract"
                )
            if stop_request_count != 1:
                failures.append("nominal landing must issue exactly one stop/disarm request")
            if notify_request_count != 1:
                failures.append("nominal landing must issue exactly one notify request")
            return {
                "passed": not failures,
                "failures": failures,
                "ground_z_m": ground_z,
                "reference_target_z_m": profile.target_z,
                "duration_s": profile.duration_s,
                "profile_consistency": _jsonable(consistency),
                "phases": phases,
                "stop_disarm_request_count": stop_request_count,
                "notify_request_count": notify_request_count,
                "mapped_command_count": mapped_command_count,
                "final_phase": decision.phase.value,
            }
    raise RuntimeError("Landing dry-run state machine did not reach FINISHED")


def _jsonable(value: Any) -> Any:
    if dataclasses.is_dataclass(value):
        return dataclasses.asdict(value)
    if isinstance(value, Mapping):
        return {str(key): _jsonable(item) for key, item in value.items()}
    if isinstance(value, (tuple, list)):
        return [_jsonable(item) for item in value]
    if hasattr(value, "item"):
        return value.item()
    return value


def _consistency_passed(report: Any) -> bool:
    data = _jsonable(report)
    if isinstance(data, Mapping):
        for key in ("passed", "is_consistent", "valid"):
            if key in data:
                return bool(data[key])
        error_keys = [key for key in data if "error" in key and "max" in key]
        if error_keys:
            return all(float(data[key]) >= 0.0 for key in error_keys)
    return True


def inspect_full_state_interface() -> dict[str, Any]:
    result = {
        "source_path": str(FULL_STATE_MSG),
        "source_exists": FULL_STATE_MSG.exists(),
        "expected_fields": list(EXPECTED_FULL_STATE_FIELDS),
        "source_matches_expected": False,
        "python_message_importable": False,
        "python_message_type": "crazyflie_interfaces/msg/FullState",
    }
    if FULL_STATE_MSG.exists():
        lines = [
            line.strip() for line in FULL_STATE_MSG.read_text(encoding="utf-8").splitlines()
            if line.strip() and not line.lstrip().startswith("#")
        ]
        result["source_matches_expected"] = tuple(lines) == EXPECTED_FULL_STATE_FIELDS
    try:
        from crazyflie_interfaces.msg import FullState as FullStateMessage
        result["python_message_importable"] = True
        result["python_message_class"] = FullStateMessage.__name__
    except ImportError as exc:
        result["python_import_error"] = repr(exc)
    return result


def inspect_ros_graph(
    config: Mapping[str, Any], robot_name: str
) -> dict[str, Any]:
    """Read the selected robot and server; never create a flight publisher/client."""

    expected = selected_full_state_topics(config, robot_name)
    props_off_path = stage2b_props_off_config_paths(config)[robot_name]
    result: dict[str, Any] = {
        "attempted": True,
        "selected_robot": robot_name,
        "semantics": (
            "read-only topic/type and server-parameter inventory; no flight "
            "publisher/client and no Crazyswarm instance"
        ),
        "topics": {},
        "server_parameters": {},
        "robot_inventory": {},
        "declared_robot_uri_parameters": [],
        "live_firmware_readback": {},
        "props_off_crazyflies_config": {
            "source_path": str(props_off_path),
            "sha256": hashlib.sha256(props_off_path.read_bytes()).hexdigest(),
            "only_robot": robot_name,
        },
    }
    rclpy_module: Any = None
    node: Any = None
    try:
        os.environ.setdefault(
            "ROS_LOG_DIR", tempfile.mkdtemp(prefix="stage2b_ros_graph_log_")
        )
        import rclpy as rclpy_module
        from rcl_interfaces.msg import ParameterType
        from rcl_interfaces.srv import (
            DescribeParameters,
            GetParameters,
            ListParameters,
        )

        rclpy_module.init(args=None)
        node = rclpy_module.create_node("stage2b_full_state_dry_run_audit")
        rclpy_module.spin_once(node, timeout_sec=0.2)
        inventory = dict(node.get_topic_names_and_types())
        for selected_name, topic in expected.items():
            types = list(inventory.get(topic, []))
            result["topics"][selected_name] = {
                "topic": topic,
                "types": types,
                "present": bool(types),
                "type_matches": "crazyflie_interfaces/msg/FullState" in types,
            }

        parameter_client = node.create_client(
            GetParameters, "/crazyflie_server/get_parameters"
        )
        descriptor_client = node.create_client(
            DescribeParameters, "/crazyflie_server/describe_parameters"
        )
        list_client = node.create_client(
            ListParameters, "/crazyflie_server/list_parameters"
        )
        if not parameter_client.wait_for_service(timeout_sec=0.5):
            raise RuntimeError(
                "/crazyflie_server/get_parameters is unavailable; the explicit "
                "Stage 2B safety overlay cannot be verified"
            )
        if not descriptor_client.wait_for_service(timeout_sec=0.5):
            raise RuntimeError(
                "/crazyflie_server/describe_parameters is unavailable; "
                "parameter read-only descriptors cannot be verified"
            )
        if not list_client.wait_for_service(timeout_sec=0.5):
            raise RuntimeError(
                "/crazyflie_server/list_parameters is unavailable; selected-only "
                "robot inventory cannot be verified"
            )
        safety_parameter_names = list(EXPECTED_STAGE2B_SERVER_PARAMETERS)
        selected_uri_parameter_name = f"robots.{robot_name}.uri"
        live_firmware_parameter_names = [
            f"{robot_name}.params.stabilizer.controller",
            f"{robot_name}.params.firmware.revision0",
            f"{robot_name}.params.firmware.revision1",
            f"{robot_name}.params.firmware.modified",
            f"{robot_name}.params.cpu.id0",
            f"{robot_name}.params.cpu.id1",
            f"{robot_name}.params.cpu.id2",
        ]
        parameter_names = (
            safety_parameter_names
            + [selected_uri_parameter_name]
            + live_firmware_parameter_names
        )
        parameter_request = GetParameters.Request()
        parameter_request.names = list(parameter_names)
        descriptor_request = DescribeParameters.Request()
        descriptor_request.names = list(parameter_names)
        list_request = ListParameters.Request()
        list_request.prefixes = ["robots"]
        list_request.depth = ListParameters.Request.DEPTH_RECURSIVE
        parameter_future = parameter_client.call_async(parameter_request)
        rclpy_module.spin_until_future_complete(
            node, parameter_future, timeout_sec=1.0
        )
        if not parameter_future.done() or parameter_future.result() is None:
            raise RuntimeError("timed out reading /crazyflie_server safety parameters")
        values = parameter_future.result().values
        if len(values) != len(parameter_request.names):
            raise RuntimeError("server returned an incomplete parameter response")
        descriptor_future = descriptor_client.call_async(descriptor_request)
        rclpy_module.spin_until_future_complete(
            node, descriptor_future, timeout_sec=1.0
        )
        if not descriptor_future.done() or descriptor_future.result() is None:
            raise RuntimeError(
                "timed out reading /crazyflie_server parameter descriptors"
            )
        descriptors = descriptor_future.result().descriptors
        if len(descriptors) != len(descriptor_request.names):
            raise RuntimeError(
                "server returned an incomplete parameter descriptor response"
            )
        list_future = list_client.call_async(list_request)
        rclpy_module.spin_until_future_complete(
            node, list_future, timeout_sec=1.0
        )
        if not list_future.done() or list_future.result() is None:
            raise RuntimeError(
                "timed out listing /crazyflie_server robot parameters"
            )
        declared_names = set(list_future.result().result.names)
        declared_robot_uri_parameters = sorted(
            name
            for name in declared_names
            if name.startswith("robots.") and name.endswith(".uri")
        )
        result["declared_robot_uri_parameters"] = declared_robot_uri_parameters

        for name, value, descriptor in zip(
            safety_parameter_names,
            values[:len(safety_parameter_names)],
            descriptors[:len(safety_parameter_names)],
        ):
            actual: Any = None
            if value.type == ParameterType.PARAMETER_BOOL:
                actual = bool(value.bool_value)
            elif value.type == ParameterType.PARAMETER_INTEGER:
                actual = int(value.integer_value)
            elif value.type == ParameterType.PARAMETER_DOUBLE:
                actual = float(value.double_value)
            expected_value = EXPECTED_STAGE2B_SERVER_PARAMETERS[name]
            matches = (
                type(actual) is type(expected_value)
                and (
                    not isinstance(expected_value, float)
                    or math.isclose(
                        actual, expected_value, rel_tol=0.0, abs_tol=1e-9
                    )
                )
                and actual == expected_value
            )
            result["server_parameters"][name] = {
                "parameter": name,
                "expected": expected_value,
                "value": actual,
                "present": value.type != ParameterType.PARAMETER_NOT_SET,
                "matches": matches,
                "read_only": descriptor.read_only is True,
            }
        robot_start = len(safety_parameter_names)
        robot_end = robot_start + 1
        selected_uri_value = values[robot_start]
        selected_uri_descriptor = descriptors[robot_start]
        for inventory_name in STAGE2B_ROBOT_NAMES:
            expected_present = inventory_name == robot_name
            parameter_name = f"robots.{inventory_name}.uri"
            present = parameter_name in declared_names
            uri = (
                str(selected_uri_value.string_value)
                if expected_present
                and selected_uri_value.type == ParameterType.PARAMETER_STRING
                else None
            )
            expected_uri = (
                EXPECTED_STAGE2B_ROBOT_URIS[inventory_name]
                if expected_present else None
            )
            isolation_matches = (
                present
                and selected_uri_value.type == ParameterType.PARAMETER_STRING
                and uri == expected_uri
                if expected_present else not present
            )
            result["robot_inventory"][inventory_name] = {
                "parameter": parameter_name,
                "expected_present": expected_present,
                "present": present,
                "expected_uri": expected_uri,
                "uri": uri,
                "isolation_matches": isolation_matches,
                "read_only": (
                    selected_uri_descriptor.read_only is True
                    if expected_present else False
                ),
            }
        expected_live_values = {
            "stabilizer.controller": 1,
            "firmware.revision0": EXPECTED_FIRMWARE_REVISION_PARTS[0],
            "firmware.revision1": EXPECTED_FIRMWARE_REVISION_PARTS[1],
            "firmware.modified": 0,
            "cpu.id0": EXPECTED_STAGE2B_CPU_UIDS[robot_name][0],
            "cpu.id1": EXPECTED_STAGE2B_CPU_UIDS[robot_name][1],
            "cpu.id2": EXPECTED_STAGE2B_CPU_UIDS[robot_name][2],
        }
        firmware_values = values[robot_end:]
        firmware_descriptors = descriptors[robot_end:]
        for parameter_name, value, descriptor in zip(
            live_firmware_parameter_names,
            firmware_values,
            firmware_descriptors,
        ):
            short_name = parameter_name.split(".params.", 1)[1]
            actual = (
                int(value.integer_value)
                if value.type == ParameterType.PARAMETER_INTEGER else None
            )
            expected_value = expected_live_values[short_name]
            result["live_firmware_readback"][short_name] = {
                "parameter": parameter_name,
                "expected": expected_value,
                "value": actual,
                "present": value.type != ParameterType.PARAMETER_NOT_SET,
                "type_matches": value.type == ParameterType.PARAMETER_INTEGER,
                "matches": (
                    value.type == ParameterType.PARAMETER_INTEGER
                    and actual == expected_value
                ),
                "read_only": descriptor.read_only is True,
                "source_semantics": (
                    "fresh, no-TOC-cache server-start CRTP readback published "
                    "read-only with ROS overrides ignored"
                ),
            }
    except Exception as exc:
        result["error"] = repr(exc)
        for selected_name, topic in expected.items():
            result["topics"][selected_name] = {
                "topic": topic, "types": [], "present": False,
                "type_matches": False,
            }
        for name, expected_value in EXPECTED_STAGE2B_SERVER_PARAMETERS.items():
            result["server_parameters"].setdefault(name, {
                "parameter": name,
                "expected": expected_value,
                "value": None,
                "present": False,
                "matches": False,
                "read_only": False,
            })
        for inventory_name in STAGE2B_ROBOT_NAMES:
            result["robot_inventory"].setdefault(inventory_name, {
                "parameter": f"robots.{inventory_name}.uri",
                "expected_present": inventory_name == robot_name,
                "present": False,
                "expected_uri": (
                    EXPECTED_STAGE2B_ROBOT_URIS[inventory_name]
                    if inventory_name == robot_name else None
                ),
                "uri": None,
                "isolation_matches": False,
                "read_only": False,
            })
        expected_live_values = {
            "stabilizer.controller": 1,
            "firmware.revision0": EXPECTED_FIRMWARE_REVISION_PARTS[0],
            "firmware.revision1": EXPECTED_FIRMWARE_REVISION_PARTS[1],
            "firmware.modified": 0,
            "cpu.id0": EXPECTED_STAGE2B_CPU_UIDS[robot_name][0],
            "cpu.id1": EXPECTED_STAGE2B_CPU_UIDS[robot_name][1],
            "cpu.id2": EXPECTED_STAGE2B_CPU_UIDS[robot_name][2],
        }
        for short_name, expected_value in expected_live_values.items():
            result["live_firmware_readback"].setdefault(short_name, {
                "parameter": f"{robot_name}.params.{short_name}",
                "expected": expected_value,
                "value": None,
                "present": False,
                "type_matches": False,
                "matches": False,
                "read_only": False,
                "source_semantics": (
                    "fresh, no-TOC-cache server-start CRTP readback published "
                    "read-only with ROS overrides ignored"
                ),
            })
    finally:
        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass
        if rclpy_module is not None:
            try:
                if rclpy_module.ok():
                    rclpy_module.shutdown()
            except Exception:
                pass
    return result


def ros_graph_ready(graph: Mapping[str, Any]) -> bool:
    """Require selected FullState, safety overlay, and one live CF connection."""

    if graph.get("attempted") is not True or graph.get("error"):
        return False
    selected_robot = graph.get("selected_robot")
    topics = graph.get("topics")
    if (
        selected_robot not in STAGE2B_ROBOT_NAMES
        or not isinstance(topics, Mapping)
        or set(topics) != {selected_robot}
    ):
        return False
    selected_topic = topics[selected_robot]
    topics_ready = (
        isinstance(selected_topic, Mapping)
        and selected_topic.get("topic") == f"/{selected_robot}/cmd_full_state"
        and isinstance(selected_topic.get("types"), list)
        and "crazyflie_interfaces/msg/FullState"
        in selected_topic.get("types", [])
        and selected_topic.get("present") is True
        and selected_topic.get("type_matches") is True
    )
    parameters = graph.get("server_parameters")
    parameters_ready = (
        isinstance(parameters, Mapping)
        and set(parameters) == set(EXPECTED_STAGE2B_SERVER_PARAMETERS)
        and all(
            isinstance(value, Mapping)
            and value.get("parameter") == name
            and _exact_config_value(
                value.get("expected"), EXPECTED_STAGE2B_SERVER_PARAMETERS[name]
            )
            and _exact_config_value(
                value.get("value"), EXPECTED_STAGE2B_SERVER_PARAMETERS[name]
            )
            and value.get("present") is True
            and value.get("matches") is True
            and value.get("read_only") is True
            for name, value in parameters.items()
        )
    )
    inventory = graph.get("robot_inventory")

    def inventory_entry_ready(name: str, value: Any) -> bool:
        if not isinstance(value, Mapping):
            return False
        if name == selected_robot:
            expected_uri = EXPECTED_STAGE2B_ROBOT_URIS[name]
            return (
                value.get("parameter") == f"robots.{name}.uri"
                and value.get("expected_present") is True
                and value.get("present") is True
                and value.get("expected_uri") == expected_uri
                and value.get("uri") == expected_uri
                and value.get("isolation_matches") is True
                and value.get("read_only") is True
            )
        return (
            value.get("parameter") == f"robots.{name}.uri"
            and value.get("expected_present") is False
            and value.get("present") is False
            and value.get("expected_uri") is None
            and value.get("uri") is None
            and value.get("isolation_matches") is True
        )

    inventory_ready = (
        isinstance(inventory, Mapping)
        and set(inventory) == set(STAGE2B_ROBOT_NAMES)
        and graph.get("declared_robot_uri_parameters")
        == [f"robots.{selected_robot}.uri"]
        and {
            name for name, value in inventory.items()
            if isinstance(value, Mapping) and value.get("present") is True
        } == {selected_robot}
        and all(
            inventory_entry_ready(name, value)
            for name, value in inventory.items()
        )
    )
    props_off_evidence = graph.get("props_off_crazyflies_config")
    expected_props_off_path = (
        DEFAULT_STAGE2B_PROPS_OFF_CONFIGS.get(str(selected_robot))
        if selected_robot in STAGE2B_ROBOT_NAMES else None
    )
    props_off_ready = (
        isinstance(props_off_evidence, Mapping)
        and expected_props_off_path is not None
        and props_off_evidence.get("only_robot") == selected_robot
        and props_off_evidence.get("source_path")
        == str(expected_props_off_path.resolve())
        and props_off_evidence.get("sha256")
        == hashlib.sha256(expected_props_off_path.read_bytes()).hexdigest()
    )
    live_firmware = graph.get("live_firmware_readback")
    expected_live_names = {
        "stabilizer.controller",
        "firmware.revision0",
        "firmware.revision1",
        "firmware.modified",
        "cpu.id0",
        "cpu.id1",
        "cpu.id2",
    }
    expected_live_values = {
        "stabilizer.controller": 1,
        "firmware.revision0": EXPECTED_FIRMWARE_REVISION_PARTS[0],
        "firmware.revision1": EXPECTED_FIRMWARE_REVISION_PARTS[1],
        "firmware.modified": 0,
        "cpu.id0": EXPECTED_STAGE2B_CPU_UIDS[str(selected_robot)][0],
        "cpu.id1": EXPECTED_STAGE2B_CPU_UIDS[str(selected_robot)][1],
        "cpu.id2": EXPECTED_STAGE2B_CPU_UIDS[str(selected_robot)][2],
    }
    live_firmware_ready = (
        isinstance(live_firmware, Mapping)
        and set(live_firmware) == expected_live_names
        and all(
            isinstance(value, Mapping)
            and value.get("parameter")
            == f"{selected_robot}.params.{name}"
            and _exact_config_value(value.get("expected"), expected_live_values[name])
            and _exact_config_value(value.get("value"), expected_live_values[name])
            and value.get("present") is True
            and value.get("type_matches") is True
            and value.get("matches") is True
            and value.get("read_only") is True
            for name, value in live_firmware.items()
        )
    )
    return (
        topics_ready
        and parameters_ready
        and inventory_ready
        and props_off_ready
        and live_firmware_ready
    )


def validate_recording_manifest(
    manifest: Mapping[str, Any],
    *,
    experiment_id: str,
    trial_id: str,
    required_topics: list[str],
    check_process: bool = True,
) -> dict[str, Any]:
    """Validate the live rosbag handshake required by any future flight path.

    This does not enable real execution.  It makes the intended cross-process
    contract explicit and testable while the source-audit gate remains closed.
    """

    failures: list[str] = []
    if manifest.get("experiment_id") != experiment_id:
        failures.append("experiment_id mismatch")
    if manifest.get("trial_id") != trial_id:
        failures.append("trial_id mismatch")
    if manifest.get("state") != "recording":
        failures.append("rosbag state is not recording")
    if manifest.get("ready_for_flight") is not True:
        failures.append("rosbag recorder has not asserted ready_for_flight")

    requested = set(str(topic) for topic in manifest.get("topics", []))
    missing = sorted(set(required_topics) - requested)
    if missing:
        failures.append("required topics were not requested: " + ", ".join(missing))

    pid = manifest.get("process_pid")
    if not isinstance(pid, int) or pid <= 0:
        failures.append("rosbag process_pid is missing or invalid")
    elif check_process:
        try:
            os.kill(pid, 0)
        except (OSError, ValueError):
            failures.append("rosbag process is not alive")

    bag_path = manifest.get("bag_path")
    if not bag_path or not Path(str(bag_path)).is_dir():
        failures.append("rosbag output directory is not present")

    return {
        "passed": not failures,
        "failures": failures,
        "experiment_id": experiment_id,
        "trial_id": trial_id,
        "required_topics": list(required_topics),
    }


def run_dry_run(
    config_path: Path,
    config: Mapping[str, Any],
    robot_name: str,
    experiment_id: str,
    trial_id: str,
    output_dir: Path | None = None,
    *,
    graph_check: bool = True,
) -> tuple[Path, dict[str, Any]]:
    """Generate all reference rows and prove queue shutdown without flight I/O."""

    validate_config(config)
    server_safety_config = stage2b_server_safety_config_path(config)
    props_off_configs = stage2b_props_off_config_paths(config)
    if robot_name not in props_off_configs:
        raise ValueError(f"no Stage 2B props-off config for {robot_name}")
    props_off_config = props_off_configs[robot_name]
    profile = profile_from_config(config)
    initial_position = (0.0, 0.0, float(config["vehicle"]["height_m"]))
    trajectory = generate_reference(
        profile,
        initial_position=initial_position,
        orientation=(0.0, 0.0, 0.0, 1.0),
    )
    consistency = check_reference_consistency(trajectory)
    if not _consistency_passed(consistency):
        raise RuntimeError(f"Reference consistency failed: {_jsonable(consistency)}")
    full_state_mapping_count = _validate_ros_full_state_messages(trajectory.samples)
    landing_contract = simulate_landing_contract(
        config, sample_rate_hz=float(config["stream"]["identification_single_hz"])
    )

    if output_dir is None:
        destination = Path(tempfile.mkdtemp(prefix="stage2b_dry_run_"))
    else:
        destination = output_dir.expanduser().resolve()
        destination.mkdir(parents=True, exist_ok=False)
    shutil.copy2(config_path, destination / "cmd_full_state_identification.yaml")
    shutil.copy2(
        server_safety_config, destination / "stage2b_server_safety.yaml"
    )
    shutil.copy2(props_off_config, destination / props_off_config.name)

    writer = AsyncCSVWriter(
        destination,
        STAGE2B_STREAM_FIELDS,
        queue_capacity=int(config["recording"]["queue_capacity"]),
        batch_size=int(config["recording"]["batch_size"]),
        flush_interval_s=float(config["recording"]["flush_interval_s"]),
    )
    try:
        rows = self_test_rows(robot_name, config, trajectory.samples)
        for row in rows:
            row["experiment_id"] = experiment_id
            row["trial_id"] = trial_id
            if not writer.enqueue("full_state_commands", row):
                raise RuntimeError("Dry-run recorder queue unexpectedly filled")
    finally:
        writer.close()
    writer_stats = writer.snapshot()

    interface = inspect_full_state_interface()
    graph = (
        inspect_ros_graph(config, robot_name)
        if graph_check else {
            "attempted": False,
            "status": "skipped",
            "reason": "--no-graph-check",
        }
    )
    interface_ready = all(
        interface.get(key) is True
        for key in (
            "source_exists", "source_matches_expected", "python_message_importable"
        )
    )
    offline_checks_passed = (
        _consistency_passed(consistency)
        and interface_ready
        and full_state_mapping_count == len(trajectory.samples)
        and landing_contract["passed"] is True
        and writer_stats["drop_count_total"] == 0
        and writer_stats["written_total"] == len(trajectory.samples)
    )
    runtime_graph_ready = ros_graph_ready(graph) if graph_check else None
    overall_passed = offline_checks_passed and (
        runtime_graph_ready is True if graph_check else True
    )
    blocked_reasons = [
        str(config["experiment"].get("execute_block_reason", "source audit is BLOCKED"))
    ]
    if not interface_ready:
        blocked_reasons.append("FullState source/import contract check failed")
    if graph_check and runtime_graph_ready is not True:
        blocked_reasons.append(
            "selected cmd_full_state topic/type, single-aircraft live robot "
            "inventory, or Stage 2B server safety parameters are not ready"
        )
    if not graph_check:
        blocked_reasons.append(
            "ROS graph check was skipped; this result is offline-only"
        )

    summary = {
        "created_at": datetime.now().astimezone().isoformat(),
        "mode": "dry_run",
        "flight_actions_performed": False,
        "arm_called": False,
        "takeoff_called": False,
        "full_state_published": False,
        "robot_name": robot_name,
        "experiment_id": experiment_id,
        "trial_id": trial_id,
        "profile": _jsonable(profile),
        "firmware_contract": _jsonable(config["firmware_contract"]),
        "server_safety_overlay": {
            "source_path": str(server_safety_config),
            "copied_path": str(destination / "stage2b_server_safety.yaml"),
            "expected_parameters": _jsonable(
                EXPECTED_STAGE2B_SERVER_PARAMETERS
            ),
        },
        "props_off_crazyflies_config": {
            "source_path": str(props_off_config),
            "copied_path": str(destination / props_off_config.name),
            "sha256": hashlib.sha256(
                (destination / props_off_config.name).read_bytes()
            ).hexdigest(),
            "only_robot": robot_name,
            "expected_uri": EXPECTED_STAGE2B_ROBOT_URIS[robot_name],
            "estimator": 2,
            "controller": 1,
        },
        "sample_count": len(trajectory.samples),
        "duration_s": trajectory.duration_s,
        "reference_consistency": _jsonable(consistency),
        "full_state_ros_message_mapping_count": full_state_mapping_count,
        "landing_contract": landing_contract,
        "interface": interface,
        "ros_graph": graph,
        "robot_inventory": _jsonable(graph.get("robot_inventory", {})),
        "offline_checks_passed": offline_checks_passed,
        "runtime_graph_ready": runtime_graph_ready,
        "overall_passed": overall_passed,
        "ready_for_b001": False,
        "blocked_reasons": blocked_reasons,
        "recorder_self_test": writer_stats,
        "cmd_full_state_topic_sample_count": 0,
        "cmd_full_state_topic_note": (
            "No message is published in dry-run, so the observed-topic CSV contains "
            "only its header."
        ),
        "execute_gate": {
            "enabled": bool(config["experiment"].get("execute_enabled", False)),
            "reason": str(config["experiment"].get("execute_block_reason", "")),
        },
        "runtime_executor": {
            "implemented": bool(config["landing"]["runtime_executor_implemented"]),
            "unimplemented_gates": list(
                config["landing"]["unimplemented_runtime_gates"]
            ),
        },
    }
    (destination / "dry_run_summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    return destination, summary


def main() -> None:
    args = _parse_args()
    config_path = args.config.expanduser().resolve()
    config = load_experiment_config(config_path)
    validate_config(config)
    robot_name = args.robot or str(config["vehicle"]["default_robot"])

    if args.execute:
        reason = str(config["experiment"].get("execute_block_reason", ""))
        raise SystemExit(
            "REAL FLIGHT BLOCKED by stage2b_full_state_interface_audit.md. "
            + reason
        )

    destination, summary = run_dry_run(
        config_path,
        config,
        robot_name,
        args.experiment_id,
        args.trial_id,
        args.output_dir,
        graph_check=not args.no_graph_check,
    )
    if not summary["overall_passed"]:
        print(f"Stage 2B dry-run artifacts written; verification FAILED: {destination}")
        print("No Arm, takeoff, landing, or FullState publish was performed.")
        print("Real B001 execution remains BLOCKED; see the interface audit.")
        raise SystemExit(
            "Stage 2B dry-run verification FAILED; inspect dry_run_summary.json"
        )

    result_label = (
        "offline checks passed (ROS graph skipped)"
        if summary["runtime_graph_ready"] is None
        else "offline and ROS graph checks passed"
    )
    print(f"Stage 2B dry-run {result_label}: {destination}")
    print(
        f"reference samples={summary['sample_count']}, "
        f"duration={summary['duration_s']:.3f}s, "
        f"queue drops={summary['recorder_self_test']['drop_count_total']}"
    )
    print("No Arm, takeoff, landing, or FullState publish was performed.")
    print("Real B001 execution remains BLOCKED; see the interface audit.")


if __name__ == "__main__":
    main()
