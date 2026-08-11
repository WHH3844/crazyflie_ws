#!/usr/bin/env python3
"""Collect one normal, single-aircraft Stage 2B cmd_full_state trial.

The only excitation is a 50 Hz self-consistent FullState X-velocity profile.
It records the command prepared by the host, the message observed on the ROS
command topic, NOKOV poses, per-aircraft poses, Status, events, and writer
statistics.  ``--dry-run`` is the default and has no ROS or radio side effect.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import time
from dataclasses import replace
from datetime import datetime
from pathlib import Path
from typing import Any, Mapping

import yaml

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from hover_tests.identification.full_state_reference import (
    ProfileConfig,
    check_reference_consistency,
    generate_reference,
)
from hover_tests.identification.low_level_landing import (
    FullStateSetpoint,
    QuinticLandingProfile,
)


DEFAULT_CONFIG = ROOT / "config" / "b001_cmd_full_state.yaml"
ROBOT_NAMES = ("nokov1", "nokov2", "nokov3")


def load_config(path: Path) -> dict[str, Any]:
    with path.open(encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    if not isinstance(config, dict):
        raise ValueError("B001 configuration must be a YAML mapping")
    for key in ("vehicle", "landing_descent", "stream", "profile", "recording", "robots", "topics", "preflight"):
        if not isinstance(config.get(key), dict):
            raise ValueError(f"B001 configuration is missing mapping {key!r}")
    if set(config["robots"]) != set(ROBOT_NAMES):
        raise ValueError("robots must list exactly nokov1, nokov2, nokov3")
    if float(config["stream"]["hz"]) <= 0.0:
        raise ValueError("stream.hz must be positive")
    if not 0.0 < float(config["vehicle"]["takeoff_height_m"]) <= 1.2:
        raise ValueError("vehicle.takeoff_height_m must be in (0, 1.2]")
    land_height = float(config["vehicle"]["land_height_m"])
    handoff_height = float(config["vehicle"]["full_state_handoff_height_m"])
    takeoff_height = float(config["vehicle"]["takeoff_height_m"])
    if not 0.0 < land_height < handoff_height < takeoff_height:
        raise ValueError(
            "vehicle heights must satisfy 0 < land_height_m < "
            "full_state_handoff_height_m < takeoff_height_m"
        )
    return config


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
        sample_rate_hz=float(config["stream"]["hz"]),
    )


def default_output_dir(config: Mapping[str, Any], experiment_id: str, trial_id: str) -> Path:
    root = Path(str(config["recording"]["output_root"]))
    if not root.is_absolute():
        root = ROOT / root
    return root / experiment_id / trial_id


def next_available_output_dir(base: Path) -> Path:
    """Return an unused sibling path without deleting or reusing a trial."""
    if not base.exists():
        return base
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    candidate = base.with_name(f"{base.name}_{timestamp}")
    index = 1
    while candidate.exists():
        candidate = base.with_name(f"{base.name}_{timestamp}_{index:02d}")
        index += 1
    return candidate


def build_landing_descent_profile(
    config: Mapping[str, Any],
    start_position: tuple[float, float, float],
    orientation: tuple[float, float, float, float],
    target_height_m: float | None = None,
) -> QuinticLandingProfile | None:
    """Create a continuous FullState descent to a requested handoff height."""
    vehicle = config["vehicle"]
    descent = config["landing_descent"]
    target_z = float(
        vehicle["land_height_m"] if target_height_m is None else target_height_m
    )
    if start_position[2] <= target_z:
        return None
    return QuinticLandingProfile(
        start_z=start_position[2],
        target_z=target_z,
        hold_xy=(start_position[0], start_position[1]),
        orientation_xyzw=orientation,
        max_speed_mps=float(descent["max_speed_mps"]),
        max_accel_mps2=float(descent["max_accel_mps2"]),
        min_duration_s=float(descent["min_duration_s"]),
    )


def reference_at_monotonic_elapsed(
    trajectory: Any,
    elapsed_s: float,
    stream_sequence: int,
    previous_elapsed_s: float | None,
) -> Any:
    """Evaluate profile p/v/a at the actual elapsed monotonic time.

    The scheduled 50 Hz grid governs when a message is due; it must not govern
    the commanded reference state after host scheduling jitter occurs.  Using
    the same monotonic elapsed time recorded beside each command keeps p, v,
    and a physically self-consistent with the audit timestamp.
    """
    elapsed = min(max(float(elapsed_s), 0.0), float(trajectory.duration_s))
    reference_dt_s = 0.0 if previous_elapsed_s is None else elapsed - previous_elapsed_s
    return replace(
        trajectory.sample_at(elapsed),
        stream_sequence=int(stream_sequence),
        reference_dt_s=reference_dt_s,
    )


def dry_run(config: Mapping[str, Any], output_dir: Path, robot_name: str) -> None:
    """Generate the configured identification reference and its audit manifest."""
    output_dir.mkdir(parents=True, exist_ok=False)
    trajectory = generate_reference(profile_from_config(config))
    consistency = check_reference_consistency(trajectory)
    if not consistency.passed:
        raise RuntimeError("identification reference consistency check failed")
    with (output_dir / "reference.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(
            stream,
            fieldnames=("sequence", "time_s", "phase", "position_x", "position_y", "position_z", "velocity_x", "velocity_y", "velocity_z", "acceleration_x", "acceleration_y", "acceleration_z"),
        )
        writer.writeheader()
        for sample in trajectory:
            writer.writerow({
                "sequence": sample.stream_sequence, "time_s": sample.time_s,
                "phase": sample.phase,
                "position_x": sample.position[0], "position_y": sample.position[1], "position_z": sample.position[2],
                "velocity_x": sample.velocity[0], "velocity_y": sample.velocity[1], "velocity_z": sample.velocity[2],
                "acceleration_x": sample.acceleration[0], "acceleration_y": sample.acceleration[1], "acceleration_z": sample.acceleration[2],
            })
    (output_dir / "dry_run_summary.json").write_text(json.dumps({
        "robot": robot_name, "sample_count": len(trajectory), "duration_s": trajectory.duration_s,
        "reference_consistency": consistency.__dict__,
        "side_effects": "none; no ROS node, radio, arming, takeoff, or command publication",
    }, ensure_ascii=False, indent=2), encoding="utf-8")


def _pose_age_s(cf: Any, now_ros_sec: float) -> float:
    pose = cf.poseStamped
    if not pose:
        return math.inf
    return now_ros_sec - float(pose["timestamp_sec"]) - float(pose["timestamp_nsec"]) * 1e-9


def _wait_for_fresh_pose(cf: Any, node: Any, timeout_s: float, max_age_s: float) -> None:
    import rclpy

    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        now = node.get_clock().now().nanoseconds * 1e-9
        if _pose_age_s(cf, now) <= max_age_s:
            return
    raise RuntimeError("No fresh /<robot>/pose sample before identification")


def _status_age_s(status: Mapping[str, Any], now_ros_sec: float) -> float:
    """Return Status header age using the Crazyswarm Python wrapper schema."""
    return now_ros_sec - float(status["timestamp_sec"]) - float(status["timestamp_nsec"]) * 1e-9


def _wait_for_fresh_status(
    cf: Any, node: Any, timeout_s: float, max_age_s: float
) -> Mapping[str, Any]:
    """Wait for the 1 Hz Status stream instead of testing it immediately."""
    import rclpy

    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        status = cf.get_status()
        now = node.get_clock().now().nanoseconds * 1e-9
        if status and _status_age_s(status, now) <= max_age_s:
            return status
    raise RuntimeError(
        "No fresh /<robot>/status sample before identification; verify the server is "
        "connected and status logging is enabled"
    )


def _initial_pose(cf: Any) -> tuple[tuple[float, float, float], tuple[float, float, float, float]]:
    pose = cf.get_pose()
    if not pose:
        raise RuntimeError("Missing current pose")
    position = pose["position"]
    orientation = pose["orientation"]
    return (
        (float(position.x), float(position.y), float(position.z)),
        (float(orientation.x), float(orientation.y), float(orientation.z), float(orientation.w)),
    )


def execute(config_path: Path, config: Mapping[str, Any], output_dir: Path, robot_name: str, experiment_id: str, trial_id: str) -> None:
    """Run one configured trial; recovery hands off normally to land then disarm."""
    import rclpy
    from crazyflie_interfaces.msg import FullState
    from crazyflie_py import Crazyswarm
    from hover_tests.recording.stage2b_recorder import (
        CMD_FULL_STATE_TOPIC_FIELDS,
        FULL_STATE_COMMAND_FIELDS,
        full_state_values,
        reference_sample_to_full_state,
    )
    from hover_tests.recording.transport_experiment_recorder import (
        TransportExperimentRecorder,
        ros_time_seconds,
    )

    swarm = Crazyswarm()
    node, helper = swarm.allcfs, swarm.timeHelper
    cf = swarm.allcfs.crazyfliesByName.get(robot_name)
    if cf is None:
        raise RuntimeError(f"Robot {robot_name!r} is not present in the launched server")
    recorder = TransportExperimentRecorder(
        node, config, config_path, experiment_id, trial_id,
        "cmd_full_state_identification", output_dir,
        extra_stream_fields={
            "full_state_commands": FULL_STATE_COMMAND_FIELDS,
            "cmd_full_state_topic": CMD_FULL_STATE_TOPIC_FIELDS,
        },
        config_snapshot_name="b001_cmd_full_state.yaml",
        write_generic_crazyflies_snapshot=False,
    )

    def command_observer(message: FullState) -> None:
        now_ros, now_mono = ros_time_seconds(node), time.monotonic()
        recorder.writer.enqueue("cmd_full_state_topic", {
            "experiment_id": experiment_id, "trial_id": trial_id,
            "robot_name": robot_name, "logical_id": config["robots"][robot_name]["logical_id"],
            "uri": config["robots"][robot_name]["uri"], "phase": recorder.phase,
            "topic": config["topics"]["cmd_full_state"][robot_name],
            "receive_ros_sec": now_ros, "receive_monotonic_sec": now_mono,
            **full_state_values(message),
        })

    command_subscription = node.create_subscription(
        FullState, config["topics"]["cmd_full_state"][robot_name], command_observer, 10
    )
    vehicle, preflight = config["vehicle"], config["preflight"]

    def publish_and_record_setpoint(
        sample: Any,
        *,
        profile_id: str,
        segment_id: str,
        stream_sequence: int,
        reference_dt_s: float,
        target_hz: float,
        previous_publish_monotonic_s: float | None,
    ) -> float:
        """Publish one complete FullState message and preserve its host timing."""
        now_ros = ros_time_seconds(node)
        if _pose_age_s(cf, now_ros) > float(preflight["max_pose_age_s"]):
            raise RuntimeError("Mocap became stale during FullState stream")
        message = reference_sample_to_full_state(
            sample, header_stamp_sec=now_ros, frame_id="world"
        )
        before_ros, before_mono = ros_time_seconds(node), time.monotonic()
        cf.cmdFullStatePublisher.publish(message)
        after_ros, after_mono = ros_time_seconds(node), time.monotonic()
        actual_dt = (
            None if previous_publish_monotonic_s is None
            else before_mono - previous_publish_monotonic_s
        )
        recorder.writer.enqueue("full_state_commands", {
            "experiment_id": experiment_id, "trial_id": trial_id,
            "robot_name": robot_name,
            "logical_id": config["robots"][robot_name]["logical_id"],
            "uri": config["robots"][robot_name]["uri"],
            "profile_id": profile_id, "segment_id": segment_id,
            "stream_sequence": stream_sequence, "phase": recorder.phase,
            "generation_ros_sec": now_ros, "generation_monotonic_sec": before_mono,
            "publish_before_ros_sec": before_ros,
            "publish_before_monotonic_sec": before_mono,
            "publish_return_ros_sec": after_ros,
            "publish_return_monotonic_sec": after_mono,
            "publish_call_elapsed_s": after_mono - before_mono,
            "reference_dt_s": reference_dt_s, "stream_target_hz": target_hz,
            "stream_actual_dt_s": actual_dt,
            "stream_jitter_s": (
                None if actual_dt is None else actual_dt - 1.0 / target_hz
            ),
            **full_state_values(message),
        })
        return before_mono

    def controlled_descent_to_handoff_height() -> bool:
        """Descend with FullState, then hand final descent to the high-level planner."""
        _wait_for_fresh_pose(
            cf, node, 1.0, float(preflight["max_pose_age_s"])
        )
        start_position, orientation = _initial_pose(cf)
        handoff_height_m = float(vehicle["full_state_handoff_height_m"])
        descent = build_landing_descent_profile(
            config, start_position, orientation, handoff_height_m
        )
        if descent is None:
            recorder.record_event(
                "LOW_LEVEL_DESCENT_SKIPPED",
                details={"start_z_m": start_position[2], "target_z_m": handoff_height_m}
            )
            return True

        target_hz = float(config["stream"]["hz"])
        period_s = 1.0 / target_hz
        sample_count = int(math.ceil(descent.duration_s * target_hz)) + 1
        recorder.set_phase("LOW_LEVEL_DESCENT", {
            "start_z_m": start_position[2], "target_z_m": descent.target_z,
            "handoff_height_m": handoff_height_m,
            "final_land_height_m": float(vehicle["land_height_m"]),
            "duration_s": descent.duration_s, "peak_speed_mps": descent.peak_speed_mps,
            "peak_accel_mps2": descent.peak_accel_mps2,
        })
        recorder.record_event("LOW_LEVEL_DESCENT_STARTED", details={
            "start_z_m": start_position[2], "target_z_m": descent.target_z,
            "handoff_height_m": handoff_height_m,
            "duration_s": descent.duration_s,
        })
        start_mono = time.monotonic()
        previous_publish = None

        def publish_descent_setpoint(sample, sequence: int, segment_id: str) -> None:
            nonlocal previous_publish
            now_ros = ros_time_seconds(node)
            if _pose_age_s(cf, now_ros) > float(preflight["max_pose_age_s"]):
                raise RuntimeError("Mocap became stale during low-level descent")
            message = reference_sample_to_full_state(
                sample, header_stamp_sec=now_ros, frame_id="world"
            )
            before_ros, before_mono = ros_time_seconds(node), time.monotonic()
            cf.cmdFullStatePublisher.publish(message)
            after_ros, after_mono = ros_time_seconds(node), time.monotonic()
            actual_dt = None if previous_publish is None else before_mono - previous_publish
            recorder.writer.enqueue("full_state_commands", {
                "experiment_id": experiment_id, "trial_id": trial_id,
                "robot_name": robot_name,
                "logical_id": config["robots"][robot_name]["logical_id"],
                "uri": config["robots"][robot_name]["uri"],
                "profile_id": "LOW_LEVEL_DESCENT_TO_HANDOFF_HEIGHT",
                "segment_id": segment_id, "stream_sequence": sequence,
                "phase": recorder.phase, "generation_ros_sec": now_ros,
                "generation_monotonic_sec": before_mono,
                "publish_before_ros_sec": before_ros,
                "publish_before_monotonic_sec": before_mono,
                "publish_return_ros_sec": after_ros,
                "publish_return_monotonic_sec": after_mono,
                "publish_call_elapsed_s": after_mono - before_mono,
                "reference_dt_s": actual_dt or 0.0,
                "stream_target_hz": target_hz, "stream_actual_dt_s": actual_dt,
                "stream_jitter_s": None if actual_dt is None else actual_dt - period_s,
                **full_state_values(message),
            })
            previous_publish = before_mono

        for index in range(sample_count):
            scheduled_s = min(index * period_s, descent.duration_s)
            deadline = start_mono + scheduled_s
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.001)
                time.sleep(0.0005)
            publish_descent_setpoint(
                descent.sample(scheduled_s), 1_000_000 + index, "descent"
            )

        recorder.set_phase("RECOVERY_HOLD", {"height_m": descent.target_z})
        hold_count = int(math.ceil(float(config["landing_descent"]["hold_at_target_s"]) * target_hz))
        final_setpoint = descent.sample(descent.duration_s)
        for index in range(hold_count):
            deadline = start_mono + descent.duration_s + (index + 1) * period_s
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.001)
                time.sleep(0.0005)
            publish_descent_setpoint(
                final_setpoint, 1_000_000 + sample_count + index, "hold_at_land_height"
            )
        recorder.record_event("LOW_LEVEL_DESCENT_COMPLETE", details={
            "handoff_height_m": descent.target_z,
            "final_land_height_m": float(vehicle["land_height_m"]),
        })
        return True

    armed = False
    completed = False
    try:
        recorder.record_event("IDENTIFICATION_STARTED", details={"robot": robot_name, "profile": config["profile"]})
        _wait_for_fresh_pose(cf, node, float(preflight["pose_wait_timeout_s"]), float(preflight["max_pose_age_s"]))
        status = _wait_for_fresh_status(
            cf, node, float(preflight["status_wait_timeout_s"]),
            float(preflight["max_status_age_s"]),
        )
        if float(status["battery"]) < float(preflight["minimum_battery_voltage_v"]):
            raise RuntimeError("Battery below preflight.minimum_battery_voltage_v")

        recorder.set_phase("TAKEOFF")
        cf.arm(True); armed = True; helper.sleep(1.0)
        cf.takeoff(float(vehicle["takeoff_height_m"]), float(vehicle["takeoff_duration_s"]))
        helper.sleep(float(vehicle["takeoff_duration_s"]))
        recorder.set_phase("PRE_FULLSTATE_HOVER")
        helper.sleep(float(vehicle["hover_before_stream_s"]))
        _wait_for_fresh_pose(cf, node, 1.0, float(preflight["max_pose_age_s"]))

        # The high-level to low-level handover is an independent segment.  Hold
        # the currently measured pose for two seconds, then re-anchor B002 from
        # a fresh measurement instead of inheriting handover drift.
        warmup_position, warmup_orientation = _initial_pose(cf)
        recorder.set_phase("FULLSTATE_WARMUP")
        target_hz = float(config["stream"]["hz"])
        period_s = 1.0 / target_hz
        warmup_duration_s = float(vehicle["full_state_warmup_s"])
        warmup_setpoint = FullStateSetpoint(
            position=warmup_position,
            velocity=(0.0, 0.0, 0.0),
            acceleration=(0.0, 0.0, 0.0),
            orientation_xyzw=warmup_orientation,
        )
        recorder.record_event("FULLSTATE_WARMUP_STARTED", details={
            "duration_s": warmup_duration_s,
            "anchor_position_m": warmup_position,
        })
        start_mono, previous_publish = time.monotonic(), None
        # Include both endpoints: with 50 Hz and 2 s this publishes at
        # t=0.00 ... 2.00 s, rather than stopping at 1.98 s.
        warmup_count = int(math.ceil(warmup_duration_s * target_hz)) + 1
        for index in range(warmup_count):
            deadline = start_mono + index * period_s
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.001)
                time.sleep(0.0005)
            previous_publish = publish_and_record_setpoint(
                warmup_setpoint,
                profile_id="FULLSTATE_WARMUP_HOLD",
                segment_id="warmup",
                stream_sequence=index,
                reference_dt_s=0.0 if index == 0 else period_s,
                target_hz=target_hz,
                previous_publish_monotonic_s=previous_publish,
            )

        _wait_for_fresh_pose(cf, node, 1.0, float(preflight["max_pose_age_s"]))
        initial_position, orientation = _initial_pose(cf)
        trajectory = generate_reference(profile_from_config(config), initial_position, orientation)
        recorder.record_event("FULLSTATE_REFERENCE_REANCHORED", details={
            "position_m": initial_position,
            "orientation_xyzw": orientation,
            "profile_id": config["profile"]["id"],
        })

        start_mono, previous_publish = time.monotonic(), None
        previous_reference_elapsed_s = None
        active_profile_phase = None
        for scheduled_sample in trajectory:
            deadline = start_mono + scheduled_sample.time_s
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.001)
                time.sleep(0.0005)
            elapsed_s = time.monotonic() - start_mono
            sample = reference_at_monotonic_elapsed(
                trajectory,
                elapsed_s,
                scheduled_sample.stream_sequence,
                previous_reference_elapsed_s,
            )
            previous_reference_elapsed_s = sample.time_s
            if sample.phase != active_profile_phase:
                recorder.set_phase(sample.phase)
                active_profile_phase = sample.phase
            previous_publish = publish_and_record_setpoint(
                sample,
                profile_id=str(config["profile"]["id"]),
                segment_id=str(sample.segment_id),
                stream_sequence=100_000 + int(sample.stream_sequence),
                reference_dt_s=sample.reference_dt_s,
                target_hz=target_hz,
                previous_publish_monotonic_s=previous_publish,
            )
        completed = True
        recorder.record_event("IDENTIFICATION_PROFILE_COMPLETE")
    except BaseException as exc:
        recorder.set_phase("ABORTED", {"reason": repr(exc)})
        recorder.record_event("IDENTIFICATION_ABORTED", details={"reason": repr(exc)})
        raise
    finally:
        if armed:
            try:
                if completed:
                    try:
                        controlled_descent_to_handoff_height()
                    except Exception as descent_error:
                        recorder.record_event(
                            "LOW_LEVEL_DESCENT_FAILED",
                            details={"reason": repr(descent_error)},
                        )
                recorder.set_phase("LAND", {"completed_profile": completed})
                cf.notifySetpointsStop(int(vehicle["notify_setpoints_stop_valid_ms"]))
                helper.sleep(0.2)
                cf.land(float(vehicle["land_height_m"]), float(vehicle["land_duration_s"]))
                helper.sleep(float(vehicle["land_duration_s"]) + 0.5)
            finally:
                cf.arm(False)
                helper.sleep(0.5)
        recorder.set_phase("FINISHED" if completed else "ABORTED")
        recorder.close()
        # Keep the local observer alive through recorder shutdown so the final
        # command and the recovery messages can still be observed by ROS.
        del command_subscription


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--dry-run", action="store_true", help="Generate the configured reference only (default).")
    mode.add_argument("--execute", action="store_true", help="Run one configured single-aircraft collection.")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--robot", choices=ROBOT_NAMES, default="nokov1")
    parser.add_argument("--experiment-id", default="stage2b_b004")
    parser.add_argument("--trial-id", default="B004")
    parser.add_argument("--output-dir", type=Path)
    args = parser.parse_args()
    config_path = args.config.expanduser().resolve()
    config = load_config(config_path)
    if args.output_dir:
        output_dir = args.output_dir.expanduser().resolve()
    else:
        output_dir = next_available_output_dir(
            default_output_dir(config, args.experiment_id, args.trial_id)
        )
    if output_dir.exists():
        parser.error(f"Refusing to overwrite existing trial directory: {output_dir}")
    if args.execute:
        execute(config_path, config, output_dir, args.robot, args.experiment_id, args.trial_id)
    else:
        dry_run(config, output_dir, args.robot)
        print(f"Identification dry-run written to {output_dir}; no ROS or flight side effects.")


if __name__ == "__main__":
    main()
