#!/usr/bin/env python3
"""Collect one low-amplitude three-UAV suspended-payload Stage 2B-5 trial.

The three aircraft receive the same world-frame analytic FullState profile at
20 Hz, each anchored to its measured position after a shared 2 s warmup. The
payload is not controlled by this script; it is recorded as the NOKOV rigid
body ``payload`` together with all three aircraft. This is explicitly a
coupled-system validation dataset, not per-UAV actuator identification.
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
from types import SimpleNamespace
from typing import Any, Mapping

import yaml

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from hover_tests.identification.full_state_reference import ProfileConfig, generate_reference
from hover_tests.identification.low_level_landing import FullStateSetpoint, QuinticLandingProfile


ROBOT_NAMES = ("nokov1", "nokov2", "nokov3")
DEFAULT_CONFIG = ROOT / "config" / "stage2b5_coupled_full_state.yaml"
PROFILE_PHASES = (
    "PROFILE_HOLD_BEFORE", "PROFILE_RAMP_UP", "PROFILE_CONSTANT",
    "PROFILE_RAMP_DOWN", "PROFILE_HOLD_AFTER",
)


def load_config(path: Path) -> dict[str, Any]:
    config = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(config, dict):
        raise ValueError("Stage 2B-5 configuration must be a YAML mapping")
    for key in ("vehicle", "stream", "profile", "payload", "recording", "robots", "topics", "preflight", "landing_descent"):
        if not isinstance(config.get(key), dict):
            raise ValueError(f"Stage 2B-5 configuration is missing mapping {key!r}")
    if set(config["robots"]) != set(ROBOT_NAMES):
        raise ValueError("robots must define exactly nokov1, nokov2, nokov3")
    if float(config["stream"]["hz"]) <= 0.0:
        raise ValueError("stream.hz must be positive")
    if float(config["profile"]["target_velocity_mps"]) == 0.0:
        raise ValueError("profile.target_velocity_mps must be non-zero")
    return config


def profile_config(config: Mapping[str, Any]) -> ProfileConfig:
    value = config["profile"]
    return ProfileConfig(
        axis=str(value["axis"]), target_velocity_mps=float(value["target_velocity_mps"]),
        hold_before_s=float(value["hold_before_s"]), ramp_up_s=float(value["ramp_up_s"]),
        constant_s=float(value["constant_s"]), ramp_down_s=float(value["ramp_down_s"]),
        hold_after_s=float(value["hold_after_s"]), sample_rate_hz=float(config["stream"]["hz"]),
    )


def next_output_dir(config: Mapping[str, Any], experiment_id: str, trial_id: str) -> Path:
    root = Path(str(config["recording"]["output_root"]))
    if not root.is_absolute():
        root = ROOT / root
    base = root / experiment_id / trial_id
    if not base.exists():
        return base
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    return base.with_name(f"{base.name}_{stamp}")


def _reference_at_elapsed(trajectory: Any, elapsed_s: float, sequence: int, previous: float | None) -> Any:
    elapsed = min(max(float(elapsed_s), 0.0), float(trajectory.duration_s))
    return replace(
        trajectory.sample_at(elapsed), stream_sequence=sequence,
        reference_dt_s=0.0 if previous is None else elapsed - previous,
    )


def _pose_age_s(cf: Any, now_ros_s: float) -> float:
    pose = cf.poseStamped
    if not pose:
        return math.inf
    return now_ros_s - float(pose["timestamp_sec"]) - float(pose["timestamp_nsec"]) * 1e-9


def _status_age_s(status: Mapping[str, Any], now_ros_s: float) -> float:
    return now_ros_s - float(status["timestamp_sec"]) - float(status["timestamp_nsec"]) * 1e-9


def dry_run(config: Mapping[str, Any], output_dir: Path) -> None:
    output_dir.mkdir(parents=True, exist_ok=False)
    trajectory = generate_reference(profile_config(config))
    with (output_dir / "centroid_reference.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=("sequence", "time_s", "phase", "position_x", "position_y", "position_z", "velocity_x", "velocity_y", "velocity_z", "acceleration_x", "acceleration_y", "acceleration_z"))
        writer.writeheader()
        for sample in trajectory:
            writer.writerow({"sequence": sample.stream_sequence, "time_s": sample.time_s, "phase": sample.phase,
                             "position_x": sample.position[0], "position_y": sample.position[1], "position_z": sample.position[2],
                             "velocity_x": sample.velocity[0], "velocity_y": sample.velocity[1], "velocity_z": sample.velocity[2],
                             "acceleration_x": sample.acceleration[0], "acceleration_y": sample.acceleration[1], "acceleration_z": sample.acceleration[2]})
    (output_dir / "dry_run_summary.json").write_text(json.dumps({
        "kind": "stage2b5_three_uav_payload_coupled_validation", "robots": list(ROBOT_NAMES),
        "payload_rigid_body": config["payload"]["rigid_body_name"], "sample_count": len(trajectory),
        "duration_s": trajectory.duration_s, "side_effects": "none; no ROS, radio, arming, takeoff, or publication",
    }, ensure_ascii=False, indent=2), encoding="utf-8")


def execute(config_path: Path, config: Mapping[str, Any], output_dir: Path, experiment_id: str, trial_id: str) -> None:
    import rclpy
    from crazyflie_interfaces.msg import FullState
    from crazyflie_py import Crazyswarm
    from motion_capture_tracking_interfaces.msg import NamedPoseArray
    from rclpy.qos import qos_profile_sensor_data
    from hover_tests.recording.stage2b_recorder import CMD_FULL_STATE_TOPIC_FIELDS, FULL_STATE_COMMAND_FIELDS, full_state_values, reference_sample_to_full_state
    from hover_tests.recording.transport_experiment_recorder import CommandReference, TransportExperimentRecorder, ros_time_seconds

    swarm = Crazyswarm()
    node, allcfs, helper = swarm.allcfs, swarm.allcfs, swarm.timeHelper
    crazyflies = {name: allcfs.crazyfliesByName.get(name) for name in ROBOT_NAMES}
    if any(cf is None for cf in crazyflies.values()):
        missing = [name for name, cf in crazyflies.items() if cf is None]
        raise RuntimeError(f"Three-UAV Stage 2B-5 requires all aircraft: missing {missing}")
    for name, cf in crazyflies.items():
        if cf.uri != config["robots"][name]["uri"]:
            raise RuntimeError(f"{name} URI differs from Stage 2B-5 configuration")
    recorder = TransportExperimentRecorder(
        node, config, config_path, experiment_id, trial_id,
        "stage2b5_three_uav_payload_coupled_validation", output_dir,
        extra_stream_fields={"full_state_commands": FULL_STATE_COMMAND_FIELDS, "cmd_full_state_topic": CMD_FULL_STATE_TOPIC_FIELDS},
        config_snapshot_name="stage2b5_coupled_full_state.yaml", write_generic_crazyflies_snapshot=False,
    )

    subscriptions = []
    payload_seen = {"value": False}

    def payload_observer(message: NamedPoseArray) -> None:
        payload_seen["value"] = payload_seen["value"] or any(
            pose.name == config["payload"]["rigid_body_name"] for pose in message.poses
        )

    subscriptions.append(node.create_subscription(
        NamedPoseArray, config["topics"]["poses"], payload_observer,
        qos_profile_sensor_data,
    ))
    for name in ROBOT_NAMES:
        def observer(message: FullState, robot: str = name) -> None:
            recorder.writer.enqueue("cmd_full_state_topic", {
                "experiment_id": experiment_id, "trial_id": trial_id, "robot_name": robot,
                "logical_id": config["robots"][robot]["logical_id"], "uri": config["robots"][robot]["uri"],
                "phase": recorder.phase, "topic": config["topics"]["cmd_full_state"][robot],
                "receive_ros_sec": ros_time_seconds(node), "receive_monotonic_sec": time.monotonic(), **full_state_values(message),
            })
        subscriptions.append(node.create_subscription(FullState, config["topics"]["cmd_full_state"][name], observer, 10))

    preflight, vehicle = config["preflight"], config["vehicle"]
    def fresh_pose(name: str) -> tuple[tuple[float, float, float], tuple[float, float, float, float]]:
        deadline = time.monotonic() + float(preflight["pose_wait_timeout_s"])
        cf = crazyflies[name]
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            now_ros = ros_time_seconds(node)
            pose = cf.get_pose()
            if pose and _pose_age_s(cf, now_ros) <= float(preflight["max_pose_age_s"]):
                p, q = pose["position"], pose["orientation"]
                return (float(p.x), float(p.y), float(p.z)), (float(q.x), float(q.y), float(q.z), float(q.w))
        raise RuntimeError(f"No fresh /{name}/pose before Stage 2B-5")

    def fresh_status(name: str) -> Mapping[str, Any]:
        deadline = time.monotonic() + float(preflight["status_wait_timeout_s"])
        cf = crazyflies[name]
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            status = cf.get_status()
            if status and _status_age_s(status, ros_time_seconds(node)) <= float(preflight["max_status_age_s"]):
                return status
        raise RuntimeError(f"No fresh /{name}/status before Stage 2B-5")

    def wait_for_payload() -> None:
        if not config["payload"].get("required", True):
            return
        deadline = time.monotonic() + float(preflight["pose_wait_timeout_s"])
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if payload_seen["value"]:
                return
        raise RuntimeError(
            f"No {config['payload']['rigid_body_name']!r} rigid body in {config['topics']['poses']} before Stage 2B-5"
        )

    def publish_sample(name: str, sample: Any, sequence: int, profile_id: str, segment_id: str, previous_publish: float | None) -> float:
        now_ros = ros_time_seconds(node)
        if _pose_age_s(crazyflies[name], now_ros) > float(preflight["max_pose_age_s"]):
            raise RuntimeError(f"/{name}/pose became stale during FullState stream")
        message = reference_sample_to_full_state(sample, header_stamp_sec=now_ros, frame_id="world")
        before_ros, before_mono = ros_time_seconds(node), time.monotonic()
        crazyflies[name].cmdFullStatePublisher.publish(message)
        after_ros, after_mono = ros_time_seconds(node), time.monotonic()
        actual_dt = None if previous_publish is None else before_mono - previous_publish
        recorder.writer.enqueue("full_state_commands", {
            "experiment_id": experiment_id, "trial_id": trial_id, "robot_name": name,
            "logical_id": config["robots"][name]["logical_id"], "uri": config["robots"][name]["uri"],
            "profile_id": profile_id, "segment_id": segment_id, "stream_sequence": sequence, "phase": recorder.phase,
            "generation_ros_sec": now_ros, "generation_monotonic_sec": before_mono,
            "publish_before_ros_sec": before_ros, "publish_before_monotonic_sec": before_mono,
            "publish_return_ros_sec": after_ros, "publish_return_monotonic_sec": after_mono,
            "publish_call_elapsed_s": after_mono - before_mono, "reference_dt_s": sample.reference_dt_s,
            "stream_target_hz": config["stream"]["hz"], "stream_actual_dt_s": actual_dt,
            "stream_jitter_s": None if actual_dt is None else actual_dt - 1.0 / float(config["stream"]["hz"]),
            **full_state_values(message),
        })
        return before_mono

    def coordinated_descent_to_handoff() -> None:
        """Bring all three vehicles down concurrently before the final .05 m land."""
        handoff_z = float(vehicle["full_state_handoff_height_m"])
        descent_cfg = config["landing_descent"]
        anchors = {name: fresh_pose(name) for name in ROBOT_NAMES}
        descents = {
            name: QuinticLandingProfile(
                start_z=anchor[0][2], target_z=min(anchor[0][2], handoff_z),
                hold_xy=anchor[0][:2], orientation_xyzw=anchor[1],
                max_speed_mps=float(descent_cfg["max_speed_mps"]),
                max_accel_mps2=float(descent_cfg["max_accel_mps2"]),
                min_duration_s=float(descent_cfg["min_duration_s"]),
            )
            for name, anchor in anchors.items()
        }
        duration = max(descent.duration_s for descent in descents.values())
        target_hz = float(config["stream"]["hz"])
        period = 1.0 / target_hz
        recorder.set_phase("LOW_LEVEL_DESCENT", {
            "handoff_height_m": handoff_z, "final_land_height_m": float(vehicle["land_height_m"]),
            "duration_s": duration, "start_positions": {name: anchor[0] for name, anchor in anchors.items()},
        })
        recorder.record_event("COORDINATED_FULLSTATE_DESCENT_STARTED", details={"handoff_height_m": handoff_z, "duration_s": duration})
        previous = {name: None for name in ROBOT_NAMES}
        start = time.monotonic()
        for cycle in range(int(math.ceil(duration / period)) + 1):
            scheduled = min(cycle * period, duration)
            while time.monotonic() < start + scheduled:
                rclpy.spin_once(node, timeout_sec=0.001); time.sleep(0.0005)
            for index, name in enumerate(ROBOT_NAMES):
                descent = descents[name]
                elapsed = min(scheduled, descent.duration_s)
                setpoint = descent.sample(elapsed)
                sample = SimpleNamespace(
                    position=setpoint.position, velocity=setpoint.velocity, acceleration=setpoint.acceleration,
                    orientation=setpoint.orientation, angular_velocity=setpoint.angular_velocity,
                    reference_dt_s=0.0 if cycle == 0 else elapsed - min((cycle - 1) * period, descent.duration_s),
                )
                previous[name] = publish_sample(name, sample, 200000 + cycle * 3 + index, "COORDINATED_DESCENT_TO_HANDOFF", "descent", previous[name])
        recorder.set_phase("RECOVERY_HOLD", {"height_m": handoff_z})
        final_hold_cycles = int(math.ceil(float(descent_cfg["hold_at_handoff_s"]) / period))
        for cycle in range(final_hold_cycles):
            deadline = start + duration + (cycle + 1) * period
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.001); time.sleep(0.0005)
            for index, name in enumerate(ROBOT_NAMES):
                setpoint = descents[name].sample(descents[name].duration_s)
                sample = SimpleNamespace(position=setpoint.position, velocity=setpoint.velocity, acceleration=setpoint.acceleration, orientation=setpoint.orientation, angular_velocity=setpoint.angular_velocity, reference_dt_s=period)
                previous[name] = publish_sample(name, sample, 210000 + cycle * 3 + index, "COORDINATED_DESCENT_TO_HANDOFF", "hold_at_handoff", previous[name])
        recorder.record_event("COORDINATED_FULLSTATE_DESCENT_COMPLETE", details={"handoff_height_m": handoff_z, "final_land_height_m": float(vehicle["land_height_m"])})

    armed = False
    completed = False
    try:
        recorder.record_event("IDENTIFICATION_STARTED", details={"robots": list(ROBOT_NAMES), "payload": config["payload"], "profile": config["profile"]})
        for name in ROBOT_NAMES:
            fresh_pose(name)
        wait_for_payload()
        for name in ROBOT_NAMES:
            status = fresh_status(name)
            if float(status["battery"]) < float(preflight["minimum_battery_voltage_v"]):
                raise RuntimeError(f"{name} lacks Status or is below the configured battery minimum")
        recorder.record_preflight_battery_snapshot(crazyflies)
        recorder.set_phase("TAKEOFF")
        recorder.timed_call("arm", lambda: allcfs.arm(True), command_sequence=recorder.next_command_sequence(), details={"send_mode": "broadcast"})
        armed = True; helper.sleep(2.0)
        recorder.timed_call("takeoff", lambda: allcfs.takeoff(float(vehicle["takeoff_height_m"]), float(vehicle["takeoff_duration_s"])), duration_s=float(vehicle["takeoff_duration_s"]), command_sequence=recorder.next_command_sequence(), details={"send_mode": "broadcast"})
        helper.sleep(float(vehicle["takeoff_duration_s"]))
        recorder.set_phase("PRE_FULLSTATE_HOVER", {"payload_settle_s": float(vehicle["payload_settle_before_warmup_s"])})
        helper.sleep(float(vehicle["payload_settle_before_warmup_s"]))

        anchors = {name: fresh_pose(name) for name in ROBOT_NAMES}
        period = 1.0 / float(config["stream"]["hz"])
        recorder.set_phase("FULLSTATE_WARMUP")
        recorder.record_event("FULLSTATE_WARMUP_STARTED", details={"duration_s": float(vehicle["full_state_warmup_s"]), "anchors": {name: value[0] for name, value in anchors.items()}})
        previous = {name: None for name in ROBOT_NAMES}
        warmup_start = time.monotonic()
        for cycle in range(int(math.ceil(float(vehicle["full_state_warmup_s"]) / period)) + 1):
            while time.monotonic() < warmup_start + cycle * period:
                rclpy.spin_once(node, timeout_sec=0.001); time.sleep(0.0005)
            for index, name in enumerate(ROBOT_NAMES):
                p, q = anchors[name]
                held = FullStateSetpoint(position=p, velocity=(0.0, 0.0, 0.0), acceleration=(0.0, 0.0, 0.0), orientation_xyzw=q)
                sample = SimpleNamespace(
                    position=held.position, velocity=held.velocity, acceleration=held.acceleration,
                    orientation=held.orientation, angular_velocity=held.angular_velocity,
                    reference_dt_s=0.0 if cycle == 0 else period,
                )
                previous[name] = publish_sample(name, sample, cycle * 3 + index, "FULLSTATE_WARMUP_HOLD", "warmup", previous[name])

        anchors = {name: fresh_pose(name) for name in ROBOT_NAMES}
        trajectories = {name: generate_reference(profile_config(config), anchors[name][0], anchors[name][1]) for name in ROBOT_NAMES}
        recorder.record_event("FULLSTATE_REFERENCE_REANCHORED", details={"anchors": {name: value[0] for name, value in anchors.items()}, "profile_id": config["profile"]["id"]})
        previous = {name: None for name in ROBOT_NAMES}; previous_elapsed = None; active_phase = None; start = time.monotonic()
        scheduled = next(iter(trajectories.values()))
        for grid_sample in scheduled:
            while time.monotonic() < start + grid_sample.time_s:
                rclpy.spin_once(node, timeout_sec=0.001); time.sleep(0.0005)
            elapsed = time.monotonic() - start
            prior_elapsed = previous_elapsed
            lead = _reference_at_elapsed(scheduled, elapsed, grid_sample.stream_sequence, prior_elapsed)
            if lead.phase != active_phase:
                recorder.set_phase(lead.phase); active_phase = lead.phase
            for index, name in enumerate(ROBOT_NAMES):
                sample = _reference_at_elapsed(trajectories[name], elapsed, grid_sample.stream_sequence, prior_elapsed)
                previous[name] = publish_sample(name, sample, 100000 + grid_sample.stream_sequence * 3 + index, str(config["profile"]["id"]), str(lead.segment_id), previous[name])
            previous_elapsed = lead.time_s
        recorder.record_event("IDENTIFICATION_PROFILE_COMPLETE")
        coordinated_descent_to_handoff()
        completed = True
    except BaseException as exc:
        recorder.set_phase("ABORTED", {"reason": repr(exc)}); recorder.record_event("IDENTIFICATION_ABORTED", details={"reason": repr(exc)}); raise
    finally:
        if armed:
            recorder.set_phase("LAND", {"completed_profile": completed})
            for cf in crazyflies.values(): cf.notifySetpointsStop(int(vehicle["notify_setpoints_stop_valid_ms"]))
            helper.sleep(0.2)
            allcfs.land(float(vehicle["land_height_m"]), float(vehicle["land_duration_s"]))
            helper.sleep(float(vehicle["land_duration_s"]) + 0.5)
            allcfs.arm(False); helper.sleep(0.5)
        recorder.set_phase("FINISHED" if completed else "ABORTED"); recorder.close()
        del subscriptions


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(); mode.add_argument("--dry-run", action="store_true"); mode.add_argument("--execute", action="store_true")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--experiment-id", default="stage2b5_coupled")
    parser.add_argument("--trial-id", default="C001")
    parser.add_argument("--output-dir", type=Path)
    args = parser.parse_args(); config_path = args.config.expanduser().resolve(); config = load_config(config_path)
    output_dir = args.output_dir.expanduser().resolve() if args.output_dir else next_output_dir(config, args.experiment_id, args.trial_id)
    if output_dir.exists(): parser.error(f"Refusing to overwrite existing output directory: {output_dir}")
    if args.execute: execute(config_path, config, output_dir, args.experiment_id, args.trial_id)
    else: dry_run(config, output_dir); print(f"Stage 2B-5 dry-run written to {output_dir}; no flight side effects.")


if __name__ == "__main__":
    main()
