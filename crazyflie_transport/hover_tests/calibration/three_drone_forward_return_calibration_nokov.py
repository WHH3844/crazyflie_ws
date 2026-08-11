#!/usr/bin/env python3

"""Instrumented, single-trial three-Crazyflie 1.5 m forward/return baseline.

The Arm, takeoff, broadcast goTo, return, land and disarm sequence is the same
as ``three_drone_forward_return_nokov.py``.  This separate program adds only
measurement, configurable dwell/duration values, and non-blocking operator
confirmation.  It never loops over the 3x3 duration/repeat matrix.
"""

from __future__ import annotations

import argparse
from itertools import combinations
from math import hypot
from pathlib import Path
import sys

from crazyflie_py import Crazyswarm

CRAZYFLIE_TRANSPORT_ROOT = Path(__file__).resolve().parents[2]
if str(CRAZYFLIE_TRANSPORT_ROOT) not in sys.path:
    sys.path.insert(0, str(CRAZYFLIE_TRANSPORT_ROOT))

from hover_tests.flight.hover_three_nokov import (
    EXPECTED_ROBOTS,
    LAND_DURATION_S,
    LAND_HEIGHT_M,
    MocapMonitor,
    TAKEOFF_DURATION_S,
    TAKEOFF_HEIGHT_M,
    _check_start_separations,
    _check_statuses,
    _recover,
)
from hover_tests.recording.transport_experiment_recorder import (
    CommandReference,
    TransportExperimentRecorder,
    copy_positions,
    default_config_path,
    default_experiment_id,
    load_experiment_config,
    offset_targets,
    operator_confirmation,
)


TARGET_YAW_RAD = 0.0
GROUP_MASK = 0


def _check_planar_targets(mocap, reference, offset, label, threshold):
    failed = []
    for name in EXPECTED_ROBOTS:
        expected_x = reference[name][0] + offset[0]
        expected_y = reference[name][1] + offset[1]
        actual = mocap.positions[name]
        error = hypot(actual[0] - expected_x, actual[1] - expected_y)
        print(
            f"{name} {label}：实际=({actual[0]:.3f}, {actual[1]:.3f}) m，"
            f"目标=({expected_x:.3f}, {expected_y:.3f}) m，误差={error:.3f} m"
        )
        if error > threshold:
            failed.append(f"{name}={error:.3f}m")
    if failed:
        raise RuntimeError(
            f"{label}位置误差超过 {threshold:.2f} m：" + ", ".join(failed)
        )


def _check_in_flight_separations(mocap, minimum_separation):
    for first, second in combinations(EXPECTED_ROBOTS, 2):
        p1 = mocap.positions[first]
        p2 = mocap.positions[second]
        separation = hypot(p1[0] - p2[0], p1[1] - p2[1])
        if separation < minimum_separation:
            raise RuntimeError(
                f"{first} 与 {second} 飞行间距仅 {separation:.3f} m，"
                f"低于 {minimum_separation:.2f} m"
            )


def _wait_with_motion_checks(
    time_helper,
    mocap,
    crazyflies,
    recorder,
    duration,
    minimum_separation,
):
    end = time_helper.time() + duration
    while time_helper.time() < end:
        time_helper.sleep(min(0.10, end - time_helper.time()))
        now = time_helper.time()
        mocap.check_fresh(now)
        _check_statuses(crazyflies, now, require_armed=True)
        _check_in_flight_separations(mocap, minimum_separation)


def _parse_args():
    parser = argparse.ArgumentParser(
        description=(
            "无载三机单次 1.5 m 前进—返回标定实验；不会自动连续执行九次。"
        )
    )
    parser.add_argument("--config", type=Path, default=default_config_path())
    parser.add_argument("--duration", type=float, default=None, help="本次单程 goTo 时长(s)")
    parser.add_argument("--experiment-id", default=None)
    parser.add_argument("--trial-id", default="trial_001")
    parser.add_argument("--output-dir", type=Path, default=None)
    return parser.parse_args()


def main() -> None:
    args = _parse_args()
    config_path = args.config.expanduser().resolve()
    config = load_experiment_config(config_path)
    experiment_cfg = config["experiment"]
    safety_cfg = config["safety"]
    distance = float(experiment_cfg["distance_m"])
    durations = [float(value) for value in experiment_cfg["durations_s"]]
    move_duration = durations[0] if args.duration is None else float(args.duration)
    if not any(abs(move_duration - candidate) < 1e-9 for candidate in durations):
        raise ValueError(f"--duration 必须是 YAML 中的一个值：{durations}")
    if not bool(safety_cfg["run_one_trial_at_a_time"]):
        raise ValueError("本程序要求 safety.run_one_trial_at_a_time=true")
    if not bool(safety_cfg["require_operator_confirmation_between_trials"]):
        raise ValueError(
            "本程序要求 safety.require_operator_confirmation_between_trials=true"
        )

    forward_offset = (distance, 0.0, 0.0)
    return_offset = (-distance, 0.0, 0.0)
    hover_before = float(experiment_cfg["hover_before_s"])
    hover_goal = float(experiment_cfg["hover_at_goal_s"])
    hover_return = float(experiment_cfg["hover_after_return_s"])

    swarm = Crazyswarm()
    time_helper = swarm.timeHelper
    allcfs = swarm.allcfs

    available = set(allcfs.crazyfliesByName)
    expected = set(EXPECTED_ROBOTS)
    if available != expected:
        raise RuntimeError(f"机器人集合不符：预期 {sorted(expected)}，当前 {sorted(available)}")
    crazyflies = {name: allcfs.crazyfliesByName[name] for name in EXPECTED_ROBOTS}
    for name, expected_uri in EXPECTED_ROBOTS.items():
        actual_uri = crazyflies[name].uri
        if actual_uri != expected_uri:
            raise RuntimeError(f"{name} URI 不符：预期 {expected_uri}，实际 {actual_uri}")

    experiment_id = args.experiment_id or default_experiment_id("forward_return")
    recorder = TransportExperimentRecorder(
        allcfs,
        config,
        config_path,
        experiment_id,
        args.trial_id,
        "unloaded_forward_return",
        args.output_dir,
    )
    mocap = MocapMonitor(allcfs, EXPECTED_ROBOTS)
    armed = False
    airborne = False
    completed = False
    try:
        recorder.set_phase("PRE_TAKEOFF")
        print("[1/8] 等待三机状态和 NOKOV 位姿，同时记录预飞通信基线")
        time_helper.sleep(3.5)
        now = time_helper.time()
        mocap.check_fresh(now)
        _check_statuses(crazyflies, now, require_armed=False)
        _check_start_separations(mocap.positions)
        preflight_power = recorder.record_preflight_battery_snapshot(crazyflies)
        for name in EXPECTED_ROBOTS:
            position = mocap.positions[name]
            status = preflight_power[name]
            print(
                f"{name}：位置=({position[0]:.3f}, {position[1]:.3f}, "
                f"{position[2]:.3f}) m，battery={status['battery_voltage']:.3f} V，"
                f"pm_state={status['pm_state']}"
            )

        prompt = (
            f"确认 world +X 前方 {distance:.2f} m 航路及返回航路无障碍；"
            f"本次仅执行 duration={move_duration:.1f} s 的一个 trial，"
            "不会自动执行其余八次；三机和独立 emergency 终端均已检查。"
            "输入 FLY 继续："
        )
        if not operator_confirmation(prompt, time_helper):
            recorder.set_phase("ABORTED", {"reason": "operator_cancelled_before_arm"})
            print("未输入 FLY，测试取消，未执行 Arm")
            return
        recorder.record_event("OPERATOR_CONFIRMED")
        time_helper.sleep(0.5)
        now = time_helper.time()
        mocap.check_fresh(now)
        _check_statuses(crazyflies, now, require_armed=False)

        print("[2/8] 同步 Arm nokov1、nokov2 与 nokov3")
        sequence = recorder.next_command_sequence()
        recorder.timed_call(
            "arm", lambda: allcfs.arm(True), command_sequence=sequence,
            details={"arm": True, "send_mode": "broadcast"},
        )
        armed = True
        time_helper.sleep(2.5)
        now = time_helper.time()
        mocap.check_fresh(now)
        _check_statuses(crazyflies, now, require_armed=True)

        recorder.set_phase("TAKEOFF")
        print(f"[3/8] 同步起飞至 {TAKEOFF_HEIGHT_M:.2f} m")
        sequence = recorder.next_command_sequence()
        recorder.timed_call(
            "takeoff",
            lambda: allcfs.takeoff(
                targetHeight=TAKEOFF_HEIGHT_M, duration=TAKEOFF_DURATION_S
            ),
            relative=False,
            target_delta=(0.0, 0.0, TAKEOFF_HEIGHT_M),
            duration_s=TAKEOFF_DURATION_S,
            command_sequence=sequence,
            details={"target_height_m": TAKEOFF_HEIGHT_M, "send_mode": "broadcast"},
        )
        airborne = True
        _wait_with_motion_checks(
            time_helper, mocap, crazyflies, recorder, TAKEOFF_DURATION_S,
            float(safety_cfg["min_in_flight_separation_m"]),
        )

        recorder.set_phase("PRE_HOVER")
        print(f"起飞后悬停并采集基线 {hover_before:.1f} s")
        _wait_with_motion_checks(
            time_helper, mocap, crazyflies, recorder, hover_before,
            float(safety_cfg["min_in_flight_separation_m"]),
        )
        hover_reference = copy_positions(mocap)

        recorder.set_phase("FORWARD_COMMAND")
        print(f"[4/8] 沿 world +X 同步前移 {distance:.2f} m")
        command_starts = copy_positions(mocap)
        command_targets = offset_targets(command_starts, forward_offset)
        sequence = recorder.record_command(
            CommandReference(
                command_type="goTo",
                relative=True,
                duration_s=move_duration,
                yaw_rad=TARGET_YAW_RAD,
                group_mask=GROUP_MASK,
                send_mode="broadcast",
            ),
            command_starts,
            command_targets,
            forward_offset,
        )
        recorder.timed_call(
            "goTo", lambda: allcfs.goTo(
                forward_offset, yaw=TARGET_YAW_RAD, duration=move_duration
            ),
            relative=True, target_delta=forward_offset, duration_s=move_duration,
            command_sequence=sequence, details={"send_mode": "broadcast"},
        )
        recorder.set_phase("FORWARD_MOTION")
        _wait_with_motion_checks(
            time_helper, mocap, crazyflies, recorder, move_duration,
            float(safety_cfg["min_in_flight_separation_m"]),
        )

        recorder.set_phase("GOAL_HOVER")
        print(f"[5/8] 前方位置悬停 {hover_goal:.1f} s")
        _wait_with_motion_checks(
            time_helper, mocap, crazyflies, recorder, hover_goal,
            float(safety_cfg["min_in_flight_separation_m"]),
        )
        _check_planar_targets(
            mocap, hover_reference, forward_offset, "前移后",
            float(safety_cfg["max_position_error_m"]),
        )

        recorder.set_phase("RETURN_COMMAND")
        print("[6/8] 沿 world -X 同步返回原位")
        command_starts = copy_positions(mocap)
        command_targets = offset_targets(command_starts, return_offset)
        sequence = recorder.record_command(
            CommandReference(
                command_type="goTo", relative=True, duration_s=move_duration,
                yaw_rad=TARGET_YAW_RAD, group_mask=GROUP_MASK, send_mode="broadcast",
            ),
            command_starts,
            command_targets,
            return_offset,
        )
        recorder.timed_call(
            "goTo", lambda: allcfs.goTo(
                return_offset, yaw=TARGET_YAW_RAD, duration=move_duration
            ),
            relative=True, target_delta=return_offset, duration_s=move_duration,
            command_sequence=sequence, details={"send_mode": "broadcast"},
        )
        recorder.set_phase("RETURN_MOTION")
        _wait_with_motion_checks(
            time_helper, mocap, crazyflies, recorder, move_duration,
            float(safety_cfg["min_in_flight_separation_m"]),
        )

        recorder.set_phase("FINAL_HOVER")
        print(f"返回位置悬停并采集稳态数据 {hover_return:.1f} s")
        _wait_with_motion_checks(
            time_helper, mocap, crazyflies, recorder, hover_return,
            float(safety_cfg["min_in_flight_separation_m"]),
        )
        _check_planar_targets(
            mocap, hover_reference, (0.0, 0.0, 0.0), "返回后",
            float(safety_cfg["max_position_error_m"]),
        )

        recorder.set_phase("LAND")
        print("[7/8] 同步降落")
        sequence = recorder.next_command_sequence()
        recorder.timed_call(
            "land",
            lambda: allcfs.land(targetHeight=LAND_HEIGHT_M, duration=LAND_DURATION_S),
            relative=False, target_delta=(0.0, 0.0, LAND_HEIGHT_M),
            duration_s=LAND_DURATION_S, command_sequence=sequence,
            details={"target_height_m": LAND_HEIGHT_M, "send_mode": "broadcast"},
        )
        _wait_with_motion_checks(
            time_helper, mocap, crazyflies, recorder, LAND_DURATION_S + 1.0,
            float(safety_cfg["min_in_flight_separation_m"]),
        )
        airborne = False

        print("[8/8] 同步 Disarm")
        sequence = recorder.next_command_sequence()
        recorder.timed_call(
            "arm", lambda: allcfs.arm(False), command_sequence=sequence,
            details={"arm": False, "send_mode": "broadcast"},
        )
        armed = False
        time_helper.sleep(1.0)
        recorder.set_phase("FINISHED")
        recorder.record_event("TRIAL_FINISHED")
        completed = True
        print(f"单次三机 1.5 m 前进—返回标定完成，数据目录：{recorder.output_dir}")

    except KeyboardInterrupt:
        recorder.set_phase("ABORTED", {"reason": "keyboard_interrupt"})
        recorder.record_event("TRIAL_ABORTED", details={"reason": "keyboard_interrupt"})
        print("\n检测到 Ctrl-C，执行三机恢复流程")
        if armed:
            _recover(allcfs, time_helper, airborne)
        raise
    except Exception as exc:
        recorder.set_phase("ABORTED", {"reason": repr(exc)})
        recorder.record_event("TRIAL_ABORTED", details={"reason": repr(exc)})
        print("三机标定脚本异常，执行恢复流程")
        if armed:
            try:
                _recover(allcfs, time_helper, airborne)
            except Exception as recovery_error:
                print(f"自动恢复失败：{recovery_error}")
        raise
    finally:
        if not completed and recorder.phase != "ABORTED":
            recorder.set_phase("ABORTED", {"reason": "trial_not_completed"})
        recorder.close()


if __name__ == "__main__":
    main()
