#!/usr/bin/env python3

"""Instrumented copy of the three-quad one-way suspended-payload experiment.

The original ``three_drone_payload_transport_nokov.py`` is intentionally left
unchanged.  This copy preserves its upload/Arm/takeoff/startTrajectory/land
control sequence and adds calibration data recording.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

from crazyflie_py import Crazyswarm

CRAZYFLIE_TRANSPORT_ROOT = Path(__file__).resolve().parents[2]
if str(CRAZYFLIE_TRANSPORT_ROOT) not in sys.path:
    sys.path.insert(0, str(CRAZYFLIE_TRANSPORT_ROOT))

from hover_tests.flight.hover_three_nokov import (
    EXPECTED_ROBOTS,
    LAND_HEIGHT_M,
    MocapMonitor,
    _check_start_separations,
    _check_statuses,
)
from hover_tests.flight.three_drone_payload_transport_nokov import (
    MONITOR_PERIOD_S,
    PROGRESS_PRINT_PERIOD_S,
    TRAJECTORY_ID,
    _build_transport_trajectory,
    _centroid,
    _copy_positions,
    _recover_slowly,
    _reference_offsets,
    _report_destination,
    _run_safety_checks,
    _smoothstep7,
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


GROUP_MASK = 0


def _wait_with_recorded_checks(
    time_helper,
    mocap,
    crazyflies,
    recorder,
    duration,
    reference_offsets=None,
    target_height=None,
):
    end_time = time_helper.time() + duration
    while time_helper.time() < end_time:
        time_helper.sleep(min(MONITOR_PERIOD_S, end_time - time_helper.time()))
        _run_safety_checks(
            time_helper,
            mocap,
            crazyflies,
            reference_offsets,
            target_height,
        )


def _monitor_transport_recorded(
    time_helper,
    mocap,
    crazyflies,
    recorder,
    duration,
    distance,
    start_centroid,
    reference_offsets,
    target_height,
    tracking_warning,
):
    start_time = time_helper.time()
    end_time = start_time + duration
    next_print_time = start_time
    while time_helper.time() < end_time:
        time_helper.sleep(min(MONITOR_PERIOD_S, end_time - time_helper.time()))
        maximum_formation_error = _run_safety_checks(
            time_helper,
            mocap,
            crazyflies,
            reference_offsets,
            target_height,
        )
        now = time_helper.time()
        if now < next_print_time and now < end_time:
            continue
        elapsed = min(duration, max(0.0, now - start_time))
        expected_offset = distance * _smoothstep7(elapsed / duration)
        expected_centroid = (start_centroid[0] + expected_offset, start_centroid[1])
        actual_centroid = _centroid(mocap.positions)
        dx = actual_centroid[0] - expected_centroid[0]
        dy = actual_centroid[1] - expected_centroid[1]
        tracking_error = (dx * dx + dy * dy) ** 0.5
        prefix = "警告：" if tracking_error > tracking_warning else ""
        print(
            f"{prefix}运输 {elapsed:5.1f}/{duration:.1f} s，"
            f"质心=({actual_centroid[0]:.3f}, {actual_centroid[1]:.3f}) m，"
            f"期望 X 位移={expected_offset:.3f} m，跟踪误差={tracking_error:.3f} m，"
            f"编队形变={maximum_formation_error:.3f} m"
        )
        next_print_time += PROGRESS_PRINT_PERIOD_S


def _trajectory_coefficients(trajectory):
    pieces = []
    for polynomial in trajectory.polynomials:
        pieces.append({
            "duration_s": float(polynomial.duration),
            "x": [float(value) for value in polynomial.px.p],
            "y": [float(value) for value in polynomial.py.p],
            "z": [float(value) for value in polynomial.pz.p],
            "yaw": [float(value) for value in polynomial.pyaw.p],
        })
    return {"pieces": pieces}


def _parse_args():
    parser = argparse.ArgumentParser(
        description=(
            "三机吊载单程 1.5 m 标定实验；保留原程序并另行记录事件、命令和 ROS 数据。"
        )
    )
    parser.add_argument("--config", type=Path, default=default_config_path())
    parser.add_argument("--height", type=float, default=None)
    parser.add_argument("--distance", type=float, default=None)
    parser.add_argument("--takeoff-duration", type=float, default=None)
    parser.add_argument("--transport-duration", type=float, default=None)
    parser.add_argument("--pre-settle", type=float, default=None)
    parser.add_argument("--post-settle", type=float, default=None)
    parser.add_argument("--land-duration", type=float, default=None)
    parser.add_argument("--experiment-id", default=None)
    parser.add_argument("--trial-id", default="trial_001")
    parser.add_argument("--output-dir", type=Path, default=None)
    return parser.parse_args()


def main():
    args = _parse_args()
    config_path = args.config.expanduser().resolve()
    config = load_experiment_config(config_path)
    transport_cfg = config["payload_transport"]
    safety_cfg = config["safety"]
    if not bool(safety_cfg["run_one_trial_at_a_time"]):
        raise ValueError("本程序要求 safety.run_one_trial_at_a_time=true")
    if not bool(safety_cfg["require_operator_confirmation_between_trials"]):
        raise ValueError(
            "本程序要求 safety.require_operator_confirmation_between_trials=true"
        )

    height = float(transport_cfg["height_m"] if args.height is None else args.height)
    distance = float(transport_cfg["distance_m"] if args.distance is None else args.distance)
    takeoff_duration = float(
        transport_cfg["takeoff_duration_s"]
        if args.takeoff_duration is None else args.takeoff_duration
    )
    transport_duration = float(
        transport_cfg["transport_duration_s"]
        if args.transport_duration is None else args.transport_duration
    )
    pre_settle = float(
        transport_cfg["hover_before_s"] if args.pre_settle is None else args.pre_settle
    )
    post_settle = float(
        transport_cfg["hover_at_goal_s"] if args.post_settle is None else args.post_settle
    )
    land_duration = float(
        transport_cfg["land_duration_s"] if args.land_duration is None else args.land_duration
    )
    if height <= LAND_HEIGHT_M:
        raise ValueError(f"--height 必须大于 {LAND_HEIGHT_M:.2f} m")
    if abs(distance) < 0.01:
        raise ValueError("--distance 的绝对值必须至少为 0.01 m")
    if takeoff_duration < 4.0 or land_duration < 4.0:
        raise ValueError("吊载起飞和降落时间均不得小于 4.0 s")
    if transport_duration < 8.0:
        raise ValueError("吊载运输时间不得小于 8.0 s")
    if pre_settle < 0.0 or post_settle < 0.0:
        raise ValueError("悬停时间不得为负数")

    trajectory = _build_transport_trajectory(distance, transport_duration)
    coefficients = _trajectory_coefficients(trajectory)
    swarm = Crazyswarm()
    time_helper = swarm.timeHelper
    allcfs = swarm.allcfs

    available = set(allcfs.crazyfliesByName)
    expected = set(EXPECTED_ROBOTS)
    if available != expected:
        raise RuntimeError(
            f"机器人集合不符：预期 {sorted(expected)}，当前 {sorted(available)}。"
        )
    crazyflies = {name: allcfs.crazyfliesByName[name] for name in EXPECTED_ROBOTS}
    for name, expected_uri in EXPECTED_ROBOTS.items():
        actual_uri = crazyflies[name].uri
        if actual_uri != expected_uri:
            raise RuntimeError(f"{name} URI 不符：预期 {expected_uri}，实际 {actual_uri}")

    experiment_id = args.experiment_id or default_experiment_id("payload_transport")
    recorder = TransportExperimentRecorder(
        allcfs,
        config,
        config_path,
        experiment_id,
        args.trial_id,
        "suspended_payload_one_way",
        args.output_dir,
    )
    mocap = MocapMonitor(allcfs, EXPECTED_ROBOTS)
    armed = False
    airborne = False
    completed = False
    try:
        recorder.set_phase("PRE_TAKEOFF")
        print("[1/9] 等待三机状态和 NOKOV 位姿，同时记录预飞通信基线")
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

        direction = "world +X" if distance > 0.0 else "world -X"
        total_duration = (
            takeoff_duration + pre_settle + transport_duration + post_settle + land_duration
        )
        prompt = (
            "本程序不会监测负载刚体。确认三机、吊绳和负载连接可靠，负载离地"
            "高度充足，起飞区、航路及降落区无障碍，独立 emergency 终端已就绪；"
            f"三机将升至 {height:.2f} m，沿 {direction} 运输 {abs(distance):.2f} m "
            f"后降落，计划运动时间约 {total_duration:.1f} s。输入 FLY 继续："
        )
        if not operator_confirmation(prompt, time_helper):
            recorder.set_phase("ABORTED", {"reason": "operator_cancelled_before_arm"})
            print("未输入 FLY，实验取消，未执行 Arm")
            return
        recorder.record_event("OPERATOR_CONFIRMED")
        time_helper.sleep(0.5)
        now = time_helper.time()
        mocap.check_fresh(now)
        _check_statuses(crazyflies, now, require_armed=False)

        print("[2/9] 向三台飞机上传相同的七次平滑相对轨迹")
        upload_starts = copy_positions(mocap)
        upload_targets = offset_targets(upload_starts, (distance, 0.0, 0.0))
        for send_order, (name, crazyflie) in enumerate(crazyflies.items(), start=1):
            sequence = recorder.record_command(
                CommandReference(
                    command_type="uploadTrajectory",
                    relative=True,
                    duration_s=transport_duration,
                    send_mode="individual",
                    trajectory_id=TRAJECTORY_ID,
                    reference_scope="uploaded_polynomial_definition_no_motion",
                    reference_note=(
                        "Upload defines the relative polynomial but does not execute it. "
                        "The actual execution start is recorded with startTrajectory."
                    ),
                    trajectory_coefficients=coefficients,
                ),
                upload_starts,
                upload_targets,
                (distance, 0.0, 0.0),
                send_order=send_order,
                robot_subset=(name,),
            )
            recorder.timed_call(
                "uploadTrajectory",
                lambda cf=crazyflie: cf.uploadTrajectory(TRAJECTORY_ID, 0, trajectory),
                relative=True,
                target_delta=(distance, 0.0, 0.0),
                duration_s=transport_duration,
                command_sequence=sequence,
                details={"robot_name": name, "send_mode": "individual"},
            )
            print(f"{name} 轨迹上传完成")

        print("[3/9] 同步 Arm 三机")
        sequence = recorder.next_command_sequence()
        recorder.timed_call(
            "arm", lambda: allcfs.arm(True), command_sequence=sequence,
            details={"arm": True, "send_mode": "broadcast"},
        )
        armed = True
        time_helper.sleep(2.5)
        _run_safety_checks(time_helper, mocap, crazyflies)

        recorder.set_phase("TAKEOFF")
        print(f"[4/9] 用 {takeoff_duration:.1f} s 同步慢速起飞至 {height:.2f} m")
        sequence = recorder.next_command_sequence()
        recorder.timed_call(
            "takeoff",
            lambda: allcfs.takeoff(targetHeight=height, duration=takeoff_duration),
            relative=False,
            target_delta=(0.0, 0.0, height),
            duration_s=takeoff_duration,
            command_sequence=sequence,
            details={"target_height_m": height, "send_mode": "broadcast"},
        )
        airborne = True
        _wait_with_recorded_checks(
            time_helper, mocap, crazyflies, recorder, takeoff_duration
        )

        recorder.set_phase("PRE_HOVER")
        print(f"[5/9] 起飞后稳定等待 {pre_settle:.1f} s")
        _wait_with_recorded_checks(
            time_helper, mocap, crazyflies, recorder, pre_settle,
            target_height=height,
        )
        start_positions = _copy_positions(mocap)
        start_centroid = _centroid(start_positions)
        reference_offsets = _reference_offsets(start_positions, start_centroid)
        print(
            "运输起始质心："
            f"({start_centroid[0]:.3f}, {start_centroid[1]:.3f}, "
            f"{start_centroid[2]:.3f}) m"
        )

        recorder.set_phase("FORWARD_COMMAND")
        print(
            f"[6/9] 沿 {direction} 平滑运输 {abs(distance):.2f} m，"
            f"用时 {transport_duration:.1f} s"
        )
        command_starts = copy_positions(mocap)
        command_targets = offset_targets(command_starts, (distance, 0.0, 0.0))
        sequence = recorder.record_command(
            CommandReference(
                command_type="startTrajectory",
                relative=True,
                duration_s=transport_duration,
                send_mode="broadcast",
                group_mask=GROUP_MASK,
                trajectory_id=TRAJECTORY_ID,
                timescale=1.0,
                reverse=False,
                reference_scope="uploaded_polynomial_plus_execution_endpoints",
                reference_note=(
                    "Exact uploaded coefficients are preserved. Firmware internal "
                    "instantaneous setpoint telemetry is not enabled."
                ),
                trajectory_coefficients=coefficients,
            ),
            command_starts,
            command_targets,
            (distance, 0.0, 0.0),
        )
        recorder.timed_call(
            "startTrajectory",
            lambda: allcfs.startTrajectory(
                TRAJECTORY_ID, timescale=1.0, reverse=False, relative=True
            ),
            relative=True,
            target_delta=(distance, 0.0, 0.0),
            duration_s=transport_duration,
            command_sequence=sequence,
            details={"send_mode": "broadcast", "trajectory_id": TRAJECTORY_ID},
        )
        recorder.set_phase("FORWARD_MOTION")
        _monitor_transport_recorded(
            time_helper,
            mocap,
            crazyflies,
            recorder,
            transport_duration,
            distance,
            start_centroid,
            reference_offsets,
            height,
            float(safety_cfg["tracking_warning_m"]),
        )

        recorder.set_phase("GOAL_HOVER")
        print(f"[7/9] 目标点稳定等待 {post_settle:.1f} s")
        _wait_with_recorded_checks(
            time_helper,
            mocap,
            crazyflies,
            recorder,
            post_settle,
            reference_offsets=reference_offsets,
            target_height=height,
        )
        _report_destination(mocap.positions, start_positions, distance)

        recorder.set_phase("LAND")
        print(f"[8/9] 用 {land_duration:.1f} s 在目标点同步慢速降落")
        sequence = recorder.next_command_sequence()
        recorder.timed_call(
            "land",
            lambda: allcfs.land(targetHeight=LAND_HEIGHT_M, duration=land_duration),
            relative=False,
            target_delta=(0.0, 0.0, LAND_HEIGHT_M),
            duration_s=land_duration,
            command_sequence=sequence,
            details={"target_height_m": LAND_HEIGHT_M, "send_mode": "broadcast"},
        )
        _wait_with_recorded_checks(
            time_helper,
            mocap,
            crazyflies,
            recorder,
            land_duration + 1.0,
            reference_offsets=reference_offsets,
        )
        airborne = False

        print("[9/9] 同步 Disarm")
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
        print(f"三机吊载单程标定完成，数据目录：{recorder.output_dir}")

    except KeyboardInterrupt:
        recorder.set_phase("ABORTED", {"reason": "keyboard_interrupt"})
        recorder.record_event("TRIAL_ABORTED", details={"reason": "keyboard_interrupt"})
        print("\n检测到 Ctrl-C，执行三机慢速恢复流程")
        if armed:
            _recover_slowly(allcfs, time_helper, airborne, land_duration)
        raise
    except Exception as exc:
        recorder.set_phase("ABORTED", {"reason": repr(exc)})
        recorder.record_event("TRIAL_ABORTED", details={"reason": repr(exc)})
        print("三机负载标定脚本异常，执行恢复流程")
        if armed:
            try:
                _recover_slowly(allcfs, time_helper, airborne, land_duration)
            except Exception as recovery_error:
                print(f"自动恢复失败：{recovery_error}")
        raise
    finally:
        if not completed and recorder.phase != "ABORTED":
            recorder.set_phase("ABORTED", {"reason": "trial_not_completed"})
        recorder.close()


if __name__ == "__main__":
    main()
