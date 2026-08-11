#!/usr/bin/env python3

"""Slow one-way transport with a payload suspended under three Crazyflies.

Only the three UAV rigid bodies are monitored. The payload itself is not part
of the motion-capture feedback in this experiment.
"""

import argparse
from itertools import combinations
from math import hypot
from pathlib import Path
import sys

import numpy as np

from crazyflie_py import Crazyswarm
from crazyflie_py.uav_trajectory import Polynomial4D, Trajectory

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


DEFAULT_HEIGHT_M = 0.80
DEFAULT_DISTANCE_M = 1.50
DEFAULT_TAKEOFF_DURATION_S = 8.0
DEFAULT_TRANSPORT_DURATION_S = 15.0
DEFAULT_PRE_TRANSPORT_SETTLE_S = 5.0
DEFAULT_POST_TRANSPORT_SETTLE_S = 5.0
DEFAULT_LAND_DURATION_S = 8.0

MIN_IN_FLIGHT_SEPARATION_M = 0.35
MAX_FORMATION_DISTORTION_M = 0.50
MAX_HEIGHT_ERROR_M = 0.15
TRACKING_WARNING_M = 0.25
TRAJECTORY_ID = 2
MONITOR_PERIOD_S = 0.05
PROGRESS_PRINT_PERIOD_S = 1.0


def _smoothstep7(normalized_time):
    """Seventh-order phase with zero velocity/acceleration/jerk at both ends."""
    u = min(1.0, max(0.0, normalized_time))
    return 35.0 * u**4 - 84.0 * u**5 + 70.0 * u**6 - 20.0 * u**7


def _build_transport_trajectory(distance, duration):
    """Build one relative world-X trajectory using a seventh-order polynomial."""
    coefficients_x = np.asarray(
        [
            0.0,
            0.0,
            0.0,
            0.0,
            35.0 * distance / duration**4,
            -84.0 * distance / duration**5,
            70.0 * distance / duration**6,
            -20.0 * distance / duration**7,
        ],
        dtype=float,
    )
    zero_polynomial = np.zeros(8, dtype=float)
    trajectory = Trajectory()
    trajectory.polynomials = [
        Polynomial4D(
            duration,
            coefficients_x,
            zero_polynomial,
            zero_polynomial,
            zero_polynomial,
        )
    ]
    trajectory.duration = duration
    return trajectory


def _copy_positions(mocap):
    return {
        name: tuple(mocap.positions[name])
        for name in EXPECTED_ROBOTS
    }


def _centroid(positions):
    count = len(positions)
    return tuple(
        sum(position[axis] for position in positions.values()) / count
        for axis in range(3)
    )


def _reference_offsets(positions, centroid):
    return {
        name: (
            position[0] - centroid[0],
            position[1] - centroid[1],
        )
        for name, position in positions.items()
    }


def _formation_errors(positions, reference_offsets):
    current_centroid = _centroid(positions)
    errors = {}
    for name, position in positions.items():
        current_offset = (
            position[0] - current_centroid[0],
            position[1] - current_centroid[1],
        )
        reference = reference_offsets[name]
        errors[name] = hypot(
            current_offset[0] - reference[0],
            current_offset[1] - reference[1],
        )
    return errors


def _check_in_flight_separations(positions):
    for first, second in combinations(EXPECTED_ROBOTS, 2):
        first_position = positions[first]
        second_position = positions[second]
        separation = hypot(
            first_position[0] - second_position[0],
            first_position[1] - second_position[1],
        )
        if separation < MIN_IN_FLIGHT_SEPARATION_M:
            raise RuntimeError(
                f"{first} 与 {second} 飞行间距仅 {separation:.3f} m，"
                f"低于 {MIN_IN_FLIGHT_SEPARATION_M:.2f} m"
            )


def _check_formation_shape(positions, reference_offsets):
    errors = _formation_errors(positions, reference_offsets)
    worst_name, maximum_error = max(
        errors.items(),
        key=lambda item: item[1],
    )
    if maximum_error > MAX_FORMATION_DISTORTION_M:
        raise RuntimeError(
            f"编队形变过大：{worst_name} 相对队形误差 "
            f"{maximum_error:.3f} m，阈值 "
            f"{MAX_FORMATION_DISTORTION_M:.2f} m"
        )
    return maximum_error


def _check_flight_height(positions, target_height):
    for name, position in positions.items():
        height_error = abs(position[2] - target_height)
        if height_error > MAX_HEIGHT_ERROR_M:
            raise RuntimeError(
                f"{name} 高度 {position[2]:.3f} m，与目标高度 "
                f"{target_height:.2f} m 相差 {height_error:.3f} m，"
                f"超过 {MAX_HEIGHT_ERROR_M:.2f} m"
            )


def _run_safety_checks(
    time_helper,
    mocap,
    crazyflies,
    reference_offsets=None,
    target_height=None,
):
    now = time_helper.time()
    mocap.check_fresh(now)
    _check_statuses(crazyflies, now, require_armed=True)
    _check_in_flight_separations(mocap.positions)
    if target_height is not None:
        _check_flight_height(mocap.positions, target_height)
    if reference_offsets is not None:
        return _check_formation_shape(
            mocap.positions,
            reference_offsets,
        )
    return 0.0


def _wait_with_checks(
    time_helper,
    mocap,
    crazyflies,
    duration,
    reference_offsets=None,
    target_height=None,
):
    end_time = time_helper.time() + duration
    while time_helper.time() < end_time:
        time_helper.sleep(
            min(MONITOR_PERIOD_S, end_time - time_helper.time())
        )
        _run_safety_checks(
            time_helper,
            mocap,
            crazyflies,
            reference_offsets,
            target_height,
        )


def _monitor_transport(
    time_helper,
    mocap,
    crazyflies,
    duration,
    distance,
    start_centroid,
    reference_offsets,
    target_height,
):
    start_time = time_helper.time()
    end_time = start_time + duration
    next_print_time = start_time

    while time_helper.time() < end_time:
        time_helper.sleep(
            min(MONITOR_PERIOD_S, end_time - time_helper.time())
        )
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
        expected_centroid = (
            start_centroid[0] + expected_offset,
            start_centroid[1],
        )
        actual_centroid = _centroid(mocap.positions)
        tracking_error = hypot(
            actual_centroid[0] - expected_centroid[0],
            actual_centroid[1] - expected_centroid[1],
        )
        prefix = "警告：" if tracking_error > TRACKING_WARNING_M else ""
        print(
            f"{prefix}运输 {elapsed:5.1f}/{duration:.1f} s，"
            f"质心=({actual_centroid[0]:.3f}, "
            f"{actual_centroid[1]:.3f}) m，"
            f"期望 X 位移={expected_offset:.3f} m，"
            f"跟踪误差={tracking_error:.3f} m，"
            f"编队形变={maximum_formation_error:.3f} m"
        )
        next_print_time += PROGRESS_PRINT_PERIOD_S


def _report_destination(positions, start_positions, distance):
    errors = {}
    print("目标点到达情况：")
    for name in EXPECTED_ROBOTS:
        actual = positions[name]
        expected = (
            start_positions[name][0] + distance,
            start_positions[name][1],
        )
        error = hypot(
            actual[0] - expected[0],
            actual[1] - expected[1],
        )
        errors[name] = error
        print(
            f"  {name}：实际=({actual[0]:.3f}, {actual[1]:.3f}) m，"
            f"目标=({expected[0]:.3f}, {expected[1]:.3f}) m，"
            f"误差={error:.3f} m"
        )

    worst_name, maximum_error = max(errors.items(), key=lambda item: item[1])
    if maximum_error > TRACKING_WARNING_M:
        print(
            f"警告：{worst_name} 目标点误差 {maximum_error:.3f} m，"
            f"超过建议值 {TRACKING_WARNING_M:.2f} m；程序仍执行慢速降落"
        )
    return maximum_error


def _recover_slowly(allcfs, time_helper, airborne, land_duration):
    try:
        if airborne:
            print("尝试让三台飞机慢速降落")
            allcfs.land(
                targetHeight=LAND_HEIGHT_M,
                duration=land_duration,
            )
            time_helper.sleep(land_duration + 1.0)
    finally:
        print("发送三机 Disarm")
        allcfs.arm(False)
        time_helper.sleep(1.0)


def _parse_args():
    parser = argparse.ArgumentParser(
        description=(
            "三台 Crazyflie 悬挂负载，慢速起飞至 0.8 m，沿 world X "
            "方向运输 1.5 m 后慢速降落；不使用负载刚体反馈。"
        )
    )
    parser.add_argument(
        "--height",
        type=float,
        default=DEFAULT_HEIGHT_M,
        help=f"飞行高度，单位 m（默认：{DEFAULT_HEIGHT_M:.2f}）",
    )
    parser.add_argument(
        "--distance",
        type=float,
        default=DEFAULT_DISTANCE_M,
        help=(
            "沿 world X 的运输距离，单位 m；正数为 +X，负数为 -X"
            f"（默认：{DEFAULT_DISTANCE_M:.2f}）"
        ),
    )
    parser.add_argument(
        "--takeoff-duration",
        type=float,
        default=DEFAULT_TAKEOFF_DURATION_S,
        help=f"起飞时间，单位 s（默认：{DEFAULT_TAKEOFF_DURATION_S:.1f}）",
    )
    parser.add_argument(
        "--transport-duration",
        type=float,
        default=DEFAULT_TRANSPORT_DURATION_S,
        help=(
            "水平运输时间，单位 s"
            f"（默认：{DEFAULT_TRANSPORT_DURATION_S:.1f}）"
        ),
    )
    parser.add_argument(
        "--pre-settle",
        type=float,
        default=DEFAULT_PRE_TRANSPORT_SETTLE_S,
        help=(
            "起飞后稳定等待时间，单位 s"
            f"（默认：{DEFAULT_PRE_TRANSPORT_SETTLE_S:.1f}）"
        ),
    )
    parser.add_argument(
        "--post-settle",
        type=float,
        default=DEFAULT_POST_TRANSPORT_SETTLE_S,
        help=(
            "到达后稳定等待时间，单位 s"
            f"（默认：{DEFAULT_POST_TRANSPORT_SETTLE_S:.1f}）"
        ),
    )
    parser.add_argument(
        "--land-duration",
        type=float,
        default=DEFAULT_LAND_DURATION_S,
        help=f"降落时间，单位 s（默认：{DEFAULT_LAND_DURATION_S:.1f}）",
    )
    args = parser.parse_args()

    if args.height <= LAND_HEIGHT_M:
        parser.error(
            f"--height 必须大于降落高度 {LAND_HEIGHT_M:.2f} m"
        )
    if abs(args.distance) < 0.01:
        parser.error("--distance 的绝对值必须至少为 0.01 m")
    if args.takeoff_duration < 4.0:
        parser.error("吊载实验的 --takeoff-duration 不能小于 4.0 s")
    if args.transport_duration < 8.0:
        parser.error("吊载实验的 --transport-duration 不能小于 8.0 s")
    if args.pre_settle < 0.0 or args.post_settle < 0.0:
        parser.error("--pre-settle 和 --post-settle 不能为负数")
    if args.land_duration < 4.0:
        parser.error("吊载实验的 --land-duration 不能小于 4.0 s")
    return args


def main():
    args = _parse_args()
    trajectory = _build_transport_trajectory(
        args.distance,
        args.transport_duration,
    )

    swarm = Crazyswarm()
    time_helper = swarm.timeHelper
    allcfs = swarm.allcfs

    available = set(allcfs.crazyfliesByName)
    expected = set(EXPECTED_ROBOTS)
    if available != expected:
        raise RuntimeError(
            f"机器人集合不符：预期 {sorted(expected)}，"
            f"当前 {sorted(available)}。运行前需启用全部三机。"
        )

    crazyflies = {
        name: allcfs.crazyfliesByName[name]
        for name in EXPECTED_ROBOTS
    }
    for name, expected_uri in EXPECTED_ROBOTS.items():
        actual_uri = crazyflies[name].uri
        if actual_uri != expected_uri:
            raise RuntimeError(
                f"{name} URI 不符：预期 {expected_uri}，实际 {actual_uri}"
            )

    mocap = MocapMonitor(allcfs, EXPECTED_ROBOTS)
    print("[1/9] 等待三机状态和 NOKOV 位姿")
    time_helper.sleep(3.5)
    now = time_helper.time()
    mocap.check_fresh(now)
    _check_statuses(crazyflies, now, require_armed=False)
    _check_start_separations(mocap.positions)

    for name in EXPECTED_ROBOTS:
        position = mocap.positions[name]
        status = crazyflies[name].get_status()
        print(
            f"{name}：位置=({position[0]:.3f}, {position[1]:.3f}, "
            f"{position[2]:.3f}) m，battery={status['battery']:.3f} V，"
            f"pm_state={status['pm_state']}"
        )

    direction = "world +X" if args.distance > 0.0 else "world -X"
    total_duration = (
        args.takeoff_duration
        + args.pre_settle
        + args.transport_duration
        + args.post_settle
        + args.land_duration
    )
    confirmation = input(
        "本程序不会监测负载刚体。确认三机、吊绳和负载连接可靠，负载离地"
        "高度充足，起飞区、航路及降落区无障碍，独立 emergency 终端已就绪；"
        f"三机将升至 {args.height:.2f} m，沿 {direction} 运输 "
        f"{abs(args.distance):.2f} m 后降落，计划运动时间约 "
        f"{total_duration:.1f} s。输入 FLY 继续："
    ).strip()
    if confirmation != "FLY":
        print("未输入 FLY，实验取消，未执行 Arm")
        return

    # input() blocks ROS callbacks; refresh all safety data before uploading/arming.
    time_helper.sleep(0.5)
    now = time_helper.time()
    mocap.check_fresh(now)
    _check_statuses(crazyflies, now, require_armed=False)
    _check_start_separations(mocap.positions)

    armed = False
    airborne = False
    try:
        print("[2/9] 向三台飞机上传相同的七次平滑相对轨迹")
        for name, crazyflie in crazyflies.items():
            crazyflie.uploadTrajectory(
                TRAJECTORY_ID,
                0,
                trajectory,
            )
            print(f"{name} 轨迹上传完成")

        print("[3/9] 同步 Arm 三机")
        allcfs.arm(True)
        armed = True
        time_helper.sleep(2.5)
        _run_safety_checks(time_helper, mocap, crazyflies)

        print(
            f"[4/9] 用 {args.takeoff_duration:.1f} s "
            f"同步慢速起飞至 {args.height:.2f} m"
        )
        allcfs.takeoff(
            targetHeight=args.height,
            duration=args.takeoff_duration,
        )
        airborne = True
        _wait_with_checks(
            time_helper,
            mocap,
            crazyflies,
            args.takeoff_duration,
        )

        print(f"[5/9] 起飞后稳定等待 {args.pre_settle:.1f} s")
        _wait_with_checks(
            time_helper,
            mocap,
            crazyflies,
            args.pre_settle,
            target_height=args.height,
        )
        start_positions = _copy_positions(mocap)
        start_centroid = _centroid(start_positions)
        reference_offsets = _reference_offsets(
            start_positions,
            start_centroid,
        )
        print(
            "运输起始质心："
            f"({start_centroid[0]:.3f}, {start_centroid[1]:.3f}, "
            f"{start_centroid[2]:.3f}) m"
        )

        print(
            f"[6/9] 沿 {direction} 平滑运输 {abs(args.distance):.2f} m，"
            f"用时 {args.transport_duration:.1f} s"
        )
        allcfs.startTrajectory(
            TRAJECTORY_ID,
            timescale=1.0,
            reverse=False,
            relative=True,
        )
        _monitor_transport(
            time_helper,
            mocap,
            crazyflies,
            args.transport_duration,
            args.distance,
            start_centroid,
            reference_offsets,
            args.height,
        )

        print(f"[7/9] 目标点稳定等待 {args.post_settle:.1f} s")
        _wait_with_checks(
            time_helper,
            mocap,
            crazyflies,
            args.post_settle,
            reference_offsets=reference_offsets,
            target_height=args.height,
        )
        _report_destination(
            mocap.positions,
            start_positions,
            args.distance,
        )

        print(
            f"[8/9] 用 {args.land_duration:.1f} s "
            "在目标点同步慢速降落"
        )
        allcfs.land(
            targetHeight=LAND_HEIGHT_M,
            duration=args.land_duration,
        )
        _wait_with_checks(
            time_helper,
            mocap,
            crazyflies,
            args.land_duration + 1.0,
            reference_offsets=reference_offsets,
        )
        airborne = False

        print("[9/9] 同步 Disarm")
        allcfs.arm(False)
        armed = False
        time_helper.sleep(1.0)
        print("三机悬挂负载单程运输实验完成")

    except KeyboardInterrupt:
        print("\n检测到 Ctrl-C，执行三机慢速恢复流程")
        if armed:
            _recover_slowly(
                allcfs,
                time_helper,
                airborne,
                args.land_duration,
            )
        raise
    except Exception:
        print("三机负载运输脚本异常，执行恢复流程")
        if armed:
            try:
                _recover_slowly(
                    allcfs,
                    time_helper,
                    airborne,
                    args.land_duration,
                )
            except Exception as recovery_error:
                print(f"自动恢复失败：{recovery_error}")
        raise


if __name__ == "__main__":
    main()
