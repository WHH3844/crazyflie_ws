#!/usr/bin/env python3

"""Fly three Crazyflies as one fixed formation around a small circle.

The formation keeps its initial shape and its orientation in the world frame.
Its motion-capture centroid follows a circle that starts and ends at the
initial hovering centroid.
"""

import argparse
from itertools import combinations
from math import cos, hypot, pi, sin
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
    LAND_DURATION_S,
    LAND_HEIGHT_M,
    MocapMonitor,
    TAKEOFF_DURATION_S,
    _check_start_separations,
    _check_statuses,
    _recover,
)


DEFAULT_RADIUS_M = 0.20
DEFAULT_HEIGHT_M = 0.30
DEFAULT_SEGMENTS = 24
DEFAULT_SEGMENT_DURATION_S = 0.60
DEFAULT_LAPS = 1

PRE_CIRCLE_HOVER_S = 2.0
POST_CIRCLE_HOVER_S = 2.0

MIN_IN_FLIGHT_SEPARATION_M = 0.35
MAX_CENTROID_ERROR_M = 0.15
MAX_FORMATION_DISTORTION_M = 0.10
MAX_VEHICLE_POSITION_ERROR_M = 0.20
MAX_HEIGHT_ERROR_M = 0.12
TRAJECTORY_ID = 1
MAX_TRAJECTORY_PIECES = 30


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
            position[2] - centroid[2],
        )
        for name, position in positions.items()
    }


def _circle_offset(radius, theta):
    """Offset from the circle's start point at theta=0."""
    return (
        radius * (cos(theta) - 1.0),
        radius * sin(theta),
        0.0,
    )


def _quintic_coefficients(
    duration,
    position_start,
    velocity_start,
    acceleration_start,
    position_end,
    velocity_end,
    acceleration_end,
):
    """Return eight coefficients for a C2-continuous quintic segment."""
    c0 = position_start
    c1 = velocity_start
    c2 = acceleration_start / 2.0
    duration2 = duration * duration
    duration3 = duration2 * duration
    duration4 = duration3 * duration
    duration5 = duration4 * duration

    matrix = np.asarray(
        [
            [duration3, duration4, duration5],
            [
                3.0 * duration2,
                4.0 * duration3,
                5.0 * duration4,
            ],
            [
                6.0 * duration,
                12.0 * duration2,
                20.0 * duration3,
            ],
        ],
        dtype=float,
    )
    right_hand_side = np.asarray(
        [
            position_end
            - (c0 + c1 * duration + c2 * duration2),
            velocity_end - (c1 + 2.0 * c2 * duration),
            acceleration_end - 2.0 * c2,
        ],
        dtype=float,
    )
    c3, c4, c5 = np.linalg.solve(matrix, right_hand_side)
    return np.asarray(
        [c0, c1, c2, c3, c4, c5, 0.0, 0.0],
        dtype=float,
    )


def _circle_phase(laps, total_duration, time_from_start, clockwise):
    direction = -1.0 if clockwise else 1.0
    normalized_time = min(
        1.0,
        max(0.0, time_from_start / total_duration),
    )
    u = normalized_time
    phase_scale = direction * 2.0 * pi * laps
    phase = phase_scale * (10.0 * u**3 - 15.0 * u**4 + 6.0 * u**5)
    phase_rate = (
        phase_scale
        * (30.0 * u**2 - 60.0 * u**3 + 30.0 * u**4)
        / total_duration
    )
    phase_acceleration = (
        phase_scale
        * (60.0 * u - 180.0 * u**2 + 120.0 * u**3)
        / total_duration**2
    )
    return phase, phase_rate, phase_acceleration


def _circle_state(
    radius,
    laps,
    total_duration,
    time_from_start,
    clockwise,
):
    theta, angular_rate, angular_acceleration = _circle_phase(
        laps,
        total_duration,
        time_from_start,
        clockwise,
    )
    position = _circle_offset(radius, theta)
    velocity = (
        -radius * sin(theta) * angular_rate,
        radius * cos(theta) * angular_rate,
        0.0,
    )
    acceleration = (
        (
            -radius * cos(theta) * angular_rate**2
            - radius * sin(theta) * angular_acceleration
        ),
        (
            -radius * sin(theta) * angular_rate**2
            + radius * cos(theta) * angular_acceleration
        ),
        0.0,
    )
    return position, velocity, acceleration


def _build_circle_trajectory(
    radius,
    segments,
    laps,
    segment_duration,
    clockwise,
):
    total_segments = segments * laps
    total_duration = total_segments * segment_duration
    zero_polynomial = np.zeros(8, dtype=float)
    pieces = []

    for segment in range(total_segments):
        start_time = segment * segment_duration
        end_time = (segment + 1) * segment_duration
        p0, v0, a0 = _circle_state(
            radius,
            laps,
            total_duration,
            start_time,
            clockwise,
        )
        p1, v1, a1 = _circle_state(
            radius,
            laps,
            total_duration,
            end_time,
            clockwise,
        )

        poly_x = _quintic_coefficients(
            segment_duration,
            p0[0],
            v0[0],
            a0[0],
            p1[0],
            v1[0],
            a1[0],
        )
        poly_y = _quintic_coefficients(
            segment_duration,
            p0[1],
            v0[1],
            a0[1],
            p1[1],
            v1[1],
            a1[1],
        )
        pieces.append(
            Polynomial4D(
                segment_duration,
                poly_x,
                poly_y,
                zero_polynomial,
                zero_polynomial,
            )
        )

    trajectory = Trajectory()
    trajectory.polynomials = pieces
    trajectory.duration = total_duration
    return trajectory


def _check_in_flight_separations(positions):
    for first, second in combinations(EXPECTED_ROBOTS, 2):
        p1 = positions[first]
        p2 = positions[second]
        separation = hypot(p1[0] - p2[0], p1[1] - p2[1])
        if separation < MIN_IN_FLIGHT_SEPARATION_M:
            raise RuntimeError(
                f"{first} 与 {second} 飞行间距仅 {separation:.3f} m，"
                f"低于 {MIN_IN_FLIGHT_SEPARATION_M:.2f} m"
            )


def _formation_distortion(positions, reference_offsets):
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


def _check_formation_shape(positions, reference_offsets):
    errors = _formation_distortion(positions, reference_offsets)
    name, maximum = max(errors.items(), key=lambda item: item[1])
    if maximum > MAX_FORMATION_DISTORTION_M:
        raise RuntimeError(
            f"编队形变过大：{name} 相对队形误差 {maximum:.3f} m，"
            f"阈值 {MAX_FORMATION_DISTORTION_M:.2f} m"
        )


def _wait_with_circle_checks(
    time_helper,
    mocap,
    crazyflies,
    duration,
    reference_offsets=None,
):
    end = time_helper.time() + duration
    while time_helper.time() < end:
        time_helper.sleep(min(0.05, end - time_helper.time()))
        now = time_helper.time()
        mocap.check_fresh(now)
        _check_statuses(crazyflies, now, require_armed=True)
        _check_in_flight_separations(mocap.positions)
        if reference_offsets is not None:
            _check_formation_shape(mocap.positions, reference_offsets)


def _wait_until_circle_checks(
    time_helper,
    mocap,
    crazyflies,
    end_time,
    reference_offsets,
):
    while time_helper.time() < end_time:
        time_helper.sleep(min(0.05, end_time - time_helper.time()))
        now = time_helper.time()
        mocap.check_fresh(now)
        _check_statuses(crazyflies, now, require_armed=True)
        _check_in_flight_separations(mocap.positions)
        _check_formation_shape(mocap.positions, reference_offsets)


def _check_waypoint(
    positions,
    start_positions,
    start_centroid,
    reference_offsets,
    expected_offset,
):
    expected_centroid = (
        start_centroid[0] + expected_offset[0],
        start_centroid[1] + expected_offset[1],
        start_centroid[2],
    )
    actual_centroid = _centroid(positions)
    centroid_error = hypot(
        actual_centroid[0] - expected_centroid[0],
        actual_centroid[1] - expected_centroid[1],
    )

    formation_errors = _formation_distortion(
        positions,
        reference_offsets,
    )
    maximum_formation_error = max(formation_errors.values())

    vehicle_errors = {}
    height_errors = {}
    for name, position in positions.items():
        expected = (
            start_positions[name][0] + expected_offset[0],
            start_positions[name][1] + expected_offset[1],
            start_positions[name][2],
        )
        vehicle_errors[name] = hypot(
            position[0] - expected[0],
            position[1] - expected[1],
        )
        height_errors[name] = abs(position[2] - expected[2])

    worst_vehicle, maximum_vehicle_error = max(
        vehicle_errors.items(),
        key=lambda item: item[1],
    )
    worst_height, maximum_height_error = max(
        height_errors.items(),
        key=lambda item: item[1],
    )

    if centroid_error > MAX_CENTROID_ERROR_M:
        raise RuntimeError(
            f"编队质心跟踪误差 {centroid_error:.3f} m，"
            f"超过 {MAX_CENTROID_ERROR_M:.2f} m"
        )
    if maximum_formation_error > MAX_FORMATION_DISTORTION_M:
        raise RuntimeError(
            f"最大编队形变 {maximum_formation_error:.3f} m，"
            f"超过 {MAX_FORMATION_DISTORTION_M:.2f} m"
        )
    if maximum_vehicle_error > MAX_VEHICLE_POSITION_ERROR_M:
        raise RuntimeError(
            f"{worst_vehicle} 航点误差 {maximum_vehicle_error:.3f} m，"
            f"超过 {MAX_VEHICLE_POSITION_ERROR_M:.2f} m"
        )
    if maximum_height_error > MAX_HEIGHT_ERROR_M:
        raise RuntimeError(
            f"{worst_height} 高度偏差 {maximum_height_error:.3f} m，"
            f"超过 {MAX_HEIGHT_ERROR_M:.2f} m"
        )

    return (
        actual_centroid,
        centroid_error,
        maximum_formation_error,
        maximum_vehicle_error,
    )


def _parse_args():
    parser = argparse.ArgumentParser(
        description=(
            "三台 Crazyflie 保持固定队形，使队形质心沿小圆轨迹运动。"
        )
    )
    parser.add_argument(
        "--radius",
        type=float,
        default=DEFAULT_RADIUS_M,
        help=f"质心圆半径，单位 m（默认：{DEFAULT_RADIUS_M:.2f}）",
    )
    parser.add_argument(
        "--height",
        type=float,
        default=DEFAULT_HEIGHT_M,
        help=f"飞行高度，单位 m（默认：{DEFAULT_HEIGHT_M:.2f}）",
    )
    parser.add_argument(
        "--segments",
        type=int,
        default=DEFAULT_SEGMENTS,
        help=f"每圈多项式分段数（默认：{DEFAULT_SEGMENTS}）",
    )
    parser.add_argument(
        "--segment-duration",
        type=float,
        default=DEFAULT_SEGMENT_DURATION_S,
        help=(
            "每个圆周航段的时间，单位 s"
            f"（默认：{DEFAULT_SEGMENT_DURATION_S:.2f}）"
        ),
    )
    parser.add_argument(
        "--laps",
        type=int,
        default=DEFAULT_LAPS,
        help=f"绕圆圈数（默认：{DEFAULT_LAPS}）",
    )
    parser.add_argument(
        "--clockwise",
        action="store_true",
        help="顺时针绕圆；默认逆时针",
    )
    args = parser.parse_args()

    if args.radius <= 0.0:
        parser.error("--radius 必须大于 0")
    if args.height <= LAND_HEIGHT_M:
        parser.error(
            f"--height 必须大于降落高度 {LAND_HEIGHT_M:.2f} m"
        )
    if args.segments < 8:
        parser.error("--segments 至少为 8")
    if args.segment_duration <= 0.0:
        parser.error("--segment-duration 必须大于 0")
    if args.laps < 1:
        parser.error("--laps 至少为 1")
    if args.segments * args.laps > MAX_TRAJECTORY_PIECES:
        parser.error(
            "总多项式段数 --segments * --laps 不能超过 "
            f"{MAX_TRAJECTORY_PIECES}"
        )
    return args


def main():
    args = _parse_args()
    trajectory = _build_circle_trajectory(
        args.radius,
        args.segments,
        args.laps,
        args.segment_duration,
        args.clockwise,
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
                f"{name} URI 不符：预期 {expected_uri}，"
                f"实际 {actual_uri}"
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

    direction_name = "顺时针" if args.clockwise else "逆时针"
    total_segments = args.segments * args.laps
    circle_duration = trajectory.duration
    confirmation = input(
        f"确认三机编队周围至少留出直径 {2.0 * args.radius:.2f} m "
        f"的额外运动空间；质心将以半径 {args.radius:.2f} m、"
        f"{direction_name}绕圆 {args.laps} 圈，圆周阶段约 "
        f"{circle_duration:.1f} s；独立 emergency 终端已就绪。"
        "输入 FLY 继续："
    ).strip()
    if confirmation != "FLY":
        print("未输入 FLY，实验取消，未执行 Arm")
        return

    # input() blocks ROS callbacks; refresh all safety data before arming.
    time_helper.sleep(0.5)
    now = time_helper.time()
    mocap.check_fresh(now)
    _check_statuses(crazyflies, now, require_armed=False)
    _check_start_separations(mocap.positions)

    armed = False
    airborne = False
    try:
        print("[2/9] 向三台飞机上传相同的相对圆轨迹")
        for name, crazyflie in crazyflies.items():
            crazyflie.uploadTrajectory(
                TRAJECTORY_ID,
                0,
                trajectory,
            )
            print(f"{name} 轨迹上传完成")

        now = time_helper.time()
        mocap.check_fresh(now)
        _check_statuses(crazyflies, now, require_armed=False)

        print("[3/9] 同步 Arm 三机")
        allcfs.arm(True)
        armed = True
        time_helper.sleep(2.5)
        now = time_helper.time()
        mocap.check_fresh(now)
        _check_statuses(crazyflies, now, require_armed=True)

        print(f"[4/9] 同步起飞至 {args.height:.2f} m")
        allcfs.takeoff(
            targetHeight=args.height,
            duration=TAKEOFF_DURATION_S,
        )
        airborne = True
        _wait_with_circle_checks(
            time_helper,
            mocap,
            crazyflies,
            TAKEOFF_DURATION_S,
        )

        print(f"[5/9] 起点上方稳定悬停 {PRE_CIRCLE_HOVER_S:.1f} s")
        _wait_with_circle_checks(
            time_helper,
            mocap,
            crazyflies,
            PRE_CIRCLE_HOVER_S,
        )

        start_positions = _copy_positions(mocap)
        start_centroid = _centroid(start_positions)
        reference_offsets = _reference_offsets(
            start_positions,
            start_centroid,
        )
        circle_center = (
            start_centroid[0] - args.radius,
            start_centroid[1],
            start_centroid[2],
        )
        print(
            "编队起始质心："
            f"({start_centroid[0]:.3f}, {start_centroid[1]:.3f}, "
            f"{start_centroid[2]:.3f}) m"
        )
        print(
            "圆心："
            f"({circle_center[0]:.3f}, {circle_center[1]:.3f}, "
            f"{circle_center[2]:.3f}) m"
        )

        print(
            f"[6/9] 三机作为固定编队{direction_name}连续绕圆 "
            f"{args.laps} 圈"
        )
        trajectory_start_time = time_helper.time()
        allcfs.startTrajectory(
            TRAJECTORY_ID,
            timescale=1.0,
            reverse=False,
            relative=True,
        )

        for step in range(1, total_segments + 1):
            segment_end_time = (
                trajectory_start_time
                + step * args.segment_duration
            )
            _wait_until_circle_checks(
                time_helper,
                mocap,
                crazyflies,
                segment_end_time,
                reference_offsets,
            )

            theta, _, _ = _circle_phase(
                args.laps,
                trajectory.duration,
                step * args.segment_duration,
                args.clockwise,
            )
            expected_offset = _circle_offset(args.radius, theta)
            (
                actual_centroid,
                centroid_error,
                formation_error,
                vehicle_error,
            ) = _check_waypoint(
                mocap.positions,
                start_positions,
                start_centroid,
                reference_offsets,
                expected_offset,
            )
            angle_degrees = (
                (theta * 180.0 / pi) % 360.0
            )
            print(
                f"圆周航点 {step:02d}/{total_segments:02d}："
                f"角度={angle_degrees:6.1f}°，"
                f"质心=({actual_centroid[0]:.3f}, "
                f"{actual_centroid[1]:.3f}) m，"
                f"质心误差={centroid_error:.3f} m，"
                f"形变={formation_error:.3f} m，"
                f"单机最大误差={vehicle_error:.3f} m"
            )

        print(f"[7/9] 回到圆周起点后悬停 {POST_CIRCLE_HOVER_S:.1f} s")
        _wait_with_circle_checks(
            time_helper,
            mocap,
            crazyflies,
            POST_CIRCLE_HOVER_S,
            reference_offsets=reference_offsets,
        )
        final_metrics = _check_waypoint(
            mocap.positions,
            start_positions,
            start_centroid,
            reference_offsets,
            expected_offset=(0.0, 0.0, 0.0),
        )
        print(
            f"最终质心回归误差：{final_metrics[1]:.3f} m，"
            f"最终编队形变：{final_metrics[2]:.3f} m"
        )

        print("[8/9] 同步降落")
        allcfs.land(
            targetHeight=LAND_HEIGHT_M,
            duration=LAND_DURATION_S,
        )
        _wait_with_circle_checks(
            time_helper,
            mocap,
            crazyflies,
            LAND_DURATION_S + 1.0,
        )
        airborne = False

        print("[9/9] 同步 Disarm")
        allcfs.arm(False)
        armed = False
        time_helper.sleep(1.0)
        print("三机固定编队绕圆实验完成")

    except KeyboardInterrupt:
        print("\n检测到 Ctrl-C，执行三机恢复流程")
        if armed:
            _recover(allcfs, time_helper, airborne)
        raise
    except Exception:
        print("三机绕圆脚本异常，执行恢复流程")
        if armed:
            try:
                _recover(allcfs, time_helper, airborne)
            except Exception as recovery_error:
                print(f"自动恢复失败：{recovery_error}")
        raise


if __name__ == "__main__":
    main()
