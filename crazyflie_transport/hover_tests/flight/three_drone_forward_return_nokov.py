#!/usr/bin/env python3

"""NOKOV 三 Crazyflie 同步前移、返回并降落测试。"""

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


FORWARD_OFFSET_M = [1.00, 0.0, 0.0]
RETURN_OFFSET_M = [-1.00, 0.0, 0.0]
MOVE_DURATION_S = 4.0
SETTLE_DURATION_S = 2.0
MAX_POSITION_ERROR_M = 0.15
MIN_IN_FLIGHT_SEPARATION_M = 0.35
TARGET_YAW_RAD = 0.0


def _copy_positions(mocap):
    return {
        name: tuple(mocap.positions[name])
        for name in EXPECTED_ROBOTS
    }


def _check_planar_targets(mocap, reference, offset, label):
    failed = []
    for name in EXPECTED_ROBOTS:
        expected_x = reference[name][0] + offset[0]
        expected_y = reference[name][1] + offset[1]
        actual = mocap.positions[name]
        error = hypot(actual[0] - expected_x, actual[1] - expected_y)
        print(
            f"{name} {label}：实际=({actual[0]:.3f}, {actual[1]:.3f}) m，"
            f"目标=({expected_x:.3f}, {expected_y:.3f}) m，"
            f"误差={error:.3f} m"
        )
        if error > MAX_POSITION_ERROR_M:
            failed.append(f"{name}={error:.3f}m")

    if failed:
        raise RuntimeError(
            f"{label}位置误差超过 {MAX_POSITION_ERROR_M:.2f} m："
            + ", ".join(failed)
        )


def _check_in_flight_separations(mocap):
    for first, second in combinations(EXPECTED_ROBOTS, 2):
        p1 = mocap.positions[first]
        p2 = mocap.positions[second]
        separation = hypot(p1[0] - p2[0], p1[1] - p2[1])
        if separation < MIN_IN_FLIGHT_SEPARATION_M:
            raise RuntimeError(
                f"{first} 与 {second} 飞行间距仅 {separation:.3f} m，"
                f"低于 {MIN_IN_FLIGHT_SEPARATION_M:.2f} m"
            )


def _wait_with_motion_checks(
    time_helper,
    mocap,
    crazyflies,
    duration,
):
    end = time_helper.time() + duration
    while time_helper.time() < end:
        time_helper.sleep(min(0.10, end - time_helper.time()))
        now = time_helper.time()
        mocap.check_fresh(now)
        _check_statuses(crazyflies, now, require_armed=True)
        _check_in_flight_separations(mocap)


def main() -> None:
    swarm = Crazyswarm()
    time_helper = swarm.timeHelper
    allcfs = swarm.allcfs

    available = set(allcfs.crazyfliesByName)
    expected = set(EXPECTED_ROBOTS)
    if available != expected:
        raise RuntimeError(
            f"机器人集合不符：预期 {sorted(expected)}，"
            f"当前 {sorted(available)}"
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
    print("[1/8] 等待三机状态和 NOKOV 位姿")
    time_helper.sleep(3.5)

    now = time_helper.time()
    mocap.check_fresh(now)
    _check_statuses(crazyflies, now, require_armed=False)

    for name in EXPECTED_ROBOTS:
        position = mocap.positions[name]
        print(
            f"{name} 位置：({position[0]:.3f}, {position[1]:.3f}, "
            f"{position[2]:.3f}) m，"
            f"battery={crazyflies[name].get_status()['battery']:.3f} V"
        )
    _check_start_separations(mocap.positions)

    confirmation = input(
        "确认 world +X 前方 1.00 m 航路及返回航路无障碍，"
        "三机和独立 emergency 终端均已检查；输入 FLY 继续："
    ).strip()
    if confirmation != "FLY":
        print("未输入 FLY，测试取消，未执行 Arm")
        return

    armed = False
    airborne = False
    try:
        print("[2/8] 同步 Arm nokov1、nokov2 与 nokov3")
        allcfs.arm(True)
        armed = True
        time_helper.sleep(2.5)

        now = time_helper.time()
        mocap.check_fresh(now)
        _check_statuses(crazyflies, now, require_armed=True)

        print(f"[3/8] 同步起飞至 {TAKEOFF_HEIGHT_M:.2f} m")
        allcfs.takeoff(
            targetHeight=TAKEOFF_HEIGHT_M,
            duration=TAKEOFF_DURATION_S,
        )
        airborne = True
        _wait_with_motion_checks(
            time_helper,
            mocap,
            crazyflies,
            TAKEOFF_DURATION_S + SETTLE_DURATION_S,
        )
        hover_reference = _copy_positions(mocap)

        print(
            f"[4/8] 沿 world +X 同步前移 "
            f"{FORWARD_OFFSET_M[0]:.2f} m"
        )
        allcfs.goTo(
            FORWARD_OFFSET_M,
            yaw=TARGET_YAW_RAD,
            duration=MOVE_DURATION_S,
        )
        _wait_with_motion_checks(
            time_helper,
            mocap,
            crazyflies,
            MOVE_DURATION_S,
        )

        print(f"[5/8] 前方位置悬停 {SETTLE_DURATION_S:.1f} s")
        _wait_with_motion_checks(
            time_helper,
            mocap,
            crazyflies,
            SETTLE_DURATION_S,
        )
        _check_planar_targets(
            mocap,
            hover_reference,
            FORWARD_OFFSET_M,
            "前移后",
        )

        print("[6/8] 沿 world -X 同步返回原位")
        allcfs.goTo(
            RETURN_OFFSET_M,
            yaw=TARGET_YAW_RAD,
            duration=MOVE_DURATION_S,
        )
        _wait_with_motion_checks(
            time_helper,
            mocap,
            crazyflies,
            MOVE_DURATION_S + SETTLE_DURATION_S,
        )
        _check_planar_targets(
            mocap,
            hover_reference,
            [0.0, 0.0, 0.0],
            "返回后",
        )

        print("[7/8] 同步降落")
        allcfs.land(
            targetHeight=LAND_HEIGHT_M,
            duration=LAND_DURATION_S,
        )
        _wait_with_motion_checks(
            time_helper,
            mocap,
            crazyflies,
            LAND_DURATION_S + 1.0,
        )
        airborne = False

        print("[8/8] 同步 Disarm")
        allcfs.arm(False)
        armed = False
        time_helper.sleep(1.0)

        print("NOKOV 三机前移、返回和降落测试完成")

    except KeyboardInterrupt:
        print("\n检测到 Ctrl-C，执行三机恢复流程")
        if armed:
            _recover(allcfs, time_helper, airborne)
        raise

    except Exception:
        print("三机移动脚本异常，执行恢复流程")
        if armed:
            try:
                _recover(allcfs, time_helper, airborne)
            except Exception as recovery_error:
                print(f"自动恢复失败：{recovery_error}")
        raise


if __name__ == "__main__":
    main()
