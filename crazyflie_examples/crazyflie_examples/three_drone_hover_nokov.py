#!/usr/bin/env python3

"""NOKOV 三 Crazyflie 低高度同步悬停测试。"""

from itertools import combinations
from math import hypot

from crazyflie_interfaces.msg import Status
from crazyflie_py import Crazyswarm
from motion_capture_tracking_interfaces.msg import NamedPoseArray
from rclpy.qos import qos_profile_sensor_data


EXPECTED_ROBOTS = {
    "nokov1": "radio://0/80/2M/E7E7E7E701",
    "nokov2": "radio://0/80/2M/E7E7E7E703",
    "nokov3": "radio://0/80/2M/E7E7E7E702",
}

TAKEOFF_HEIGHT_M = 0.30
TAKEOFF_DURATION_S = 3.0
HOVER_DURATION_S = 5.0
LAND_HEIGHT_M = 0.05
LAND_DURATION_S = 3.0

MIN_START_SEPARATION_M = 0.50
MAX_MOCAP_AGE_S = 0.25
MAX_STATUS_AGE_S = 3.0


class MocapMonitor:
    """记录目标刚体最近一次 NOKOV 位姿及接收时间。"""

    def __init__(self, node, robot_names):
        self._node = node
        self._robot_names = set(robot_names)
        self.positions = {}
        self.last_seen = {}
        self._subscription = node.create_subscription(
            NamedPoseArray,
            "/poses",
            self._poses_callback,
            qos_profile_sensor_data,
        )

    def _poses_callback(self, msg):
        now = self._node.get_clock().now().nanoseconds / 1e9
        for named_pose in msg.poses:
            if named_pose.name not in self._robot_names:
                continue

            position = named_pose.pose.position
            self.positions[named_pose.name] = (
                float(position.x),
                float(position.y),
                float(position.z),
            )
            self.last_seen[named_pose.name] = now

    def check_fresh(self, now):
        missing = self._robot_names.difference(self.last_seen)
        if missing:
            raise RuntimeError(
                f"NOKOV /poses 中缺少刚体：{sorted(missing)}"
            )

        stale = {
            name: now - self.last_seen[name]
            for name in self._robot_names
            if now - self.last_seen[name] > MAX_MOCAP_AGE_S
        }
        if stale:
            details = ", ".join(
                f"{name}={age:.3f}s" for name, age in sorted(stale.items())
            )
            raise RuntimeError(f"NOKOV 位姿超时：{details}")


def _status_time(status):
    return status["timestamp_sec"] + status["timestamp_nsec"] * 1e-9


def _check_statuses(crazyflies, now, require_armed):
    for name, cf in crazyflies.items():
        status = cf.get_status()
        if not status:
            raise RuntimeError(f"{name} 尚未收到 /status")

        age = now - _status_time(status)
        if age > MAX_STATUS_AGE_S:
            raise RuntimeError(f"{name} /status 已超时 {age:.2f}s")

        supervisor = status["supervisor"]
        if supervisor & Status.SUPERVISOR_INFO_IS_LOCKED:
            raise RuntimeError(f"{name} supervisor 已锁定")
        if supervisor & Status.SUPERVISOR_INFO_IS_TUMBLED:
            raise RuntimeError(f"{name} 检测为翻倒状态")

        is_armed = bool(supervisor & Status.SUPERVISOR_INFO_IS_ARMED)
        if require_armed and not is_armed:
            raise RuntimeError(f"{name} 未成功 Arm")
        if not require_armed:
            if is_armed:
                raise RuntimeError(f"{name} 在起飞前已经 Arm")
            if not supervisor & Status.SUPERVISOR_INFO_CAN_BE_ARMED:
                raise RuntimeError(f"{name} 当前不允许 Arm")

        if status["pm_state"] == Status.PM_STATE_LOW_POWER:
            raise RuntimeError(f"{name} 电源状态为 LOW_POWER")


def _wait_with_checks(time_helper, mocap, crazyflies, duration):
    end = time_helper.time() + duration
    while time_helper.time() < end:
        time_helper.sleep(min(0.10, end - time_helper.time()))
        now = time_helper.time()
        mocap.check_fresh(now)
        _check_statuses(crazyflies, now, require_armed=True)


def _recover(allcfs, time_helper, airborne):
    try:
        if airborne:
            print("尝试让三台飞机正常降落")
            allcfs.land(
                targetHeight=LAND_HEIGHT_M,
                duration=LAND_DURATION_S,
            )
            time_helper.sleep(LAND_DURATION_S + 1.0)
    finally:
        print("发送三机 Disarm")
        allcfs.arm(False)
        time_helper.sleep(1.0)


def _check_start_separations(positions):
    for first, second in combinations(EXPECTED_ROBOTS, 2):
        p1 = positions[first]
        p2 = positions[second]
        separation = hypot(p1[0] - p2[0], p1[1] - p2[1])
        print(f"{first}-{second} 水平间距：{separation:.3f} m")
        if separation < MIN_START_SEPARATION_M:
            raise RuntimeError(
                f"{first} 与 {second} 间距不足：至少需要 "
                f"{MIN_START_SEPARATION_M:.2f} m"
            )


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
    print("[1/6] 等待三机状态和 NOKOV 位姿")
    time_helper.sleep(3.5)

    now = time_helper.time()
    mocap.check_fresh(now)
    _check_statuses(crazyflies, now, require_armed=False)

    for name in EXPECTED_ROBOTS:
        position = mocap.positions[name]
        print(
            f"{name} 位置：({position[0]:.3f}, {position[1]:.3f}, "
            f"{position[2]:.3f}) m"
        )
    _check_start_separations(mocap.positions)

    for name, cf in crazyflies.items():
        print(
            f"{name}: URI={cf.uri}, "
            f"battery={cf.get_status()['battery']:.3f} V"
        )

    confirmation = input(
        "确认三机桨叶、刚体名称、起飞区域和独立 emergency 终端均已检查；"
        "输入 FLY 继续："
    ).strip()
    if confirmation != "FLY":
        print("未输入 FLY，测试取消，未执行 Arm")
        return

    armed = False
    airborne = False
    try:
        print("[2/6] 同步 Arm nokov1、nokov2 与 nokov3")
        allcfs.arm(True)
        armed = True
        time_helper.sleep(2.5)

        now = time_helper.time()
        mocap.check_fresh(now)
        _check_statuses(crazyflies, now, require_armed=True)

        print(f"[3/6] 同步起飞至 {TAKEOFF_HEIGHT_M:.2f} m")
        allcfs.takeoff(
            targetHeight=TAKEOFF_HEIGHT_M,
            duration=TAKEOFF_DURATION_S,
        )
        airborne = True
        _wait_with_checks(
            time_helper,
            mocap,
            crazyflies,
            TAKEOFF_DURATION_S,
        )

        print(f"[4/6] 三机悬停 {HOVER_DURATION_S:.1f} s")
        _wait_with_checks(
            time_helper,
            mocap,
            crazyflies,
            HOVER_DURATION_S,
        )

        print("[5/6] 同步降落")
        allcfs.land(
            targetHeight=LAND_HEIGHT_M,
            duration=LAND_DURATION_S,
        )
        _wait_with_checks(
            time_helper,
            mocap,
            crazyflies,
            LAND_DURATION_S + 1.0,
        )
        airborne = False

        print("[6/6] 同步 Disarm")
        allcfs.arm(False)
        armed = False
        time_helper.sleep(1.0)

        print("NOKOV 三机低高度悬停测试完成")

    except KeyboardInterrupt:
        print("\n检测到 Ctrl-C，执行三机恢复流程")
        if armed:
            _recover(allcfs, time_helper, airborne)
        raise

    except Exception:
        print("三机脚本异常，执行恢复流程")
        if armed:
            try:
                _recover(allcfs, time_helper, airborne)
            except Exception as recovery_error:
                print(f"自动恢复失败：{recovery_error}")
        raise


if __name__ == "__main__":
    main()
