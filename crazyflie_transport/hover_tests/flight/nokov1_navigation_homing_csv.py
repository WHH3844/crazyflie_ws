#!/usr/bin/env python3

"""Run a NOKOV-recorded nokov1 navigation and homing experiment.

The flight script only records data. Use plot_navigation_homing_csv.py after
the flight to generate publication figures from the resulting CSV file.
"""

import argparse
import csv
from datetime import datetime
from math import hypot
from pathlib import Path

from crazyflie_interfaces.msg import Status
from crazyflie_py import Crazyswarm
from motion_capture_tracking_interfaces.msg import NamedPoseArray
from rclpy.qos import qos_profile_sensor_data


ROBOT_NAME = "nokov1"
EXPECTED_URI = "radio://0/80/2M/E7E7E7E701"

DEFAULT_DISTANCE_M = 1.50
DEFAULT_HEIGHT_M = 0.30
DEFAULT_MOVE_DURATION_S = 6.0
DEFAULT_SETTLE_DURATION_S = 2.0

TAKEOFF_DURATION_S = 3.0
PRE_NAV_HOVER_DURATION_S = 2.0
LAND_HEIGHT_M = 0.05
LAND_DURATION_S = 3.0

MAX_MOCAP_AGE_S = 0.25
MAX_STATUS_AGE_S = 3.0
TARGET_YAW_RAD = 0.0

CSV_FIELDS = [
    "ros_time_sec",
    "elapsed_sec",
    "stage",
    "stage_time_sec",
    "mocap_x",
    "mocap_y",
    "mocap_z",
    "sp_x",
    "sp_y",
    "sp_z",
    "battery_v",
    "pm_state",
    "supervisor",
]


def _smoothstep_seventh_order(value):
    """Degree-7 interpolation with zero velocity/acceleration/jerk at ends."""
    u = min(1.0, max(0.0, value))
    return (
        35.0 * u**4
        - 84.0 * u**5
        + 70.0 * u**6
        - 20.0 * u**7
    )


class ExperimentCsvRecorder:
    """Record every nokov1 /poses sample together with stage and setpoint."""

    def __init__(self, node, crazyflie, output_path):
        self._node = node
        self._crazyflie = crazyflie
        self.output_path = output_path
        self.output_path.parent.mkdir(parents=True, exist_ok=True)
        if self.output_path.exists():
            raise FileExistsError(
                f"拒绝覆盖已有 CSV 文件：{self.output_path}"
            )

        self._file = self.output_path.open(
            "w",
            encoding="utf-8",
            newline="",
        )
        self._writer = csv.DictWriter(self._file, fieldnames=CSV_FIELDS)
        self._writer.writeheader()
        self._file.flush()

        now = self._now()
        self._experiment_start_time = now
        self._stage = "preflight"
        self._stage_start_time = now
        self._sp_start = None
        self._sp_end = None
        self._sp_duration = 0.0

        self.latest_position = None
        self.last_seen_time = None
        self.sample_count = 0

        self._subscription = node.create_subscription(
            NamedPoseArray,
            "/poses",
            self._poses_callback,
            qos_profile_sensor_data,
        )

    def _now(self):
        return self._node.get_clock().now().nanoseconds / 1e9

    def set_stage(
        self,
        stage,
        setpoint_start=None,
        setpoint_end=None,
        setpoint_duration=0.0,
    ):
        self._stage = stage
        self._stage_start_time = self._now()
        self._sp_start = (
            tuple(float(value) for value in setpoint_start)
            if setpoint_start is not None
            else None
        )
        self._sp_end = (
            tuple(float(value) for value in setpoint_end)
            if setpoint_end is not None
            else self._sp_start
        )
        self._sp_duration = max(0.0, float(setpoint_duration))
        self._file.flush()
        print(f"记录阶段切换为：{stage}")

    def _expected_setpoint(self, now):
        if self._sp_start is None or self._sp_end is None:
            return (None, None, None)

        if self._sp_duration <= 0.0:
            progress = 1.0
        else:
            progress = _smoothstep_seventh_order(
                (now - self._stage_start_time) / self._sp_duration
            )

        return tuple(
            start + progress * (end - start)
            for start, end in zip(self._sp_start, self._sp_end)
        )

    def _poses_callback(self, msg):
        now = self._now()
        for named_pose in msg.poses:
            if named_pose.name != ROBOT_NAME:
                continue

            position = named_pose.pose.position
            self.latest_position = (
                float(position.x),
                float(position.y),
                float(position.z),
            )
            self.last_seen_time = now
            sp_x, sp_y, sp_z = self._expected_setpoint(now)

            status = self._crazyflie.get_status()
            self._writer.writerow(
                {
                    "ros_time_sec": f"{now:.9f}",
                    "elapsed_sec": (
                        f"{now - self._experiment_start_time:.6f}"
                    ),
                    "stage": self._stage,
                    "stage_time_sec": (
                        f"{now - self._stage_start_time:.6f}"
                    ),
                    "mocap_x": f"{self.latest_position[0]:.9f}",
                    "mocap_y": f"{self.latest_position[1]:.9f}",
                    "mocap_z": f"{self.latest_position[2]:.9f}",
                    "sp_x": "" if sp_x is None else f"{sp_x:.9f}",
                    "sp_y": "" if sp_y is None else f"{sp_y:.9f}",
                    "sp_z": "" if sp_z is None else f"{sp_z:.9f}",
                    "battery_v": (
                        ""
                        if not status
                        else f"{status['battery']:.6f}"
                    ),
                    "pm_state": "" if not status else status["pm_state"],
                    "supervisor": (
                        "" if not status else status["supervisor"]
                    ),
                }
            )
            self.sample_count += 1
            if self.sample_count % 50 == 0:
                self._file.flush()
            break

    def check_fresh(self, now):
        if self.last_seen_time is None:
            raise RuntimeError(f"NOKOV /poses 中没有 {ROBOT_NAME}")
        age = now - self.last_seen_time
        if age > MAX_MOCAP_AGE_S:
            raise RuntimeError(
                f"{ROBOT_NAME} NOKOV 位姿超时 {age:.3f}s"
            )

    def close(self):
        if not self._file.closed:
            self._file.flush()
            self._file.close()


def _status_time(status):
    return status["timestamp_sec"] + status["timestamp_nsec"] * 1e-9


def _check_status(crazyflie, now, require_armed):
    status = crazyflie.get_status()
    if not status:
        raise RuntimeError(f"{ROBOT_NAME} 尚未收到 /status")

    age = now - _status_time(status)
    if age > MAX_STATUS_AGE_S:
        raise RuntimeError(f"{ROBOT_NAME} /status 已超时 {age:.2f}s")

    supervisor = status["supervisor"]
    if supervisor & Status.SUPERVISOR_INFO_IS_LOCKED:
        raise RuntimeError(f"{ROBOT_NAME} supervisor 已锁定")
    if supervisor & Status.SUPERVISOR_INFO_IS_TUMBLED:
        raise RuntimeError(f"{ROBOT_NAME} 检测为翻倒状态")

    is_armed = bool(supervisor & Status.SUPERVISOR_INFO_IS_ARMED)
    if require_armed and not is_armed:
        raise RuntimeError(f"{ROBOT_NAME} 未保持 Arm")
    if not require_armed:
        if is_armed:
            raise RuntimeError(f"{ROBOT_NAME} 在起飞前已经 Arm")
        if not supervisor & Status.SUPERVISOR_INFO_CAN_BE_ARMED:
            raise RuntimeError(f"{ROBOT_NAME} 当前不允许 Arm")


def _wait_with_checks(
    time_helper,
    recorder,
    crazyflie,
    duration,
    require_armed=True,
):
    end = time_helper.time() + duration
    while time_helper.time() < end:
        time_helper.sleep(min(0.05, end - time_helper.time()))
        now = time_helper.time()
        recorder.check_fresh(now)
        _check_status(crazyflie, now, require_armed=require_armed)


def _default_output_path():
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    return (
        Path(__file__).resolve().parents[1]
        / "experiment_data"
        / f"nokov1_navigation_homing_{timestamp}.csv"
    )


def _parse_args():
    parser = argparse.ArgumentParser(
        description=(
            "控制 nokov1 沿 world +X 导航后归航，并将 NOKOV 数据写入 CSV。"
        )
    )
    parser.add_argument(
        "--distance",
        type=float,
        default=DEFAULT_DISTANCE_M,
        help=f"导航距离，单位 m（默认：{DEFAULT_DISTANCE_M:.2f}）",
    )
    parser.add_argument(
        "--height",
        type=float,
        default=DEFAULT_HEIGHT_M,
        help=f"起飞高度，单位 m（默认：{DEFAULT_HEIGHT_M:.2f}）",
    )
    parser.add_argument(
        "--move-duration",
        type=float,
        default=DEFAULT_MOVE_DURATION_S,
        help=(
            "单程导航时间，单位 s"
            f"（默认：{DEFAULT_MOVE_DURATION_S:.1f}）"
        ),
    )
    parser.add_argument(
        "--settle-duration",
        type=float,
        default=DEFAULT_SETTLE_DURATION_S,
        help=(
            "目标点和归航点稳定记录时间，单位 s"
            f"（默认：{DEFAULT_SETTLE_DURATION_S:.1f}）"
        ),
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=None,
        help="CSV 输出路径；默认写入 hover_tests/experiment_data 目录",
    )
    args = parser.parse_args()

    if args.distance <= 0.0:
        parser.error("--distance 必须大于 0")
    if args.height <= LAND_HEIGHT_M:
        parser.error(
            f"--height 必须大于降落高度 {LAND_HEIGHT_M:.2f} m"
        )
    if args.move_duration <= 0.0:
        parser.error("--move-duration 必须大于 0")
    if args.settle_duration < 0.0:
        parser.error("--settle-duration 不能小于 0")

    if args.output is None:
        args.output = _default_output_path()
    elif args.output.suffix.lower() != ".csv":
        args.output = args.output.with_suffix(".csv")

    return args


def _recover(crazyflie, time_helper, recorder, armed, airborne):
    recorder.set_stage("recovery")
    try:
        if airborne:
            print("尝试让 nokov1 正常降落")
            crazyflie.land(
                targetHeight=LAND_HEIGHT_M,
                duration=LAND_DURATION_S,
            )
            time_helper.sleep(LAND_DURATION_S + 1.0)
    finally:
        if armed:
            print("发送 nokov1 Disarm")
            crazyflie.arm(False)
            time_helper.sleep(1.0)


def main():
    args = _parse_args()
    swarm = Crazyswarm()
    time_helper = swarm.timeHelper

    crazyflie = swarm.allcfs.crazyfliesByName.get(ROBOT_NAME)
    if crazyflie is None:
        available = sorted(swarm.allcfs.crazyfliesByName)
        raise RuntimeError(
            f"未找到机器人 {ROBOT_NAME!r}，当前可用机器人：{available}"
        )
    if crazyflie.uri != EXPECTED_URI:
        raise RuntimeError(
            f"{ROBOT_NAME} URI 不符：预期 {EXPECTED_URI}，"
            f"实际 {crazyflie.uri}"
        )

    recorder = ExperimentCsvRecorder(
        swarm.allcfs,
        crazyflie,
        args.output.resolve(),
    )
    armed = False
    airborne = False

    try:
        print("[1/9] 等待 nokov1 状态和 NOKOV 位姿")
        time_helper.sleep(3.5)
        now = time_helper.time()
        recorder.check_fresh(now)
        _check_status(crazyflie, now, require_armed=False)

        ground_position = recorder.latest_position
        status = crazyflie.get_status()
        print(
            "起始位置："
            f"({ground_position[0]:.3f}, {ground_position[1]:.3f}, "
            f"{ground_position[2]:.3f}) m"
        )
        print(
            f"电池：{status['battery']:.3f} V，"
            f"pm_state={status['pm_state']}"
        )
        if status["pm_state"] == Status.PM_STATE_LOW_POWER:
            print("警告：当前固件电源状态为 LOW_POWER，程序仅记录而不中止")
        print(f"CSV 将保存到：{recorder.output_path}")

        confirmation = input(
            f"确认 world +X 前方 {args.distance:.2f} m 航路及归航路线"
            f"无障碍，飞行高度 {args.height:.2f} m，独立 emergency "
            "终端已就绪；输入 FLY 继续："
        ).strip()
        if confirmation != "FLY":
            print("未输入 FLY，实验取消，未执行 Arm")
            return

        # input() blocks ROS callbacks; refresh and re-check immediately before
        # arming so a stale pose/status cannot pass on its pre-prompt value.
        time_helper.sleep(0.5)
        now = time_helper.time()
        recorder.check_fresh(now)
        _check_status(crazyflie, now, require_armed=False)

        print(f"[2/9] Arm {ROBOT_NAME}")
        recorder.set_stage(
            "arming",
            setpoint_start=ground_position,
            setpoint_end=ground_position,
        )
        crazyflie.arm(True)
        armed = True
        time_helper.sleep(2.0)
        now = time_helper.time()
        recorder.check_fresh(now)
        _check_status(crazyflie, now, require_armed=True)

        print(f"[3/9] 起飞至 {args.height:.2f} m")
        takeoff_target = (
            ground_position[0],
            ground_position[1],
            args.height,
        )
        recorder.set_stage(
            "takeoff",
            setpoint_start=ground_position,
            setpoint_end=takeoff_target,
            setpoint_duration=TAKEOFF_DURATION_S,
        )
        crazyflie.takeoff(
            targetHeight=args.height,
            duration=TAKEOFF_DURATION_S,
        )
        airborne = True
        _wait_with_checks(
            time_helper,
            recorder,
            crazyflie,
            TAKEOFF_DURATION_S,
        )

        print(
            f"[4/9] 起点上方稳定悬停 {PRE_NAV_HOVER_DURATION_S:.1f} s"
        )
        recorder.set_stage(
            "hover",
            setpoint_start=takeoff_target,
            setpoint_end=takeoff_target,
        )
        _wait_with_checks(
            time_helper,
            recorder,
            crazyflie,
            PRE_NAV_HOVER_DURATION_S,
        )

        home_position = tuple(recorder.latest_position)
        goal_position = (
            home_position[0] + args.distance,
            home_position[1],
            home_position[2],
        )
        print(
            "动捕定义起点："
            f"({home_position[0]:.3f}, {home_position[1]:.3f}, "
            f"{home_position[2]:.3f}) m"
        )
        print(
            "导航目标点："
            f"({goal_position[0]:.3f}, {goal_position[1]:.3f}, "
            f"{goal_position[2]:.3f}) m"
        )

        print(f"[5/9] 沿 world +X 导航 {args.distance:.2f} m")
        recorder.set_stage(
            "navigation",
            setpoint_start=home_position,
            setpoint_end=goal_position,
            setpoint_duration=args.move_duration,
        )
        crazyflie.goTo(
            goal_position,
            yaw=TARGET_YAW_RAD,
            duration=args.move_duration,
            relative=False,
        )
        _wait_with_checks(
            time_helper,
            recorder,
            crazyflie,
            args.move_duration + args.settle_duration,
        )
        nav_end = tuple(recorder.latest_position)
        nav_error = hypot(
            nav_end[0] - goal_position[0],
            nav_end[1] - goal_position[1],
        )
        print(f"导航末端 XY 误差：{nav_error:.3f} m")

        print("[6/9] 返回动捕记录的起点")
        recorder.set_stage(
            "homing",
            setpoint_start=goal_position,
            setpoint_end=home_position,
            setpoint_duration=args.move_duration,
        )
        crazyflie.goTo(
            home_position,
            yaw=TARGET_YAW_RAD,
            duration=args.move_duration,
            relative=False,
        )
        _wait_with_checks(
            time_helper,
            recorder,
            crazyflie,
            args.move_duration + args.settle_duration,
        )
        home_end = tuple(recorder.latest_position)
        home_error = hypot(
            home_end[0] - home_position[0],
            home_end[1] - home_position[1],
        )
        print(f"归航末端 XY 误差：{home_error:.3f} m")

        print("[7/9] 降落")
        landing_target = (
            home_position[0],
            home_position[1],
            LAND_HEIGHT_M,
        )
        recorder.set_stage(
            "landing",
            setpoint_start=home_position,
            setpoint_end=landing_target,
            setpoint_duration=LAND_DURATION_S,
        )
        crazyflie.land(
            targetHeight=LAND_HEIGHT_M,
            duration=LAND_DURATION_S,
        )
        _wait_with_checks(
            time_helper,
            recorder,
            crazyflie,
            LAND_DURATION_S + 1.0,
        )
        airborne = False

        print("[8/9] Disarm")
        crazyflie.arm(False)
        armed = False
        recorder.set_stage(
            "landed",
            setpoint_start=landing_target,
            setpoint_end=landing_target,
        )
        time_helper.sleep(1.0)

        print("[9/9] 实验完成")
        print(f"CSV 样本数：{recorder.sample_count}")
        print(f"CSV 文件：{recorder.output_path}")
        print(f"导航末端 XY 误差：{nav_error:.3f} m")
        print(f"归航末端 XY 误差：{home_error:.3f} m")

    except KeyboardInterrupt:
        print("\n检测到 Ctrl-C，执行恢复流程")
        _recover(
            crazyflie,
            time_helper,
            recorder,
            armed=armed,
            airborne=airborne,
        )
        raise
    except Exception:
        print("单机导航/归航脚本异常，执行恢复流程")
        try:
            _recover(
                crazyflie,
                time_helper,
                recorder,
                armed=armed,
                airborne=airborne,
            )
        except Exception as recovery_error:
            print(f"自动恢复失败：{recovery_error}")
        raise
    finally:
        recorder.close()
        print(f"CSV 已关闭并保存：{recorder.output_path}")


if __name__ == "__main__":
    main()
