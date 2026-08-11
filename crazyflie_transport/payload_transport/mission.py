"""One-terminal mission: self-check, one FLY prompt, payload-PD transport."""

from __future__ import annotations

import copy
import json
import queue
import threading
import time
from math import degrees
from pathlib import Path
from typing import Optional

import numpy as np
import yaml
from crazyflie_interfaces.msg import Status
from crazyflie_interfaces.srv import Land, NotifySetpointsStop
from crazyflie_py import Crazyswarm
from rclpy.duration import Duration

from .controller import PayloadPDController, support_directions_from_positions
from .math3d import quaternion_to_rotation_matrix, tilt_angle_from_normal
from .mocap import NokovPoseMonitor
from .recording import FlightRecorder, next_run_directory
from .safety import (
    WarningThrottle,
    check_statuses,
    formation_offsets,
    maximum_formation_error,
    pairwise_horizontal_distances,
    payload_swing_metrics,
    status_timestamp,
)
from .trajectory import Smoothstep7Trajectory, TrajectorySample


class PayloadTransportMission:
    def __init__(
        self,
        config_path: Path,
        experiment_id: Optional[str] = None,
        trial_id: Optional[str] = None,
        output_root: Optional[Path] = None,
        height: Optional[float] = None,
        distance: Optional[float] = None,
        transport_duration: Optional[float] = None,
    ) -> None:
        self.config_path = Path(config_path).expanduser().resolve()
        with self.config_path.open("r", encoding="utf-8") as stream:
            loaded = yaml.safe_load(stream)
        if not isinstance(loaded, dict):
            raise ValueError(f"无效 YAML：{self.config_path}")
        self.config = copy.deepcopy(loaded)
        mission = self.config["mission"]
        if height is not None:
            mission["flight_height_m"] = float(height)
        if distance is not None:
            mission["distance_m"] = float(distance)
        if transport_duration is not None:
            mission["transport_duration_s"] = float(transport_duration)
        self._validate_config()
        self.experiment_id = experiment_id
        self.trial_id = trial_id
        if output_root is None:
            configured_root = Path(self.config["recording"]["output_root"])
            if not configured_root.is_absolute():
                configured_root = self.config_path.parents[1] / configured_root
            self.output_root = configured_root
        else:
            self.output_root = Path(output_root)
        self.robot_names = tuple(self.config["robots"])
        self.payload_name = str(mission["payload_name"])
        self.required_bodies = self.robot_names + (self.payload_name,)
        self.warning = WarningThrottle()
        self.recorder = None
        self.monitor = None
        self.swarm = None
        self.time_helper = None
        self.allcfs = None
        self.crazyflies = None
        self.armed = False
        self.airborne = False
        self.streaming = False
        self.completed = False
        self._large_tilt_since = None
        self._large_swing_since = None
        self._payload_centroid_reference_xy = None
        self._last_status_log = -1.0e9
        self._ground_uav_z: dict[str, float] = {}
        self._payload_ground_z: Optional[float] = None
        self._recorder_health_warning_shown = False
        self._notify_all_client = None
        self._last_commanded_positions = None
        self._last_commanded_yaws = None

    def run(self) -> Path:
        self.swarm = Crazyswarm()
        self.time_helper = self.swarm.timeHelper
        self.allcfs = self.swarm.allcfs
        self._resolve_crazyflies()
        self._notify_all_client = self.allcfs.create_client(
            NotifySetpointsStop, "all/notify_setpoints_stop"
        )
        if not self._notify_all_client.wait_for_service(timeout_sec=2.0):
            raise RuntimeError("all/notify_setpoints_stop 服务不可用")
        output_dir, experiment_id, trial_id = next_run_directory(
            self.output_root, self.experiment_id, self.trial_id
        )
        self.experiment_id = experiment_id
        self.trial_id = trial_id
        self.recorder = FlightRecorder(
            self.allcfs,
            output_dir,
            experiment_id,
            trial_id,
            self.robot_names,
            self.payload_name,
            self.config_path,
            self.config,
            queue_capacity=int(self.config["recording"]["queue_capacity"]),
        )
        self.monitor = NokovPoseMonitor(
            self.allcfs,
            self.required_bodies,
            topic=str(self.config["mission"]["poses_topic"]),
            estimator_config=self.config["estimator"],
            frame_callback=self.recorder.record_frame,
        )
        try:
            self._execute()
        except KeyboardInterrupt:
            self.recorder.event("OPERATOR_INTERRUPT")
            print("\n检测到 Ctrl-C，执行流式控制交接和慢速恢复")
            self._recover()
            raise
        except Exception as error:
            self.recorder.event("MISSION_EXCEPTION", {"error": repr(error)})
            print(f"任务异常：{error}")
            self._recover()
            raise
        finally:
            if not self.completed and self.recorder.phase != "CANCELLED":
                self.recorder.set_phase("ABORTED")
            self.recorder.close()
        return output_dir

    def _execute(self) -> None:
        cfg = self.config["mission"]
        safety = self.config["safety"]
        self.recorder.set_phase("PRE_TAKEOFF")
        print("[1/9] 自动检查三机、payload、NOKOV、状态和起始队形")
        self.time_helper.sleep(float(cfg["preflight_wait_s"]))
        now = self.time_helper.time()
        self.monitor.require_fresh(float(safety["preflight_mocap_max_age_s"]), now)
        statuses, warnings = check_statuses(
            self.crazyflies,
            now,
            float(safety["status_max_age_s"]),
            require_armed=False,
        )
        onboard_controllers = self._ensure_pid_controllers()
        now = self.time_helper.time()
        positions = self._uav_positions()
        self._validate_start_geometry(positions, print_pairs=True)
        payload_up_body, attitude_samples = self.monitor.captured_payload_up_body(
            self.payload_name, float(cfg["ground_attitude_capture_s"]), now
        )
        print(f"  PASS  四个刚体位姿有效；payload 地面姿态自动采集 {attitude_samples} 帧")
        for name in self.robot_names:
            sample = self.monitor.latest[name]
            status = statuses[name]
            self.recorder.record_status(name, status)
            controller_note = f"controller=PID({onboard_controllers[name]})"
            print(
                f"  PASS  {name}: URI={self.crazyflies[name].uri}, "
                f"位置=({sample.position_m[0]:.3f}, {sample.position_m[1]:.3f}, "
                f"{sample.position_m[2]:.3f}) m, battery={float(status['battery']):.3f} V, "
                f"pm_state={int(status['pm_state'])}, {controller_note}"
            )
        payload = self.monitor.latest[self.payload_name]
        self._ground_uav_z = {
            name: float(positions[name][2]) for name in self.robot_names
        }
        self._payload_ground_z = float(payload.position_m[2])
        print(
            f"  PASS  {self.payload_name}: 位置=({payload.position_m[0]:.3f}, "
            f"{payload.position_m[1]:.3f}, {payload.position_m[2]:.3f}) m，四元数有效"
        )
        for message in warnings:
            self.warning.show("preflight_power", message)
        print("  INFO  电池采用记录/告警策略，不设置 3.x V 固定硬中止阈值")
        print(f"  DATA  本次记录目录：{self.recorder.output_dir}")

        axis = np.asarray(cfg["transport_axis_world"], dtype=float)
        direction = axis * float(cfg["distance_m"])
        prompt = (
            "自动检查已通过。确认 payload 当前平放在水平面上，三根绳和负载连接可靠，"
            "航路/降落区无人无障碍，独立 emergency 终端已就绪；\n"
            f"计划：升至 {float(cfg['flight_height_m']):.2f} m，位移="
            f"({direction[0]:.2f}, {direction[1]:.2f}, {direction[2]:.2f}) m，"
            f"运输 {float(cfg['transport_duration_s']):.1f} s。输入 FLY 继续："
        )
        if not self._operator_confirmation(prompt):
            self.recorder.set_phase("CANCELLED")
            self.recorder.event("OPERATOR_CANCELLED")
            print("未输入 FLY，任务取消，未执行 Arm")
            return
        self.recorder.event("OPERATOR_CONFIRMED")
        self.time_helper.sleep(0.5)
        now = self.time_helper.time()
        self.monitor.require_fresh(float(safety["preflight_mocap_max_age_s"]), now)
        check_statuses(
            self.crazyflies,
            now,
            float(safety["status_max_age_s"]),
            require_armed=False,
        )
        positions = self._uav_positions()
        minimum_separation, side_spread = self._validate_start_geometry(positions)
        payload_up_body, attitude_samples = self.monitor.captured_payload_up_body(
            self.payload_name, float(cfg["ground_attitude_capture_s"]), now
        )
        self._ground_uav_z = {
            name: float(positions[name][2]) for name in self.robot_names
        }
        self._payload_ground_z = float(
            self.monitor.latest[self.payload_name].position_m[2]
        )
        print(
            f"  PASS  FLY 后复查最小机距 {minimum_separation:.3f} m，"
            f"三边极差 {side_spread:.3f} m"
        )
        print(f"  PASS  FLY 后刷新 payload 地面姿态 {attitude_samples} 帧")

        print("[2/9] 同步 Arm 三机")
        self.allcfs.arm(True)
        self.armed = True
        self.time_helper.sleep(2.5)
        self._basic_flight_checks(require_armed=True)

        self.recorder.set_phase("TAKEOFF")
        pretension_height = float(cfg["pretension_height_m"])
        pretension_duration = float(cfg["pretension_duration_s"])
        pretension_hold = float(cfg["pretension_hold_s"])
        loaded_lift_duration = float(cfg["loaded_lift_duration_s"])
        loaded_lift = float(cfg["flight_height_m"]) - pretension_height
        print(
            f"[3/9] 两段起飞：{pretension_duration:.1f} s 到 "
            f"{pretension_height:.2f} m，保持 {pretension_hold:.1f} s，"
            f"再用 {loaded_lift_duration:.1f} s 缓慢提载到 "
            f"{float(cfg['flight_height_m']):.2f} m"
        )
        # Mark this before the asynchronous command: a partial service failure
        # must recover as potentially airborne rather than blindly disarming.
        self.airborne = True
        self.allcfs.takeoff(
            targetHeight=pretension_height,
            duration=pretension_duration,
        )
        self._wait_with_basic_checks(pretension_duration)
        self.recorder.event(
            "PRETENSION_HEIGHT_REACHED",
            {"height_m": pretension_height, "hold_s": pretension_hold},
        )
        self._wait_with_basic_checks(pretension_hold)
        self.allcfs.goTo(
            goal=np.asarray([0.0, 0.0, loaded_lift]),
            yaw=0.0,
            duration=loaded_lift_duration,
        )
        self._wait_with_basic_checks(loaded_lift_duration)

        self.recorder.set_phase("PRE_HOVER")
        print(
            f"[4/9] 起飞后等待 {float(cfg['hover_before_transport_s']):.1f} s，"
            "再用滚动窗口确认 payload 已停止大幅摆动"
        )
        self._wait_with_basic_checks(float(cfg["hover_before_transport_s"]))
        self._wait_for_payload_swing_settle(payload_up_body)
        capture_window = float(cfg["hover_reference_capture_s"])
        means = {
            name: self.monitor.mean_pose(name, capture_window)
            for name in self.required_bodies
        }
        self._validate_takeoff_and_payload_lift(means)
        start_uav_positions = np.asarray(
            [means[name].position_m for name in self.robot_names]
        )
        hover_minimum_separation, hover_side_spread = self._validate_start_geometry(
            {
                name: start_uav_positions[index]
                for index, name in enumerate(self.robot_names)
            }
        )
        print(
            f"  PASS  悬空队形最小边 {hover_minimum_separation:.3f} m，"
            f"三边极差 {hover_side_spread:.3f} m"
        )
        start_payload_position = means[self.payload_name].position_m
        # The current C++ position packet expects yaw in degrees while the
        # Python wrapper documents radians.  Zero is unit-independent and is
        # also the yaw used by the existing transport baseline.
        uav_yaws = np.zeros(3)
        support_directions = support_directions_from_positions(start_uav_positions)
        reference_offsets = formation_offsets(
            {
                name: start_uav_positions[index]
                for index, name in enumerate(self.robot_names)
            }
        )
        self._payload_centroid_reference_xy = (
            start_payload_position[:2] - np.mean(start_uav_positions[:, :2], axis=0)
        )
        self.recorder.event(
            "HOVER_REFERENCE_CAPTURED",
            {
                "window_s": capture_window,
                "payload_start_m": start_payload_position.tolist(),
                "uav_start_m": start_uav_positions.tolist(),
                "payload_up_body": payload_up_body.tolist(),
                "support_directions_xy": support_directions.tolist(),
            },
        )
        print(
            "  payload 运输起点："
            f"({start_payload_position[0]:.3f}, {start_payload_position[1]:.3f}, "
            f"{start_payload_position[2]:.3f}) m"
        )

        controller = PayloadPDController(
            support_directions,
            payload_up_body,
            **self.config["controller"],
        )
        displacement = axis * float(cfg["distance_m"])
        trajectory = Smoothstep7Trajectory(
            start_payload_position,
            displacement,
            float(cfg["transport_duration_s"]),
        )
        self._stream_start_time = self.time_helper.time()
        self.streaming = True

        initial_sample = trajectory.sample(0.0)
        self.recorder.set_phase("CONTROL_SETTLE")
        print(
            f"[5/9] 原地渐入 payload-PD 并稳定 "
            f"{float(cfg['closed_loop_settle_s']):.1f} s"
        )
        self._run_stream_segment(
            duration_s=float(cfg["closed_loop_settle_s"]),
            reference=lambda _elapsed: initial_sample,
            start_uav_positions=start_uav_positions,
            controller=controller,
            uav_yaws=uav_yaws,
            reference_offsets=reference_offsets,
        )
        self._require_payload_swing_settled(
            payload_up_body,
            label="payload-PD 渐入后",
        )

        self.recorder.set_phase("FORWARD_MOTION")
        print(
            f"[6/9] 启动 {float(cfg['control_rate_hz']):.0f} Hz payload-PD 闭环运输"
        )
        self._run_stream_segment(
            duration_s=float(cfg["transport_duration_s"]),
            reference=lambda elapsed: trajectory.sample(elapsed),
            start_uav_positions=start_uav_positions,
            controller=controller,
            uav_yaws=uav_yaws,
            reference_offsets=reference_offsets,
        )

        final_sample = trajectory.sample(trajectory.duration_s)
        self.recorder.set_phase("GOAL_HOVER")
        print(
            f"[7/9] 终点继续闭环稳定 {float(cfg['hover_at_goal_s']):.1f} s"
        )
        self._run_stream_segment(
            duration_s=float(cfg["hover_at_goal_s"]),
            reference=lambda _elapsed: final_sample,
            start_uav_positions=start_uav_positions,
            controller=controller,
            uav_yaws=uav_yaws,
            reference_offsets=reference_offsets,
        )

        self.recorder.set_phase("LOW_LEVEL_LAND")
        print(
            "[8/9] 保持 20 Hz 低层控制，关闭 payload 反馈并固定 XY，"
            "七次平滑下降"
        )
        self._run_low_level_landing(uav_yaws)
        self.airborne = False

        print("[9/9] 同步 Disarm")
        self._disarm_on_ground()
        try:
            self._stop_streaming()
        except Exception as error:
            # Priority cleanup is useful for the next run, but after confirmed
            # disarm it is not a reason to leave the experiment unsafe/incomplete.
            self.streaming = False
            self.warning.show(
                "ground_notify",
                f"地面清理低层优先级失败：{error}；下次起飞前请重启/检查 Crazyflie",
            )
            self.recorder.event(
                "GROUND_STREAM_PRIORITY_CLEANUP_FAILED", {"error": repr(error)}
            )
        self.recorder.set_phase("FINISHED")
        self.recorder.event("TRIAL_FINISHED")
        self.completed = True
        print(f"payload-PD 吊载运输完成，数据目录：{self.recorder.output_dir}")

    def _run_stream_segment(
        self,
        duration_s,
        reference,
        start_uav_positions,
        controller,
        uav_yaws,
        reference_offsets,
    ) -> None:
        cfg = self.config["mission"]
        rate_hz = float(cfg["control_rate_hz"])
        period = 1.0 / rate_hz
        segment_start = self.time_helper.time()
        previous_time = segment_start
        next_tick = segment_start
        next_print = segment_start
        while True:
            now = self.time_helper.time()
            elapsed = now - segment_start
            if now < next_tick:
                self.time_helper.sleep(min(next_tick - now, period))
                continue
            raw_dt = now - previous_time
            abort_dt = float(cfg["control_loop_abort_dt_s"])
            warning_dt = float(cfg["control_loop_warning_dt_s"])
            if raw_dt > abort_dt:
                raise RuntimeError(
                    f"控制循环停顿 {raw_dt:.3f}s，超过 {abort_dt:.2f}s；"
                    "停止推进轨迹并转入降落"
                )
            if raw_dt > warning_dt:
                self.warning.show(
                    "control_loop_slip",
                    f"控制循环周期 {raw_dt:.3f}s（正常 {period:.3f}s）",
                )
            if elapsed >= float(duration_s):
                break
            self._basic_flight_checks(require_armed=True)
            estimate = self.monitor.estimates[self.payload_name]
            sample = reference(elapsed)
            nominal_uav_positions = start_uav_positions + sample.displacement_m[None, :]
            dt = max(0.001, raw_dt)
            activation_elapsed = now - self._stream_start_time
            ramp = float(cfg["controller_activation_ramp_s"])
            activation_scale = 1.0 if ramp <= 0.0 else min(1.0, activation_elapsed / ramp)
            output = controller.compute(
                nominal_uav_positions,
                sample.position_m,
                sample.velocity_mps,
                estimate.position_m,
                estimate.rotation_body_to_world,
                estimate.linear_velocity_world_mps,
                estimate.angular_velocity_world_rad_s,
                dt,
                activation_scale,
            )
            for index, name in enumerate(self.robot_names):
                self.crazyflies[name].cmdPosition(
                    output.target_positions_m[index], yaw=float(uav_yaws[index])
                )
            self._last_commanded_positions = output.target_positions_m.copy()
            self._last_commanded_yaws = np.asarray(uav_yaws, dtype=float).copy()
            minimum_distance, formation_error = self._closed_loop_warnings(
                output, sample, reference_offsets, now
            )
            self._record_control(
                elapsed,
                dt,
                sample,
                output,
                uav_yaws,
            )
            if now >= next_print:
                error_norm = float(np.linalg.norm(output.payload_position_error_m))
                print(
                    f"  t={elapsed:5.1f}/{float(duration_s):.1f}s，"
                    f"progress={sample.progress:5.1%}，payload误差={error_norm:.3f} m，"
                    f"倾角={degrees(output.tilt_angle_rad):.1f}°，"
                    f"差动Z最大={np.max(np.abs(output.differential_height_m)):.3f} m，"
                    f"最小机距={minimum_distance:.3f} m，编队误差={formation_error:.3f} m"
                )
                next_print += 1.0
            previous_time = now
            next_tick += period
            if next_tick < now - period:
                next_tick = now + period

    def _check_control_loop_period(self, raw_dt: float, expected_period: float) -> None:
        cfg = self.config["mission"]
        abort_dt = float(cfg["control_loop_abort_dt_s"])
        warning_dt = float(cfg["control_loop_warning_dt_s"])
        if raw_dt > abort_dt:
            raise RuntimeError(
                f"控制循环停顿 {raw_dt:.3f}s，超过 {abort_dt:.2f}s；停止推进轨迹"
            )
        if raw_dt > warning_dt:
            self.warning.show(
                "control_loop_slip",
                f"控制循环周期 {raw_dt:.3f}s（正常 {expected_period:.3f}s）",
            )

    def _closed_loop_warnings(self, output, sample, reference_offsets, now):
        safety = self.config["safety"]
        positions = self._uav_positions()
        distances = pairwise_horizontal_distances(positions)
        minimum_pair, minimum_distance = min(distances.items(), key=lambda item: item[1])
        if minimum_distance < float(safety["minimum_flight_separation_abort_m"]):
            raise RuntimeError(
                f"{minimum_pair[0]} 与 {minimum_pair[1]} 机距仅 {minimum_distance:.3f} m"
            )
        if minimum_distance < float(safety["minimum_flight_separation_warning_m"]):
            self.warning.show(
                "separation",
                f"{minimum_pair[0]}-{minimum_pair[1]} 机距 {minimum_distance:.3f} m",
            )
        formation_error = maximum_formation_error(positions, reference_offsets)
        if formation_error > float(safety["formation_error_warning_m"]):
            self.warning.show("formation", f"编队形变 {formation_error:.3f} m（只告警）")
        if self._payload_centroid_reference_xy is not None:
            centroid_xy = np.mean(
                [positions[name][:2] for name in self.robot_names], axis=0
            )
            relative_xy = (
                self.monitor.estimates[self.payload_name].position_m[:2]
                - centroid_xy
            )
            relative_swing = float(
                np.linalg.norm(relative_xy - self._payload_centroid_reference_xy)
            )
            if relative_swing > float(
                safety["payload_relative_swing_warning_m"]
            ):
                self.warning.show(
                    "relative_swing",
                    f"payload 相对三机质心偏移 {relative_swing:.3f} m",
                )
            if relative_swing > float(safety["payload_relative_swing_abort_m"]):
                if self._large_swing_since is None:
                    self._large_swing_since = now
                elif now - self._large_swing_since >= float(
                    safety["payload_relative_swing_abort_dwell_s"]
                ):
                    raise RuntimeError(
                        f"payload 相对摆幅 {relative_swing:.3f} m 持续超过 "
                        f"{float(safety['payload_relative_swing_abort_dwell_s']):.1f}s"
                    )
            else:
                self._large_swing_since = None
        tracking_error = float(np.linalg.norm(output.payload_position_error_m))
        if tracking_error > float(safety["payload_tracking_warning_m"]):
            self.warning.show("tracking", f"payload 跟踪误差 {tracking_error:.3f} m（反馈已限幅）")
        tilt_deg = degrees(output.tilt_angle_rad)
        if tilt_deg > float(safety["payload_tilt_warning_deg"]):
            self.warning.show("tilt", f"payload 倾角 {tilt_deg:.1f}°")
        if tilt_deg > float(safety["payload_tilt_abort_deg"]):
            if self._large_tilt_since is None:
                self._large_tilt_since = now
            elif now - self._large_tilt_since >= float(
                safety["payload_tilt_abort_dwell_s"]
            ):
                raise RuntimeError(
                    f"payload 倾角 {tilt_deg:.1f}° 持续超过"
                    f" {float(safety['payload_tilt_abort_dwell_s']):.1f}s"
                )
        else:
            self._large_tilt_since = None
        return minimum_distance, formation_error

    def _record_control(self, elapsed, dt, sample, output, uav_yaws) -> None:
        estimate = self.monitor.estimates[self.payload_name]
        row = {
            "elapsed_s": elapsed,
            "dt_s": dt,
            "trajectory_progress": sample.progress,
            "desired_payload_x": sample.position_m[0],
            "desired_payload_y": sample.position_m[1],
            "desired_payload_z": sample.position_m[2],
            "actual_payload_x": estimate.position_m[0],
            "actual_payload_y": estimate.position_m[1],
            "actual_payload_z": estimate.position_m[2],
            "desired_payload_vx": sample.velocity_mps[0],
            "desired_payload_vy": sample.velocity_mps[1],
            "desired_payload_vz": sample.velocity_mps[2],
            "actual_payload_vx": estimate.linear_velocity_world_mps[0],
            "actual_payload_vy": estimate.linear_velocity_world_mps[1],
            "actual_payload_vz": estimate.linear_velocity_world_mps[2],
            "actual_payload_wx": estimate.angular_velocity_world_rad_s[0],
            "actual_payload_wy": estimate.angular_velocity_world_rad_s[1],
            "actual_payload_wz": estimate.angular_velocity_world_rad_s[2],
            "payload_error_x": output.payload_position_error_m[0],
            "payload_error_y": output.payload_position_error_m[1],
            "payload_error_z": output.payload_position_error_m[2],
            "tilt_error_x": output.tilt_error_world[0],
            "tilt_error_y": output.tilt_error_world[1],
            "tilt_angle_deg": degrees(output.tilt_angle_rad),
            "common_x": output.common_correction_m[0],
            "common_y": output.common_correction_m[1],
            "common_z": output.common_correction_m[2],
        }
        for index, name in enumerate(self.robot_names):
            actual = self.monitor.latest[name].position_m
            target = output.target_positions_m[index]
            row.update(
                {
                    f"{name}_differential_z": output.differential_height_m[index],
                    f"{name}_actual_x": actual[0],
                    f"{name}_actual_y": actual[1],
                    f"{name}_actual_z": actual[2],
                    f"{name}_target_x": target[0],
                    f"{name}_target_y": target[1],
                    f"{name}_target_z": target[2],
                    f"{name}_yaw": uav_yaws[index],
                }
            )
        self.recorder.record_control(row)

    def _validate_start_geometry(self, positions, print_pairs: bool = False):
        safety = self.config["safety"]
        distances = pairwise_horizontal_distances(positions)
        if print_pairs:
            for pair, separation in distances.items():
                print(f"  PASS  {pair[0]}-{pair[1]} 水平间距 {separation:.3f} m")
        minimum_pair, minimum_separation = min(
            distances.items(), key=lambda item: item[1]
        )
        lengths = np.asarray(tuple(distances.values()), dtype=float)
        side_spread = float(np.ptp(lengths))
        if minimum_separation < float(safety["minimum_start_separation_m"]):
            raise RuntimeError(
                f"{minimum_pair[0]} 与 {minimum_pair[1]} 起始间距 "
                f"{minimum_separation:.3f} m，低于 "
                f"{float(safety['minimum_start_separation_m']):.2f} m"
            )
        maximum_spread = float(safety["maximum_start_side_length_spread_m"])
        if side_spread > maximum_spread:
            raise RuntimeError(
                f"起始三角形三边极差 {side_spread:.3f} m，超过 "
                f"{maximum_spread:.2f} m；请先调整为接近等边"
            )
        return float(minimum_separation), side_spread

    def _payload_swing_window(self, payload_up_body):
        cfg = self.config["mission"]
        window_s = float(cfg["payload_settle_window_s"])
        start_receive_time = self.time_helper.time() - window_s
        samples_by_name = {}
        for name in self.required_bodies:
            samples_by_name[name] = {
                sample.timestamp_s: sample
                for sample in self.monitor.history[name]
                if sample.receive_time_s >= start_receive_time
            }
        common_timestamps = set(samples_by_name[self.payload_name])
        for name in self.robot_names:
            common_timestamps.intersection_update(samples_by_name[name])
        timestamps = np.asarray(sorted(common_timestamps), dtype=float)
        minimum_samples = max(20, int(window_s * 20.0))
        if timestamps.size < minimum_samples:
            raise RuntimeError(
                f"摆动窗口同步样本不足：{timestamps.size}/{minimum_samples}"
            )
        duration = float(timestamps[-1] - timestamps[0])
        if duration < 0.90 * window_s:
            raise RuntimeError(
                f"摆动窗口仅覆盖 {duration:.2f}/{window_s:.2f} s"
            )

        relative_xy = []
        tilts_deg = []
        for timestamp in timestamps:
            payload_sample = samples_by_name[self.payload_name][timestamp]
            uav_centroid_xy = np.mean(
                [
                    samples_by_name[name][timestamp].position_m[:2]
                    for name in self.robot_names
                ],
                axis=0,
            )
            relative_xy.append(payload_sample.position_m[:2] - uav_centroid_xy)
            payload_normal = (
                quaternion_to_rotation_matrix(payload_sample.quaternion_xyzw)
                @ payload_up_body
            )
            tilts_deg.append(degrees(tilt_angle_from_normal(payload_normal)))
        return payload_swing_metrics(timestamps, relative_xy, tilts_deg)

    def _swing_gate_failures(self, metrics) -> list[str]:
        safety = self.config["safety"]
        checks = (
            (
                metrics.maximum_sample_gap_s,
                float(safety["payload_settle_maximum_sample_gap_s"]),
                "最大采样间隔",
                "s",
            ),
            (
                metrics.relative_xy_rms_m,
                float(safety["payload_settle_relative_xy_rms_m"]),
                "相对XY RMS",
                "m",
            ),
            (
                metrics.axis_peak_to_peak_m,
                float(safety["payload_settle_axis_peak_to_peak_m"]),
                "单轴峰峰值",
                "m",
            ),
            (
                metrics.horizontal_speed_rms_mps,
                float(safety["payload_settle_horizontal_speed_rms_mps"]),
                "相对水平速度RMS",
                "m/s",
            ),
            (
                metrics.tilt_p95_deg,
                float(safety["payload_settle_tilt_p95_deg"]),
                "倾角P95",
                "°",
            ),
        )
        return [
            f"{label}={value:.3f}{unit}>{limit:.3f}{unit}"
            for value, limit, label, unit in checks
            if value > limit
        ]

    @staticmethod
    def _swing_metrics_details(metrics) -> dict:
        return {
            "sample_count": metrics.sample_count,
            "duration_s": metrics.duration_s,
            "maximum_sample_gap_s": metrics.maximum_sample_gap_s,
            "relative_xy_rms_m": metrics.relative_xy_rms_m,
            "axis_peak_to_peak_m": metrics.axis_peak_to_peak_m,
            "horizontal_speed_rms_mps": metrics.horizontal_speed_rms_mps,
            "tilt_p95_deg": metrics.tilt_p95_deg,
        }

    def _require_payload_swing_settled(self, payload_up_body, label: str):
        metrics = self._payload_swing_window(payload_up_body)
        failures = self._swing_gate_failures(metrics)
        details = self._swing_metrics_details(metrics)
        details.update({"label": label, "failures": failures})
        if failures:
            self.recorder.event("PAYLOAD_SWING_GATE_REJECTED", details)
            raise RuntimeError(label + "摆动验收失败：" + "；".join(failures))
        self.recorder.event("PAYLOAD_SWING_GATE_PASSED", details)
        print(
            f"  PASS  {label}摆动窗口：相对XY RMS="
            f"{metrics.relative_xy_rms_m:.3f} m，峰峰值="
            f"{metrics.axis_peak_to_peak_m:.3f} m，速度RMS="
            f"{metrics.horizontal_speed_rms_mps:.3f} m/s，"
            f"最大采样间隔={metrics.maximum_sample_gap_s:.3f} s，"
            f"倾角P95={metrics.tilt_p95_deg:.1f}°"
        )
        return metrics

    def _wait_for_payload_swing_settle(self, payload_up_body) -> None:
        timeout_s = float(self.config["mission"]["payload_settle_timeout_s"])
        deadline = self.time_helper.time() + timeout_s
        last_problem = "尚未形成完整摆动窗口"
        while True:
            self._basic_flight_checks(require_armed=True)
            try:
                metrics = self._payload_swing_window(payload_up_body)
                failures = self._swing_gate_failures(metrics)
                if not failures:
                    details = self._swing_metrics_details(metrics)
                    details.update({"label": "参考捕获前", "wait_timeout_s": timeout_s})
                    self.recorder.event("PAYLOAD_SWING_GATE_PASSED", details)
                    print(
                        "  PASS  参考捕获前摆动已收敛："
                        f"相对XY RMS={metrics.relative_xy_rms_m:.3f} m，"
                        f"峰峰值={metrics.axis_peak_to_peak_m:.3f} m，"
                        f"速度RMS={metrics.horizontal_speed_rms_mps:.3f} m/s，"
                        f"最大采样间隔={metrics.maximum_sample_gap_s:.3f} s，"
                        f"倾角P95={metrics.tilt_p95_deg:.1f}°"
                    )
                    return
                last_problem = "；".join(failures)
            except RuntimeError as error:
                last_problem = str(error)
            now = self.time_helper.time()
            if now >= deadline:
                self.recorder.event(
                    "PAYLOAD_SWING_GATE_TIMEOUT",
                    {"label": "参考捕获前", "reason": last_problem},
                )
                raise RuntimeError(
                    f"等待 payload 摆动收敛超过 {timeout_s:.1f} s：{last_problem}"
                )
            self.warning.show("payload_settle", "等待摆动收敛：" + last_problem)
            self.time_helper.sleep(min(0.10, deadline - now))

    def _validate_takeoff_and_payload_lift(self, mean_poses) -> None:
        """Reject a missed takeoff or detached payload before streaming starts."""

        cfg = self.config["mission"]
        safety = self.config["safety"]
        heights = np.asarray(
            [mean_poses[name].position_m[2] for name in self.robot_names]
        )
        target_height = float(cfg["flight_height_m"])
        maximum_height_error = float(np.max(np.abs(heights - target_height)))
        height_spread = float(np.ptp(heights))
        payload_height = float(mean_poses[self.payload_name].position_m[2])
        if self._payload_ground_z is None:
            raise RuntimeError("缺少 payload 地面高度参考")
        payload_lift = payload_height - self._payload_ground_z
        payload_clearance = float(np.min(heights) - payload_height)

        failures = []
        if maximum_height_error > float(safety["takeoff_maximum_height_error_m"]):
            failures.append(f"单机最大高度误差 {maximum_height_error:.3f} m")
        if height_spread > float(safety["takeoff_maximum_height_spread_m"]):
            failures.append(f"三机高度差 {height_spread:.3f} m")
        if payload_lift < float(safety["minimum_payload_lift_m"]):
            failures.append(f"payload 仅离开地面 {payload_lift:.3f} m")
        if payload_clearance < float(safety["minimum_uav_payload_clearance_m"]):
            failures.append(f"飞机中心仅高于 payload {payload_clearance:.3f} m")
        if failures:
            raise RuntimeError("起飞/吊载检查失败：" + "；".join(failures))

        details = {
            "uav_heights_m": heights.tolist(),
            "maximum_height_error_m": maximum_height_error,
            "height_spread_m": height_spread,
            "payload_lift_m": payload_lift,
            "uav_payload_clearance_m": payload_clearance,
        }
        self.recorder.event("TAKEOFF_AND_PAYLOAD_LIFT_CONFIRMED", details)
        print(
            f"  PASS  三机高度误差≤{maximum_height_error:.3f} m，"
            f"payload 离地 {payload_lift:.3f} m，悬挂高度差 {payload_clearance:.3f} m"
        )

    def _basic_flight_checks(self, require_armed: bool) -> None:
        now = self.time_helper.time()
        safety = self.config["safety"]
        self.monitor.require_fresh(float(safety["flight_mocap_abort_age_s"]), now)
        ages = self.monitor.ages(now)
        oldest_name, oldest_age = max(ages.items(), key=lambda item: item[1])
        if oldest_age > float(safety["flight_mocap_warning_age_s"]):
            self.warning.show(
                "mocap_age",
                f"{oldest_name} 位姿短暂延迟 {oldest_age:.3f}s；"
                f"持续到 {float(safety['flight_mocap_abort_age_s']):.2f}s 才中止",
            )
        statuses, warnings = check_statuses(
            self.crazyflies,
            now,
            float(safety["status_max_age_s"]),
            require_armed=require_armed,
        )
        for message in warnings:
            self.warning.show("low_power", message)
        recorder_issue = self.recorder.health_issue()
        if recorder_issue and not self._recorder_health_warning_shown:
            self.warning.show(
                "recorder_health",
                recorder_issue + "；飞行继续，但本次数据可能不完整",
            )
            self._recorder_health_warning_shown = True
        distances = pairwise_horizontal_distances(self._uav_positions())
        pair, separation = min(distances.items(), key=lambda item: item[1])
        if separation < float(safety["minimum_flight_separation_abort_m"]):
            raise RuntimeError(f"{pair[0]} 与 {pair[1]} 机距仅 {separation:.3f} m")
        if now - self._last_status_log >= 1.0:
            for name, status in statuses.items():
                self.recorder.record_status(name, status)
            self._last_status_log = now

    def _wait_with_basic_checks(self, duration_s: float) -> None:
        end = self.time_helper.time() + float(duration_s)
        while self.time_helper.time() < end:
            self.time_helper.sleep(min(0.05, end - self.time_helper.time()))
            self._basic_flight_checks(require_armed=True)

    def _run_low_level_landing(self, uav_yaws) -> None:
        """Descend with continuous cmdPosition; never release priority in air."""

        cfg = self.config["mission"]
        safety = self.config["safety"]
        rate_hz = float(cfg["control_rate_hz"])
        period = 1.0 / rate_hz
        duration = float(cfg["land_duration_s"])
        if set(self._ground_uav_z) != set(self.robot_names):
            raise RuntimeError("缺少三机地面高度参考")

        if self._last_commanded_positions is None:
            start_positions = np.asarray(
                [self.monitor.latest[name].position_m for name in self.robot_names]
            )
        else:
            start_positions = np.asarray(
                self._last_commanded_positions, dtype=float
            ).copy()
        yaws = np.asarray(uav_yaws, dtype=float)
        if yaws.shape != (3,):
            raise ValueError("landing yaws must contain three values")
        target_positions = start_positions.copy()
        target_clearance = float(safety["landing_target_height_above_ground_m"])
        for index, name in enumerate(self.robot_names):
            target_positions[index, 2] = self._ground_uav_z[name] + target_clearance
        trajectories = [
            Smoothstep7Trajectory(
                start_positions[index],
                target_positions[index] - start_positions[index],
                duration,
            )
            for index in range(3)
        ]
        self.recorder.event(
            "LOW_LEVEL_LANDING_STARTED",
            {
                "start_positions_m": start_positions.tolist(),
                "target_positions_m": target_positions.tolist(),
                "duration_s": duration,
            },
        )

        start_time = self.time_helper.time()
        previous_time = start_time
        next_tick = start_time
        next_print = start_time
        deadline = start_time + duration + float(
            safety["landing_verification_timeout_s"]
        )
        low_since = None
        low_frame_count = 0
        last_counted_frame = None
        last_details = "下降尚未完成"
        while True:
            now = self.time_helper.time()
            if now < next_tick:
                self.time_helper.sleep(min(next_tick - now, period))
                continue
            raw_dt = now - previous_time
            self._check_control_loop_period(raw_dt, period)
            self.monitor.require_fresh(
                float(safety["flight_mocap_abort_age_s"]),
                now,
                names=self.robot_names,
            )
            statuses, warnings = check_statuses(
                self.crazyflies,
                now,
                float(safety["status_max_age_s"]),
                require_armed=True,
            )
            for message in warnings:
                self.warning.show("low_power", message)

            elapsed = min(max(0.0, now - start_time), duration)
            samples = [trajectory.sample(elapsed) for trajectory in trajectories]
            commanded = np.asarray([sample.position_m for sample in samples])
            for index, name in enumerate(self.robot_names):
                self.crazyflies[name].cmdPosition(
                    commanded[index], yaw=float(yaws[index])
                )
            self._last_commanded_positions = commanded.copy()
            self._last_commanded_yaws = yaws.copy()
            self._record_landing_control(
                elapsed,
                max(0.001, raw_dt),
                samples[0].progress,
                commanded,
                yaws,
            )
            if now - self._last_status_log >= 1.0:
                for name, status in statuses.items():
                    self.recorder.record_status(name, status)
                self._last_status_log = now

            if elapsed >= duration:
                low, frame_key, details = self._landing_observation(now)
                last_details = details["text"]
                if low:
                    if low_since is None:
                        low_since = now
                        low_frame_count = 0
                        last_counted_frame = None
                    if frame_key != last_counted_frame:
                        low_frame_count += 1
                        last_counted_frame = frame_key
                    if (
                        now - low_since
                        >= float(safety["landing_confirmation_dwell_s"])
                        and low_frame_count
                        >= int(safety["landing_confirmation_min_frames"])
                    ):
                        self.recorder.event("LANDING_CONFIRMED", details)
                        print(
                            "  PASS  连续多帧确认三机已在地面附近："
                            + last_details
                        )
                        return
                else:
                    low_since = None
                    low_frame_count = 0
                    last_counted_frame = None
                if now >= deadline:
                    raise RuntimeError(
                        "低层下降后仍无法连续确认落地，保持 Arm：" + last_details
                    )

            if now >= next_print:
                print(
                    f"  landing t={elapsed:4.1f}/{duration:.1f}s，"
                    f"target_z=({commanded[0, 2]:.3f}, {commanded[1, 2]:.3f}, "
                    f"{commanded[2, 2]:.3f}) m"
                )
                next_print += 1.0
            previous_time = now
            next_tick += period
            if next_tick < now - period:
                next_tick = now + period

    def _record_landing_control(
        self, elapsed, dt, progress, target_positions, yaws
    ) -> None:
        row = {
            "elapsed_s": elapsed,
            "dt_s": dt,
            "trajectory_progress": progress,
        }
        for index, name in enumerate(self.robot_names):
            actual = self.monitor.latest[name].position_m
            target = target_positions[index]
            row.update(
                {
                    f"{name}_actual_x": actual[0],
                    f"{name}_actual_y": actual[1],
                    f"{name}_actual_z": actual[2],
                    f"{name}_target_x": target[0],
                    f"{name}_target_y": target[1],
                    f"{name}_target_z": target[2],
                    f"{name}_yaw": yaws[index],
                }
            )
        self.recorder.record_control(row)

    def _landing_observation(self, now: float):
        safety = self.config["safety"]
        self.monitor.require_fresh(
            float(safety["landing_mocap_max_age_s"]),
            now,
            names=self.robot_names,
        )
        heights_above_ground = {
            name: float(
                self.monitor.latest[name].position_m[2] - self._ground_uav_z[name]
            )
            for name in self.robot_names
        }
        vertical_speeds = {
            name: float(
                abs(self.monitor.estimates[name].linear_velocity_world_mps[2])
            )
            for name in self.robot_names
        }
        derivatives_valid = all(
            self.monitor.estimates[name].derivative_valid for name in self.robot_names
        )
        frame_key = tuple(
            self.monitor.latest[name].timestamp_s for name in self.robot_names
        )
        maximum_height = max(heights_above_ground.values())
        maximum_vertical_speed = max(vertical_speeds.values())
        low = (
            maximum_height
            <= float(safety["landing_maximum_height_above_ground_m"])
            and maximum_vertical_speed
            <= float(safety["landing_maximum_vertical_speed_mps"])
            and derivatives_valid
        )
        still_flying = []
        for name in self.robot_names:
            status = self.crazyflies[name].get_status()
            if status:
                self.recorder.record_status(name, status)
                if int(status["supervisor"]) & Status.SUPERVISOR_INFO_IS_FLYING:
                    still_flying.append(name)
        text_details = ", ".join(
            f"{name}={height:.3f}m" for name, height in heights_above_ground.items()
        )
        return low, frame_key, {
            "height_above_ground_m": heights_above_ground,
            "vertical_speed_mps": vertical_speeds,
            "derivatives_valid": derivatives_valid,
            "status_still_flying": still_flying,
            "text": text_details,
        }

    def _wait_landing(self, duration_s: float) -> None:
        """Wait for a high-level fallback, then require a multi-frame landing."""

        safety = self.config["safety"]
        planned_end = self.time_helper.time() + float(duration_s)
        while self.time_helper.time() < planned_end:
            self.time_helper.sleep(min(0.10, planned_end - self.time_helper.time()))

        verification_end = (
            self.time_helper.time()
            + float(safety["landing_verification_timeout_s"])
        )
        low_since = None
        low_frame_count = 0
        last_counted_frame = None
        last_details = "尚未取得落地位姿"
        while True:
            now = self.time_helper.time()
            try:
                if set(self._ground_uav_z) != set(self.robot_names):
                    raise RuntimeError("缺少三机地面高度参考")
                low, frame_key, details = self._landing_observation(now)
                last_details = details["text"]
                if low:
                    if low_since is None:
                        low_since = now
                        low_frame_count = 0
                        last_counted_frame = None
                    if frame_key != last_counted_frame:
                        low_frame_count += 1
                        last_counted_frame = frame_key
                    if (
                        now - low_since
                        >= float(safety["landing_confirmation_dwell_s"])
                        and low_frame_count
                        >= int(safety["landing_confirmation_min_frames"])
                    ):
                        self.recorder.event("LANDING_CONFIRMED", details)
                        print(
                            "  PASS  连续多帧确认三机已在地面附近："
                            + last_details
                        )
                        return
                else:
                    low_since = None
                    low_frame_count = 0
                    last_counted_frame = None
            except RuntimeError as error:
                last_details = str(error)
                low_since = None
                low_frame_count = 0
                last_counted_frame = None

            if now >= verification_end:
                break
            self.warning.show(
                "landing_wait",
                f"等待落地确认（{last_details}），落地阶段不检查绳索编队/倾角",
            )
            self.time_helper.sleep(min(0.10, verification_end - now))
        raise RuntimeError(
            "无法确认三机已经落地，保持 Arm、禁止空中断电：" + last_details
        )

    def _stop_streaming(self) -> None:
        if not self.streaming:
            return
        cfg = self.config["mission"]
        remain_ms = int(cfg["notify_stop_valid_ms"])
        attempts = int(cfg["notify_stop_attempts"])
        latest_error = ""
        for attempt in range(1, attempts + 1):
            request = NotifySetpointsStop.Request()
            request.group_mask = 0
            request.remain_valid_millisecs = remain_ms
            try:
                future = self._notify_all_client.call_async(request)
                result = self._wait_service_future(
                    future,
                    float(cfg["notify_service_timeout_s"]),
                    "all/notify_setpoints_stop",
                )
                if not result.accepted or not result.link_acked:
                    raise RuntimeError(
                        "broadcast notify has no exact per-vehicle link ACK: "
                        + result.message
                    )
                self.recorder.event(
                    "STREAM_PRIORITY_RELEASED",
                    {"remain_valid_ms": remain_ms, "attempt": attempt},
                )
                self.streaming = False
                return
            except Exception as error:
                latest_error = str(error)
            if attempt < attempts:
                self.time_helper.sleep(float(cfg["notify_retry_wait_s"]))
        raise RuntimeError(
            f"broadcast notifySetpointsStop 重试 {attempts} 次后仍失败："
            + latest_error
        )

    def _wait_service_future(self, future, timeout_s: float, label: str):
        deadline = time.monotonic() + float(timeout_s)
        while not future.done() and time.monotonic() < deadline:
            self.time_helper.sleep(0.005)
        if not future.done():
            raise RuntimeError(f"{label} ROS 服务等待超过 {timeout_s:.2f}s")
        try:
            result = future.result()
        except Exception as error:
            raise RuntimeError(f"{label} ROS 服务失败：{error}") from error
        if result is None:
            raise RuntimeError(f"{label} ROS 服务没有返回结果")
        return result

    def _issue_high_level_land(self) -> None:
        cfg = self.config["mission"]
        request = Land.Request()
        request.group_mask = 0
        request.height = float(cfg["land_height_m"])
        request.duration = Duration(seconds=float(cfg["land_duration_s"])).to_msg()
        future = self.allcfs.landService.call_async(request)
        self._wait_service_future(
            future,
            float(cfg["land_service_timeout_s"]),
            "all/land",
        )
        self.recorder.event(
            "HIGH_LEVEL_LAND_SENT",
            {
                "target_height_m": float(cfg["land_height_m"]),
                "duration_s": float(cfg["land_duration_s"]),
            },
        )

    def _fallback_high_level_land(self) -> None:
        """Arm the HL planner first, then release low-level priority."""

        cfg = self.config["mission"]
        self._issue_high_level_land()
        if self.streaming:
            # The land service callback has completed all repeated broadcasts.
            # Keep the last low-level setpoint active for one short radio drain
            # window, then broadcast the priority release repeatedly.
            self.time_helper.sleep(float(cfg["land_before_notify_s"]))
            self._stop_streaming()

    def _disarm_on_ground(self) -> None:
        if self.airborne:
            raise RuntimeError("尚未确认落地，拒绝 Disarm")
        remaining = list(self.robot_names)
        for _attempt in range(3):
            self.allcfs.arm(False)
            self.time_helper.sleep(0.5)
            now = self.time_helper.time()
            remaining = []
            for name in self.robot_names:
                status = self.crazyflies[name].get_status()
                if not status:
                    remaining.append(name + "(无status)")
                    continue
                self.recorder.record_status(name, status)
                status_age = max(0.0, now - status_timestamp(status))
                if status_age > float(self.config["safety"]["status_max_age_s"]):
                    remaining.append(name + f"(status超时{status_age:.1f}s)")
                    continue
                if int(status["supervisor"]) & Status.SUPERVISOR_INFO_IS_ARMED:
                    remaining.append(name)
            if not remaining:
                self.armed = False
                self.recorder.event("DISARM_CONFIRMED")
                print("  PASS  /status 确认三机均已 Disarm")
                return
        raise RuntimeError("未能确认三机 Disarm：" + ", ".join(remaining))

    def _recover(self) -> None:
        cfg = self.config["mission"]
        if self.armed:
            if self.airborne:
                landing_confirmed = False
                if self.streaming:
                    try:
                        self.recorder.set_phase("RECOVERY_LOW_LEVEL_LAND")
                        print(
                            "异常恢复：保持低层优先级，固定 XY 并用 20 Hz 平滑下降"
                        )
                        recovery_yaws = (
                            self._last_commanded_yaws
                            if self._last_commanded_yaws is not None
                            else np.zeros(3)
                        )
                        self._run_low_level_landing(recovery_yaws)
                        landing_confirmed = True
                    except Exception as low_level_error:
                        print(f"低层受控下降失败：{low_level_error}")
                        self.recorder.event(
                            "RECOVERY_LOW_LEVEL_LAND_FAILED",
                            {"error": repr(low_level_error)},
                        )
                try:
                    if not landing_confirmed:
                        print("异常恢复：先启动高层 land，再释放低层优先级")
                        self._fallback_high_level_land()
                        self._wait_landing(float(cfg["land_duration_s"]))
                        landing_confirmed = True
                except Exception as error:
                    print(f"自动降落/落地确认失败：{error}")
                    print(
                        "严重警告：飞机仍可能在空中，因此程序不会 Disarm；"
                        "请使用已准备的独立 emergency 终端处理"
                    )
                    self.recorder.event(
                        "RECOVERY_LANDING_UNCONFIRMED", {"error": repr(error)}
                    )
                    return
                if landing_confirmed:
                    self.airborne = False
            if not self.airborne:
                try:
                    print("落地确认后发送三机 Disarm")
                    self._disarm_on_ground()
                except Exception as error:
                    print(f"Disarm 确认失败：{error}")
                if self.streaming:
                    try:
                        self._stop_streaming()
                    except Exception as error:
                        self.streaming = False
                        print(f"地面清理低层优先级失败：{error}")

    def _resolve_crazyflies(self) -> None:
        available = set(self.allcfs.crazyfliesByName)
        expected = set(self.robot_names)
        if available != expected:
            raise RuntimeError(
                f"已配置飞机集合不符：预期 {sorted(expected)}，当前 {sorted(available)}。"
                "广播 Arm/起降前必须只启用这三机。"
            )
        self.crazyflies = {
            name: self.allcfs.crazyfliesByName[name] for name in self.robot_names
        }
        for name in self.robot_names:
            expected_uri = str(self.config["robots"][name]["uri"])
            actual_uri = self.crazyflies[name].uri
            if actual_uri != expected_uri:
                raise RuntimeError(f"{name} URI 不符：预期 {expected_uri}，实际 {actual_uri}")

    def _ensure_pid_controllers(self) -> dict[str, int]:
        """Idempotently select PID without trusting an uninitialized ROS mirror."""

        parameter = "stabilizer.controller"
        expected = 1
        print("  INFO  起飞前逐机设置机载 PID(controller=1)")
        for crazyflie in self.crazyflies.values():
            crazyflie.setParam(parameter, expected)

        deadline = self.time_helper.time() + 1.0
        values: dict[str, int] = {}
        while True:
            values.clear()
            pending = []
            for name, crazyflie in self.crazyflies.items():
                value = crazyflie.getParam(parameter)
                try:
                    numeric = float(value)
                except (TypeError, ValueError):
                    numeric = float("nan")
                if np.isfinite(numeric) and numeric == float(expected):
                    values[name] = expected
                else:
                    pending.append(f"{name}={value}")
            if not pending:
                break
            if self.time_helper.time() >= deadline:
                raise RuntimeError(
                    "起飞前未能确认三机 PID 参数：" + ", ".join(pending)
                )
            self.time_helper.sleep(0.05)

        self.recorder.event(
            "ONBOARD_PID_ENSURED",
            {"parameter": parameter, "value": expected, "robots": list(values)},
        )
        return values

    def _uav_positions(self) -> dict[str, np.ndarray]:
        return {
            name: self.monitor.latest[name].position_m.copy()
            for name in self.robot_names
        }

    def _operator_confirmation(self, prompt: str) -> bool:
        responses: queue.Queue[str] = queue.Queue(maxsize=1)

        def read_input() -> None:
            try:
                responses.put(input(prompt).strip())
            except EOFError:
                responses.put("")

        thread = threading.Thread(target=read_input, daemon=True)
        thread.start()
        while thread.is_alive():
            self.time_helper.sleep(0.05)
        try:
            return responses.get_nowait() == "FLY"
        except queue.Empty:
            return False

    def _validate_config(self) -> None:
        required_sections = ("mission", "robots", "estimator", "controller", "safety", "recording")
        missing = [name for name in required_sections if name not in self.config]
        if missing:
            raise ValueError("配置缺少 section：" + ", ".join(missing))
        if len(self.config["robots"]) != 3:
            raise ValueError("robots 必须恰好包含三台飞机")
        mission = self.config["mission"]
        positive = (
            "flight_height_m",
            "pretension_height_m",
            "pretension_duration_s",
            "pretension_hold_s",
            "loaded_lift_duration_s",
            "payload_settle_window_s",
            "payload_settle_timeout_s",
            "transport_duration_s",
            "land_duration_s",
            "control_rate_hz",
        )
        for key in positive:
            if float(mission[key]) <= 0.0:
                raise ValueError(f"mission.{key} 必须大于 0")
        if float(mission["flight_height_m"]) <= float(mission["land_height_m"]):
            raise ValueError("flight_height_m 必须高于 land_height_m")
        pretension_height = float(mission["pretension_height_m"])
        if not float(mission["land_height_m"]) < pretension_height < float(
            mission["flight_height_m"]
        ):
            raise ValueError(
                "pretension_height_m 必须位于 land_height_m 与 flight_height_m 之间"
            )
        if float(mission["closed_loop_settle_s"]) < float(
            mission["payload_settle_window_s"]
        ):
            raise ValueError(
                "closed_loop_settle_s 不得短于 payload_settle_window_s"
            )
        warning_dt = float(mission["control_loop_warning_dt_s"])
        abort_dt = float(mission["control_loop_abort_dt_s"])
        if warning_dt <= 0.0 or abort_dt <= warning_dt:
            raise ValueError(
                "control_loop_abort_dt_s 必须大于正的 control_loop_warning_dt_s"
            )
        if int(mission["notify_stop_attempts"]) < 1:
            raise ValueError("notify_stop_attempts 必须至少为 1")
        for key in (
            "notify_service_timeout_s",
            "land_service_timeout_s",
            "land_before_notify_s",
        ):
            if float(mission[key]) <= 0.0:
                raise ValueError(f"mission.{key} 必须大于 0")
        safety = self.config["safety"]
        for key in (
            "maximum_start_side_length_spread_m",
            "payload_settle_relative_xy_rms_m",
            "payload_settle_axis_peak_to_peak_m",
            "payload_settle_horizontal_speed_rms_mps",
            "payload_settle_tilt_p95_deg",
            "payload_settle_maximum_sample_gap_s",
            "payload_relative_swing_warning_m",
            "payload_relative_swing_abort_m",
            "payload_relative_swing_abort_dwell_s",
            "payload_tilt_warning_deg",
            "payload_tilt_abort_deg",
            "payload_tilt_abort_dwell_s",
        ):
            if float(safety[key]) <= 0.0:
                raise ValueError(f"safety.{key} 必须大于 0")
        if float(safety["payload_relative_swing_abort_m"]) <= float(
            safety["payload_relative_swing_warning_m"]
        ):
            raise ValueError("payload_relative_swing_abort_m 必须大于 warning_m")
        if float(safety["payload_tilt_abort_deg"]) <= float(
            safety["payload_tilt_warning_deg"]
        ):
            raise ValueError("payload_tilt_abort_deg 必须大于 warning_deg")
        landing_target = float(safety["landing_target_height_above_ground_m"])
        landing_limit = float(safety["landing_maximum_height_above_ground_m"])
        if landing_target < 0.0 or landing_limit <= landing_target:
            raise ValueError(
                "landing_maximum_height_above_ground_m 必须高于非负的下降目标"
            )
        if float(safety["landing_confirmation_dwell_s"]) <= 0.0:
            raise ValueError("landing_confirmation_dwell_s 必须大于 0")
        if int(safety["landing_confirmation_min_frames"]) < 2:
            raise ValueError("landing_confirmation_min_frames 必须至少为 2")
        axis = np.asarray(mission["transport_axis_world"], dtype=float)
        if axis.shape != (3,) or not np.all(np.isfinite(axis)):
            raise ValueError("transport_axis_world 必须是三个有限数")
        norm = float(np.linalg.norm(axis))
        if norm <= 1.0e-9:
            raise ValueError("transport_axis_world 不能为零")
        mission["transport_axis_world"] = (axis / norm).tolist()


def config_as_json(config) -> str:
    return json.dumps(config, ensure_ascii=False, indent=2)
