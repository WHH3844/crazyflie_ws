"""NOKOV `/poses` monitor shared by preflight, control, and logging."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from typing import Callable, Optional

import numpy as np
from motion_capture_tracking_interfaces.msg import NamedPoseArray
from rclpy.qos import qos_profile_sensor_data

from .estimation import MotionEstimate, RigidBodyMotionEstimator
from .math3d import (
    average_quaternions_xyzw,
    quaternion_to_rotation_matrix,
)


@dataclass(frozen=True)
class PoseSample:
    name: str
    timestamp_s: float
    receive_time_s: float
    position_m: np.ndarray
    quaternion_xyzw: np.ndarray


@dataclass(frozen=True)
class PoseFrame:
    header_time_s: float
    receive_time_s: float
    frame_id: str
    names: tuple[str, ...]
    poses: dict[str, PoseSample]


@dataclass(frozen=True)
class MeanPose:
    position_m: np.ndarray
    quaternion_xyzw: np.ndarray
    sample_count: int
    duration_s: float


class NokovPoseMonitor:
    def __init__(
        self,
        node,
        required_names,
        topic: str = "/poses",
        history_seconds: float = 8.0,
        estimator_config: Optional[dict] = None,
        frame_callback: Optional[Callable[[PoseFrame], None]] = None,
    ) -> None:
        self.node = node
        self.required_names = tuple(str(name) for name in required_names)
        self.required_set = set(self.required_names)
        self.history_seconds = float(history_seconds)
        self.frame_callback = frame_callback
        self.latest: dict[str, PoseSample] = {}
        self.estimates: dict[str, MotionEstimate] = {}
        self.last_seen: dict[str, float] = {}
        self.last_header_time_s: Optional[float] = None
        self.last_header_progress_receive_s: Optional[float] = None
        self.invalid_reason: dict[str, str] = {}
        self.history = {
            name: deque(maxlen=max(200, int(self.history_seconds * 150.0)))
            for name in self.required_names
        }
        estimator_arguments = dict(estimator_config or {})
        self.estimators = {
            name: RigidBodyMotionEstimator(**estimator_arguments)
            for name in self.required_names
        }
        self.subscription = node.create_subscription(
            NamedPoseArray,
            topic,
            self._callback,
            qos_profile_sensor_data,
        )

    def now(self) -> float:
        return self.node.get_clock().now().nanoseconds * 1.0e-9

    def ages(self, now_s: Optional[float] = None) -> dict[str, float]:
        now = self.now() if now_s is None else float(now_s)
        return {
            name: max(0.0, now - self.last_seen[name])
            for name in self.required_names
            if name in self.last_seen
        }

    def require_fresh(
        self,
        maximum_age_s: float,
        now_s: Optional[float] = None,
        names=None,
    ) -> None:
        now = self.now() if now_s is None else float(now_s)
        selected_names = (
            self.required_names
            if names is None
            else tuple(str(name) for name in names)
        )
        unknown = set(selected_names).difference(self.required_set)
        if unknown:
            raise ValueError("unknown rigid bodies: " + ", ".join(sorted(unknown)))
        missing = set(selected_names).difference(self.latest)
        if missing:
            details = []
            for name in sorted(missing):
                reason = self.invalid_reason.get(name)
                details.append(f"{name}({reason})" if reason else name)
            raise RuntimeError("NOKOV /poses 缺少有效刚体：" + ", ".join(details))
        maximum_age = float(maximum_age_s)
        stale = {
            name: max(0.0, now - self.last_seen[name])
            for name in selected_names
            if max(0.0, now - self.last_seen[name]) > maximum_age
        }
        if stale:
            details = ", ".join(
                f"{name}={age:.3f}s" for name, age in sorted(stale.items())
            )
            raise RuntimeError(f"NOKOV 位姿持续超时：{details}")
        if self.last_header_progress_receive_s is None:
            raise RuntimeError("NOKOV /poses header 尚未开始推进")
        header_stall_age = max(0.0, now - self.last_header_progress_receive_s)
        if header_stall_age > maximum_age:
            raise RuntimeError(
                f"NOKOV /poses header 已冻结 {header_stall_age:.3f}s"
            )

    def mean_pose(self, name: str, window_s: float, now_s: Optional[float] = None) -> MeanPose:
        now = self.now() if now_s is None else float(now_s)
        start = now - float(window_s)
        samples = [sample for sample in self.history[name] if sample.receive_time_s >= start]
        if len(samples) < 2:
            raise RuntimeError(f"{name} 在最近 {window_s:.1f}s 内样本不足")
        return MeanPose(
            position_m=np.mean([sample.position_m for sample in samples], axis=0),
            quaternion_xyzw=average_quaternions_xyzw(
                [sample.quaternion_xyzw for sample in samples]
            ),
            sample_count=len(samples),
            duration_s=samples[-1].receive_time_s - samples[0].receive_time_s,
        )

    def captured_payload_up_body(
        self, payload_name: str, window_s: float, now_s: Optional[float] = None
    ) -> tuple[np.ndarray, int]:
        """Infer the payload's physical up axis while it rests level on the ground."""

        now = self.now() if now_s is None else float(now_s)
        start = now - float(window_s)
        samples = [
            sample
            for sample in self.history[payload_name]
            if sample.receive_time_s >= start
        ]
        if len(samples) < 10:
            raise RuntimeError(
                f"{payload_name} 地面姿态样本不足：仅 {len(samples)} 帧"
            )
        world_up = np.asarray([0.0, 0.0, 1.0])
        body_up_values = [
            quaternion_to_rotation_matrix(sample.quaternion_xyzw).T @ world_up
            for sample in samples
        ]
        body_up = np.mean(body_up_values, axis=0)
        norm = float(np.linalg.norm(body_up))
        if norm <= 1.0e-9:
            raise RuntimeError("payload 地面法向估计失败")
        return body_up / norm, len(samples)

    def _callback(self, message: NamedPoseArray) -> None:
        receive_time = self.now()
        header_time = (
            float(message.header.stamp.sec)
            + float(message.header.stamp.nanosec) * 1.0e-9
        )
        if header_time <= 0.0:
            header_time = receive_time
        if (
            self.last_header_time_s is None
            or header_time > self.last_header_time_s + 1.0e-9
        ):
            self.last_header_progress_receive_s = receive_time
        elif header_time < self.last_header_time_s - 1.0e-9:
            # A clock reset is progress, but old finite-difference state must
            # not be carried into the new time base. Clear the rolling pose
            # windows too, otherwise a settle gate could mix both epochs.
            for estimator in self.estimators.values():
                estimator.reset()
            for samples in self.history.values():
                samples.clear()
            self.last_header_progress_receive_s = receive_time
        self.last_header_time_s = header_time
        frame_poses: dict[str, PoseSample] = {}
        names = tuple(named_pose.name for named_pose in message.poses)
        for named_pose in message.poses:
            name = named_pose.name
            if name not in self.required_set:
                continue
            pose = named_pose.pose
            position = np.asarray(
                [pose.position.x, pose.position.y, pose.position.z], dtype=float
            )
            quaternion = np.asarray(
                [
                    pose.orientation.x,
                    pose.orientation.y,
                    pose.orientation.z,
                    pose.orientation.w,
                ],
                dtype=float,
            )
            try:
                estimate = self.estimators[name].update(
                    header_time, position, quaternion
                )
            except ValueError as error:
                self.invalid_reason[name] = str(error)
                continue
            sample = PoseSample(
                name=name,
                timestamp_s=header_time,
                receive_time_s=receive_time,
                position_m=estimate.position_m.copy(),
                quaternion_xyzw=estimate.quaternion_xyzw.copy(),
            )
            self.latest[name] = sample
            self.estimates[name] = estimate
            self.last_seen[name] = receive_time
            self.invalid_reason.pop(name, None)
            self.history[name].append(sample)
            frame_poses[name] = sample

        cutoff = receive_time - self.history_seconds
        for samples in self.history.values():
            while samples and samples[0].receive_time_s < cutoff:
                samples.popleft()

        if self.frame_callback is not None:
            self.frame_callback(
                PoseFrame(
                    header_time_s=header_time,
                    receive_time_s=receive_time,
                    frame_id=message.header.frame_id,
                    names=names,
                    poses=frame_poses,
                )
            )
