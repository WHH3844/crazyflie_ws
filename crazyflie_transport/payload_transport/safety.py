"""Small set of hard faults and deliberately non-fatal experiment warnings."""

from __future__ import annotations

from dataclasses import dataclass
from itertools import combinations
from math import hypot
import time

import numpy as np
from crazyflie_interfaces.msg import Status


@dataclass(frozen=True)
class PayloadSwingMetrics:
    sample_count: int
    duration_s: float
    maximum_sample_gap_s: float
    relative_xy_rms_m: float
    axis_peak_to_peak_m: float
    horizontal_speed_rms_mps: float
    tilt_p95_deg: float


def payload_swing_metrics(
    timestamps_s, relative_xy_m, tilt_deg
) -> PayloadSwingMetrics:
    """Summarize one synchronized payload-to-support motion window."""

    timestamps = np.asarray(timestamps_s, dtype=float)
    relative_xy = np.asarray(relative_xy_m, dtype=float)
    tilts = np.asarray(tilt_deg, dtype=float)
    if timestamps.ndim != 1 or relative_xy.shape != (timestamps.size, 2):
        raise ValueError("swing window must contain timestamps and Nx2 relative XY")
    if tilts.shape != timestamps.shape:
        raise ValueError("swing window tilt count must match timestamps")
    if timestamps.size < 3:
        raise ValueError("swing window needs at least three synchronized samples")
    if not (
        np.all(np.isfinite(timestamps))
        and np.all(np.isfinite(relative_xy))
        and np.all(np.isfinite(tilts))
    ):
        raise ValueError("swing window must contain only finite values")
    dt = np.diff(timestamps)
    if np.any(dt <= 0.0):
        raise ValueError("swing window timestamps must be strictly increasing")

    centered = relative_xy - np.mean(relative_xy, axis=0)
    relative_xy_rms = float(np.sqrt(np.mean(np.sum(centered * centered, axis=1))))
    axis_peak_to_peak = float(np.max(np.ptp(relative_xy, axis=0)))
    relative_velocity = np.diff(relative_xy, axis=0) / dt[:, None]
    horizontal_speed_rms = float(
        np.sqrt(np.mean(np.sum(relative_velocity * relative_velocity, axis=1)))
    )
    return PayloadSwingMetrics(
        sample_count=int(timestamps.size),
        duration_s=float(timestamps[-1] - timestamps[0]),
        maximum_sample_gap_s=float(np.max(dt)),
        relative_xy_rms_m=relative_xy_rms,
        axis_peak_to_peak_m=axis_peak_to_peak,
        horizontal_speed_rms_mps=horizontal_speed_rms,
        tilt_p95_deg=float(np.percentile(tilts, 95.0)),
    )


def status_timestamp(status) -> float:
    return float(status["timestamp_sec"]) + float(status["timestamp_nsec"]) * 1.0e-9


def check_statuses(crazyflies, now_s: float, maximum_age_s: float, require_armed):
    snapshots = {}
    warnings = []
    for name, crazyflie in crazyflies.items():
        status = crazyflie.get_status()
        if not status:
            raise RuntimeError(f"{name} 尚未收到 /status")
        age = max(0.0, float(now_s) - status_timestamp(status))
        if age > float(maximum_age_s):
            raise RuntimeError(f"{name} /status 已持续超时 {age:.2f}s")
        supervisor = int(status["supervisor"])
        if supervisor & Status.SUPERVISOR_INFO_IS_LOCKED:
            raise RuntimeError(f"{name} supervisor 已锁定")
        if supervisor & Status.SUPERVISOR_INFO_IS_TUMBLED:
            raise RuntimeError(f"{name} 检测为翻倒状态")
        is_armed = bool(supervisor & Status.SUPERVISOR_INFO_IS_ARMED)
        if require_armed is True and not is_armed:
            raise RuntimeError(f"{name} 飞行中意外 Disarm")
        if require_armed is True and not (
            supervisor & Status.SUPERVISOR_INFO_CAN_FLY
        ):
            raise RuntimeError(f"{name} 已 Arm 但 supervisor 不允许飞行")
        if require_armed is False:
            if is_armed:
                raise RuntimeError(f"{name} 起飞前已经 Arm")
            if not supervisor & Status.SUPERVISOR_INFO_CAN_BE_ARMED:
                raise RuntimeError(f"{name} 当前不允许 Arm")
        if int(status.get("pm_state", -1)) == Status.PM_STATE_LOW_POWER:
            warnings.append(
                f"{name} 报告 LOW_POWER（{float(status['battery']):.3f} V），"
                "按本实验策略只记录、不因固定电压阈值中止"
            )
        snapshots[name] = status
    return snapshots, warnings


def pairwise_horizontal_distances(positions) -> dict[tuple[str, str], float]:
    values = {}
    for first, second in combinations(positions, 2):
        first_position = positions[first]
        second_position = positions[second]
        values[(first, second)] = hypot(
            first_position[0] - second_position[0],
            first_position[1] - second_position[1],
        )
    return values


def formation_offsets(positions) -> dict[str, np.ndarray]:
    names = tuple(positions)
    values = np.asarray([positions[name] for name in names], dtype=float)
    centroid = np.mean(values, axis=0)
    return {name: values[index] - centroid for index, name in enumerate(names)}


def maximum_formation_error(positions, reference_offsets) -> float:
    names = tuple(reference_offsets)
    values = np.asarray([positions[name] for name in names], dtype=float)
    centroid = np.mean(values, axis=0)
    errors = [
        np.linalg.norm((values[index] - centroid) - reference_offsets[name])
        for index, name in enumerate(names)
    ]
    return float(max(errors))


class WarningThrottle:
    def __init__(self, repeat_period_s: float = 2.0) -> None:
        self.repeat_period_s = float(repeat_period_s)
        self._last: dict[str, float] = {}

    def show(self, key: str, message: str) -> None:
        now = time.monotonic()
        if now - self._last.get(key, -1.0e9) >= self.repeat_period_s:
            print("警告：" + message)
            self._last[key] = now
