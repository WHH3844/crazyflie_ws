"""Seventh-order transport reference with zero endpoint velocity/acceleration/jerk."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


def smoothstep7(value: float) -> float:
    u = min(1.0, max(0.0, float(value)))
    return 35.0 * u**4 - 84.0 * u**5 + 70.0 * u**6 - 20.0 * u**7


def smoothstep7_derivative(value: float) -> float:
    u = min(1.0, max(0.0, float(value)))
    if u <= 0.0 or u >= 1.0:
        return 0.0
    return 140.0 * u**3 - 420.0 * u**4 + 420.0 * u**5 - 140.0 * u**6


@dataclass(frozen=True)
class TrajectorySample:
    position_m: np.ndarray
    velocity_mps: np.ndarray
    displacement_m: np.ndarray
    progress: float


class Smoothstep7Trajectory:
    def __init__(self, start_position_m, displacement_m, duration_s: float) -> None:
        self.start_position_m = self._vector(start_position_m, "start_position_m")
        self.displacement_m = self._vector(displacement_m, "displacement_m")
        self.duration_s = float(duration_s)
        if not np.isfinite(self.duration_s) or self.duration_s <= 0.0:
            raise ValueError("duration_s must be positive and finite")

    def sample(self, elapsed_s: float) -> TrajectorySample:
        elapsed = min(self.duration_s, max(0.0, float(elapsed_s)))
        normalized = elapsed / self.duration_s
        progress = smoothstep7(normalized)
        progress_rate = smoothstep7_derivative(normalized) / self.duration_s
        displacement = self.displacement_m * progress
        return TrajectorySample(
            position_m=self.start_position_m + displacement,
            velocity_mps=self.displacement_m * progress_rate,
            displacement_m=displacement,
            progress=progress,
        )

    @staticmethod
    def _vector(value, label: str) -> np.ndarray:
        result = np.asarray(value, dtype=float)
        if result.shape != (3,) or not np.all(np.isfinite(result)):
            raise ValueError(f"{label} must contain three finite values")
        return result.copy()

