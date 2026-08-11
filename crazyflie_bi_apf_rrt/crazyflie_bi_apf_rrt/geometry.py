"""Geometry primitives for the paper-inspired obstacle missions.

The paper plans only in :math:`x-y`.  This module keeps that model explicit:
an obstacle participates in planning only when the configured flight-height
plane intersects its (optionally inflated) three-dimensional box.  Collision
tests in that plane use the exact oriented rectangular footprint.

``margin_m`` is a conservative Minkowski-style expansion applied to every box
face.  It is normally the sum of vehicle radius, tracking uncertainty, and a
mission safety allowance.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable, Optional, Sequence

import numpy as np


_EPS = 1.0e-12


class GeometryError(ValueError):
    """Raised when a requested geometric construction is not safe/defined."""


def _finite_vector(
    value: Sequence[float], length: int, label: str
) -> np.ndarray:
    result = np.asarray(value, dtype=float)
    if result.shape != (length,):
        raise GeometryError(
            f"{label} must have shape ({length},), got {result.shape}"
        )
    if not np.all(np.isfinite(result)):
        raise GeometryError(f"{label} must contain only finite values")
    result = result.copy()
    result.flags.writeable = False
    return result


def _nonnegative(value: float, label: str) -> float:
    result = float(value)
    if not np.isfinite(result) or result < 0.0:
        raise GeometryError(f"{label} must be a finite non-negative value")
    return result


@dataclass(frozen=True, eq=False)
class BoxObstacle:
    """A static 3-D oriented box with yaw-only orientation.

    Args:
        center: Geometric box center ``[x, y, z]`` in the world frame, metres.
        size: Full box dimensions ``[size_x, size_y, size_z]``, metres.
        yaw: Rotation about world +z, radians.
        name: Optional rigid-body/configuration name for diagnostics.

    A motion-capture rigid-body origin is not necessarily the geometric centre.
    The mission layer must apply its calibrated body-frame centre offset before
    constructing this object.
    """

    center: Sequence[float]
    size: Sequence[float]
    yaw: float = 0.0
    name: str = "obstacle"

    def __post_init__(self) -> None:
        center = _finite_vector(self.center, 3, "center")
        size = _finite_vector(self.size, 3, "size")
        if np.any(size <= 0.0):
            raise GeometryError("size values must all be greater than zero")
        yaw = float(self.yaw)
        if not np.isfinite(yaw):
            raise GeometryError("yaw must be finite")
        object.__setattr__(self, "center", center)
        object.__setattr__(self, "size", size)
        object.__setattr__(self, "yaw", yaw)
        object.__setattr__(self, "name", str(self.name))

    @property
    def half_size(self) -> np.ndarray:
        """Return immutable half-dimensions in the box body frame."""

        result = self.size * 0.5
        result.flags.writeable = False
        return result

    @property
    def rotation_xy(self) -> np.ndarray:
        """Return the body-to-world two-dimensional rotation matrix."""

        cosine = float(np.cos(self.yaw))
        sine = float(np.sin(self.yaw))
        return np.asarray([[cosine, -sine], [sine, cosine]])

    def active_at_height(
        self, flight_height_m: float, margin_m: float = 0.0
    ) -> bool:
        """Whether the inflated box intersects a fixed world-z flight plane."""

        height = float(flight_height_m)
        if not np.isfinite(height):
            raise GeometryError("flight_height_m must be finite")
        margin = _nonnegative(margin_m, "margin_m")
        half_z = float(self.half_size[2]) + margin
        return bool(abs(height - float(self.center[2])) <= half_z + _EPS)

    def vertical_intersects(self, z: float, margin: float = 0.0) -> bool:
        """Mission-facing alias for :meth:`active_at_height`."""

        return self.active_at_height(z, margin)

    def world_to_local_xy(self, point_xy: Sequence[float]) -> np.ndarray:
        """Transform a world-frame point to the centred box body frame."""

        point = _finite_vector(point_xy, 2, "point_xy")
        return self.rotation_xy.T @ (point - self.center[:2])

    def local_to_world_xy(self, point_xy: Sequence[float]) -> np.ndarray:
        """Transform a centred box-body-frame point to the world frame."""

        point = _finite_vector(point_xy, 2, "point_xy")
        return self.center[:2] + self.rotation_xy @ point

    def contains_xy(
        self,
        point_xy: Sequence[float],
        flight_height_m: float,
        margin_m: float = 0.0,
    ) -> bool:
        """Test collision of a point with the inflated footprint.

        Boundary contact counts as a collision.
        """

        margin = _nonnegative(margin_m, "margin_m")
        if not self.active_at_height(flight_height_m, margin):
            return False
        local = self.world_to_local_xy(point_xy)
        half_xy = self.half_size[:2] + margin
        return bool(np.all(np.abs(local) <= half_xy + _EPS))

    def segment_intersection_interval_xy(
        self,
        start_xy: Sequence[float],
        end_xy: Sequence[float],
        flight_height_m: float,
        margin_m: float = 0.0,
    ) -> Optional[tuple[float, float]]:
        """Return the closed segment's entry/exit parameters, or ``None``.

        The returned interval uses ``p(t) = start + t * (end - start)`` with
        ``0 <= t <= 1``.  Endpoints and zero-length segments are handled.
        """

        margin = _nonnegative(margin_m, "margin_m")
        if not self.active_at_height(flight_height_m, margin):
            return None
        start = self.world_to_local_xy(start_xy)
        end = self.world_to_local_xy(end_xy)
        delta = end - start
        half_xy = self.half_size[:2] + margin

        t_enter = 0.0
        t_exit = 1.0
        for axis in range(2):
            lower = -float(half_xy[axis])
            upper = float(half_xy[axis])
            origin = float(start[axis])
            direction = float(delta[axis])
            if abs(direction) <= _EPS:
                if origin < lower - _EPS or origin > upper + _EPS:
                    return None
                continue
            first = (lower - origin) / direction
            second = (upper - origin) / direction
            if first > second:
                first, second = second, first
            t_enter = max(t_enter, first)
            t_exit = min(t_exit, second)
            if t_enter > t_exit + _EPS:
                return None

        if t_exit < -_EPS or t_enter > 1.0 + _EPS:
            return None
        return max(0.0, t_enter), min(1.0, t_exit)

    def segment_intersects_xy(
        self,
        start_xy: Sequence[float],
        end_xy: Sequence[float],
        flight_height_m: float,
        margin_m: float = 0.0,
    ) -> bool:
        """Test a closed line segment against the inflated footprint."""

        return self.segment_intersection_interval_xy(
            start_xy, end_xy, flight_height_m, margin_m
        ) is not None

    def segment_collides(
        self,
        p0_xy: Sequence[float],
        p1_xy: Sequence[float],
        z: float,
        margin: float = 0.0,
    ) -> bool:
        """Mission-facing alias with concise argument names."""

        return self.segment_intersects_xy(p0_xy, p1_xy, z, margin)

    def signed_distance_and_direction_xy(
        self,
        point_xy: Sequence[float],
        margin: float = 0.0,
        *,
        flight_height_m: Optional[float] = None,
    ) -> tuple[float, np.ndarray]:
        """Return footprint signed distance and deterministic outward direction.

        Distance is positive outside, zero on the boundary, and negative
        inside. Direction points from the closest obstacle surface toward the
        query. For an interior point it points toward the closest exit face. At
        symmetric degenerate points (for example the exact centre) +local-x is
        chosen deterministically. If ``flight_height_m`` is supplied and the
        obstacle is inactive at that height, ``(inf, [0, 0])`` is returned.
        """

        margin = _nonnegative(margin, "margin")
        if (
            flight_height_m is not None
            and not self.active_at_height(flight_height_m, margin)
        ):
            return float("inf"), np.zeros(2)

        local = self.world_to_local_xy(point_xy)
        half_xy = self.half_size[:2] + margin
        q = np.abs(local) - half_xy
        outside = np.maximum(q, 0.0)
        outside_distance = float(np.linalg.norm(outside))
        inside_distance = min(float(np.max(q)), 0.0)
        signed_distance = outside_distance + inside_distance

        closest = np.clip(local, -half_xy, half_xy)
        local_delta = local - closest
        delta_norm = float(np.linalg.norm(local_delta))
        if delta_norm > _EPS:
            local_direction = local_delta / delta_norm
        else:
            # Boundary/interior: use the closest face. np.argmin gives a
            # deterministic local-x tie-break.
            face_clearance = half_xy - np.abs(local)
            axis = int(np.argmin(face_clearance))
            sign = 1.0 if local[axis] >= 0.0 else -1.0
            local_direction = np.zeros(2)
            local_direction[axis] = sign

        world_direction = self.rotation_xy @ local_direction
        world_direction /= max(float(np.linalg.norm(world_direction)), _EPS)
        return signed_distance, world_direction

    def signed_distance_xy(
        self,
        point_xy: Sequence[float],
        margin: float = 0.0,
        *,
        flight_height_m: Optional[float] = None,
    ) -> float:
        """Return only the signed footprint distance."""

        return self.signed_distance_and_direction_xy(
            point_xy, margin, flight_height_m=flight_height_m
        )[0]

    def repulsion_direction_xy(
        self,
        point_xy: Sequence[float],
        margin: float = 0.0,
        *,
        flight_height_m: Optional[float] = None,
    ) -> np.ndarray:
        """Return only the deterministic outward unit direction."""

        return self.signed_distance_and_direction_xy(
            point_xy, margin, flight_height_m=flight_height_m
        )[1]

    def support_radius_xy(
        self, direction_xy: Sequence[float], margin_m: float = 0.0
    ) -> float:
        """Projected centre-to-support distance along a world XY direction."""

        direction = _finite_vector(direction_xy, 2, "direction_xy")
        norm = float(np.linalg.norm(direction))
        if norm <= _EPS:
            raise GeometryError("direction_xy must be non-zero")
        margin = _nonnegative(margin_m, "margin_m")
        local_direction = self.rotation_xy.T @ (direction / norm)
        half_xy = self.half_size[:2] + margin
        return float(np.dot(np.abs(local_direction), half_xy))

    def vertices_xy(self, margin_m: float = 0.0) -> np.ndarray:
        """Return inflated footprint vertices in counter-clockwise order."""

        margin = _nonnegative(margin_m, "margin_m")
        half_x, half_y = self.half_size[:2] + margin
        local_vertices = np.asarray(
            [
                [-half_x, -half_y],
                [half_x, -half_y],
                [half_x, half_y],
                [-half_x, half_y],
            ]
        )
        return self.center[:2] + local_vertices @ self.rotation_xy.T


@dataclass(frozen=True)
class PathIntersection:
    """First intersection metadata for a directed XY segment."""

    obstacle: BoxObstacle
    t_enter: float
    t_exit: float
    point_xy: np.ndarray


def _obstacle_tuple(
    obstacles: BoxObstacle | Iterable[BoxObstacle],
) -> tuple[BoxObstacle, ...]:
    if isinstance(obstacles, BoxObstacle):
        return (obstacles,)
    try:
        result = tuple(obstacles)
    except TypeError as error:
        raise GeometryError(
            "obstacles must be a BoxObstacle or iterable"
        ) from error
    if not all(isinstance(obstacle, BoxObstacle) for obstacle in result):
        raise GeometryError("obstacles must contain only BoxObstacle values")
    return result


def first_path_intersection(
    start_xy: Sequence[float],
    goal_xy: Sequence[float],
    obstacles: BoxObstacle | Iterable[BoxObstacle],
    flight_height_m: float,
    margin_m: float = 0.0,
) -> Optional[PathIntersection]:
    """Find the first inflated obstacle on the start-to-goal segment."""

    start = _finite_vector(start_xy, 2, "start_xy")
    goal = _finite_vector(goal_xy, 2, "goal_xy")
    margin = _nonnegative(margin_m, "margin_m")
    best: Optional[PathIntersection] = None
    for obstacle in _obstacle_tuple(obstacles):
        interval = obstacle.segment_intersection_interval_xy(
            start, goal, flight_height_m, margin
        )
        if interval is None:
            continue
        t_enter, t_exit = interval
        if best is None or t_enter < best.t_enter - _EPS:
            point = start + t_enter * (goal - start)
            point.flags.writeable = False
            best = PathIntersection(obstacle, t_enter, t_exit, point)
    return best


def first_staging_point(
    start_xy: Sequence[float],
    goal_xy: Sequence[float],
    obstacles: BoxObstacle | Iterable[BoxObstacle],
    flight_height_m: float,
    margin: float,
    extra_standoff: float,
) -> Optional[np.ndarray]:
    """Return a safe point before the first obstacle along a directed segment.

    ``margin`` inflates the obstacle/vehicle collision geometry.
    ``extra_standoff`` is an additional surface-to-staging distance. ``None``
    means that the segment reaches the goal without encountering an active
    obstacle. An exception is raised if the start is already colliding or if
    there is not enough pre-obstacle distance to honour the requested
    stand-off.
    """

    start = _finite_vector(start_xy, 2, "start_xy")
    goal = _finite_vector(goal_xy, 2, "goal_xy")
    margin = _nonnegative(margin, "margin")
    stand_off = float(extra_standoff)
    if not np.isfinite(stand_off) or stand_off <= 0.0:
        raise GeometryError(
            "extra_standoff must be finite and greater than zero"
        )

    delta = goal - start
    length = float(np.linalg.norm(delta))
    if length <= _EPS:
        raise GeometryError("start_xy and goal_xy must be different")
    obstacle_list = _obstacle_tuple(obstacles)
    hit = first_path_intersection(
        start, goal, obstacle_list, flight_height_m, margin
    )
    if hit is None:
        return None
    distance_to_hit = hit.t_enter * length
    if distance_to_hit <= _EPS:
        raise GeometryError("start_xy is on or inside an inflated obstacle")
    if distance_to_hit + _EPS < stand_off:
        raise GeometryError(
            "insufficient pre-obstacle distance for extra_standoff"
        )

    staging = start + ((distance_to_hit - stand_off) / length) * delta
    if any(
        obstacle.contains_xy(staging, flight_height_m, margin)
        for obstacle in obstacle_list
    ):
        raise GeometryError("computed staging point is not collision-free")
    return staging


# Descriptive alias retained for mission-code readability.
staging_point_before_first_obstacle = first_staging_point
