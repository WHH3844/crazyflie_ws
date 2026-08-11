"""Centroid formation transforms and pre-flight trajectory validation."""

from dataclasses import dataclass
from itertools import combinations
from typing import Dict, Iterable, List, Mapping, Sequence

import numpy as np


class FormationError(RuntimeError):
    """Raised when a formation cannot execute a path safely."""


@dataclass(frozen=True)
class FormationModel:
    """Nominal offsets around a centroid.

    ``heading0`` defines the route direction at which the supplied offsets are
    unchanged.  When rotation is enabled, later offsets are rotated by the
    change in route heading.  ``scale`` implements the paper's affine
    ``H = R diag(s, s)`` transform; scale is always checked against the minimum
    pair separation before flight.
    """

    names: Sequence[str]
    offsets: Mapping[str, np.ndarray]
    heading0: float
    rotate_with_path: bool

    @property
    def radius_xy(self) -> float:
        """Return a conservative circular support radius of the formation."""
        if not self.names:
            return 0.0
        return max(float(np.linalg.norm(self.offsets[name][:2]))
                   for name in self.names)

    def positions(self, centroid, heading: float, scale: float) -> Dict[str, np.ndarray]:
        """Apply translation, optional rotation, and isotropic scaling."""
        center = np.asarray(centroid, dtype=float)
        if center.shape != (3,) or not np.all(np.isfinite(center)):
            raise FormationError('formation centroid must be a finite XYZ vector')
        if not 0.0 < scale <= 1.0:
            raise FormationError('formation scale must be in (0, 1]')
        delta = heading - self.heading0 if self.rotate_with_path else 0.0
        cosine = np.cos(delta)
        sine = np.sin(delta)
        rotation = np.array([[cosine, -sine], [sine, cosine]])
        result = {}
        for name in self.names:
            offset = np.asarray(self.offsets[name], dtype=float).copy()
            offset[:2] = rotation @ (scale * offset[:2])
            # All vehicles share the commanded flight height.  A configured
            # vertical offset would break fixed-height 2-D obstacle planning.
            offset[2] = 0.0
            result[name] = center + offset
        return result


@dataclass(frozen=True)
class FormationPath:
    """Per-centroid-waypoint targets for every selected vehicle."""

    centroids: List[np.ndarray]
    headings: List[float]
    scales: List[float]
    targets: List[Dict[str, np.ndarray]]


def create_formation(
        names: Sequence[str],
        current_positions: Mapping[str, np.ndarray],
        configured_offsets: Mapping[str, np.ndarray],
        initial_heading: float,
        rotate_with_path: bool) -> FormationModel:
    """Create nominal offsets from configuration or measured start poses."""
    if not names:
        raise FormationError('at least one robot is required')
    missing_positions = set(names).difference(current_positions)
    if missing_positions:
        raise FormationError(
            f'missing start positions for {sorted(missing_positions)}')

    if configured_offsets:
        missing = set(names).difference(configured_offsets)
        extra = set(configured_offsets).difference(names)
        if missing or extra:
            raise FormationError(
                'formation.offsets_xyz keys must exactly match selected robots; '
                f'missing={sorted(missing)}, extra={sorted(extra)}')
        offsets = {
            name: np.asarray(configured_offsets[name], dtype=float).copy()
            for name in names
        }
        mean = np.mean([offsets[name] for name in names], axis=0)
        if np.linalg.norm(mean[:2]) > 1e-3:
            raise FormationError(
                'configured formation offsets must have an XY centroid of zero')
    else:
        center = np.mean(
            [np.asarray(current_positions[name], dtype=float) for name in names],
            axis=0,
        )
        offsets = {
            name: np.asarray(current_positions[name], dtype=float) - center
            for name in names
        }
    for offset in offsets.values():
        offset[2] = 0.0

    return FormationModel(
        names=tuple(names),
        offsets=offsets,
        heading0=float(initial_heading),
        rotate_with_path=rotate_with_path,
    )


def path_headings(points: Sequence[np.ndarray], fallback: float = 0.0) -> List[float]:
    """Compute stable tangent headings for a polyline."""
    if not points:
        return []
    if len(points) == 1:
        return [float(fallback)]
    headings = []
    previous = float(fallback)
    for index in range(len(points)):
        if index == 0:
            delta = np.asarray(points[1])[:2] - np.asarray(points[0])[:2]
        elif index == len(points) - 1:
            delta = np.asarray(points[-1])[:2] - np.asarray(points[-2])[:2]
        else:
            delta = np.asarray(points[index + 1])[:2] - np.asarray(points[index - 1])[:2]
        if np.linalg.norm(delta) > 1e-9:
            previous = float(np.arctan2(delta[1], delta[0]))
        headings.append(previous)
    return headings


def _adaptive_scale(
        point: np.ndarray,
        obstacles: Iterable,
        flight_z: float,
        influence_distance: float,
        min_scale: float) -> float:
    distances = []
    for obstacle in obstacles:
        if obstacle.vertical_intersects(flight_z, 0.0):
            distances.append(obstacle.signed_distance_xy(point[:2], margin=0.0))
    if not distances:
        return 1.0
    # Corrects the direction of the paper's printed scale condition: close to
    # an obstacle compresses; sufficiently far away restores nominal scale.
    return float(np.clip(min(distances) / influence_distance, min_scale, 1.0))


def build_formation_path(
        center_points: Sequence[np.ndarray],
        model: FormationModel,
        obstacles: Iterable,
        adaptive: bool,
        min_scale: float,
        influence_distance: float) -> FormationPath:
    """Turn a centroid path into synchronized absolute vehicle targets."""
    if not center_points:
        raise FormationError('centroid path is empty')
    centroids = [np.asarray(point, dtype=float).copy() for point in center_points]
    headings = path_headings(centroids, model.heading0)
    scales = []
    targets = []
    for center, heading in zip(centroids, headings):
        scale = 1.0
        if adaptive:
            scale = _adaptive_scale(
                center,
                obstacles,
                float(center[2]),
                influence_distance,
                min_scale,
            )
        scales.append(scale)
        targets.append(model.positions(center, heading, scale))
    return FormationPath(centroids, headings, scales, targets)


def _minimum_relative_distance(a0, a1, b0, b1) -> float:
    relative0 = np.asarray(a0, dtype=float) - np.asarray(b0, dtype=float)
    velocity = ((np.asarray(a1, dtype=float) - np.asarray(a0, dtype=float)) -
                (np.asarray(b1, dtype=float) - np.asarray(b0, dtype=float)))
    denominator = float(np.dot(velocity, velocity))
    time = 0.0
    if denominator > 1e-12:
        time = float(np.clip(-np.dot(relative0, velocity) / denominator, 0.0, 1.0))
    return float(np.linalg.norm(relative0 + time * velocity))


def validate_formation_path(
        path: FormationPath,
        obstacles: Iterable,
        obstacle_margin: float,
        min_pair_distance: float,
        workspace_min: np.ndarray,
        workspace_max: np.ndarray) -> None:
    """Check every endpoint and swept straight segment before takeoff."""
    obstacle_list = list(obstacles)
    names = tuple(path.targets[0])
    for index, targets in enumerate(path.targets):
        if set(targets) != set(names):
            raise FormationError('robot set changes along formation path')
        for name, point in targets.items():
            if np.any(point < workspace_min) or np.any(point > workspace_max):
                raise FormationError(
                    f'{name} waypoint {index} lies outside the workspace: '
                    f'{point.tolist()}')
            for obstacle in obstacle_list:
                if obstacle.vertical_intersects(point[2], obstacle_margin) and \
                        obstacle.signed_distance_xy(
                            point[:2], margin=obstacle_margin) <= 0.0:
                    raise FormationError(
                        f'{name} waypoint {index} intersects {obstacle.name}')
        for first, second in combinations(names, 2):
            distance = float(np.linalg.norm(
                targets[first] - targets[second]))
            if distance < min_pair_distance - 1e-9:
                raise FormationError(
                    f'{first}/{second} separation at waypoint {index} is '
                    f'{distance:.3f} m, below {min_pair_distance:.3f} m')

    for index in range(len(path.targets) - 1):
        start_targets = path.targets[index]
        end_targets = path.targets[index + 1]
        for name in names:
            start = start_targets[name]
            end = end_targets[name]
            for obstacle in obstacle_list:
                if obstacle.segment_collides(
                        start[:2], end[:2], float(start[2]), obstacle_margin):
                    raise FormationError(
                        f'{name} segment {index}->{index + 1} intersects '
                        f'{obstacle.name}')
        for first, second in combinations(names, 2):
            distance = _minimum_relative_distance(
                start_targets[first], end_targets[first],
                start_targets[second], end_targets[second],
            )
            if distance < min_pair_distance - 1e-9:
                raise FormationError(
                    f'{first}/{second} swept separation on segment {index} is '
                    f'{distance:.3f} m, below {min_pair_distance:.3f} m')
