"""Deterministic, safety-checked paper-inspired BI-APF-RRT-Connect planner.

This is deliberately an engineering interpretation rather than a claim of an
exact paper reproduction.  The paper omits its steering law and numerical
parameters, and two printed conditions for stochastic repulsion/scaling appear
reversed.  Here repulsion is active *near* an obstacle and random perturbation
is used only when the potential direction degenerates or an extension is
trapped.  A collision-preserving line-of-sight shortcut replaces an unchecked
B-spline: every resulting segment is checked again before it is returned.

Planning is two-dimensional at a fixed flight height.  ``BoxObstacle`` performs
the z-plane gating and exact yaw-oriented footprint collision tests.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Iterable, Mapping, Optional, Sequence

import numpy as np

from .geometry import BoxObstacle, GeometryError


_EPS = 1.0e-12


class PlanningError(ValueError):
    """Raised for an invalid planner configuration or utility input."""


def _point_xy(value: Sequence[float], label: str) -> np.ndarray:
    result = np.asarray(value, dtype=float)
    if result.shape != (2,):
        raise PlanningError(
            f"{label} must have shape (2,), got {result.shape}"
        )
    if not np.all(np.isfinite(result)):
        raise PlanningError(f"{label} must contain only finite values")
    return result.copy()


def _path_xy(
    value: Sequence[Sequence[float]], label: str = "path_xy"
) -> np.ndarray:
    result = np.asarray(value, dtype=float)
    if result.ndim != 2 or result.shape[1:] != (2,):
        raise PlanningError(
            f"{label} must have shape (N, 2), got {result.shape}"
        )
    if not np.all(np.isfinite(result)):
        raise PlanningError(f"{label} must contain only finite values")
    return result.copy()


def _positive(value: float, label: str) -> float:
    result = float(value)
    if not np.isfinite(result) or result <= 0.0:
        raise PlanningError(f"{label} must be finite and greater than zero")
    return result


def _nonnegative(value: float, label: str) -> float:
    result = float(value)
    if not np.isfinite(result) or result < 0.0:
        raise PlanningError(f"{label} must be finite and non-negative")
    return result


@dataclass(frozen=True)
class PlannerConfig:
    """Configuration for :class:`BiApfRrtConnectPlanner`.

    ``bounds_xy`` is ``(x_min, x_max, y_min, y_max)`` in metres.  Obstacles are
    expanded by ``clearance_m`` during all point and segment checks.
    """

    bounds_xy: Sequence[float] = (-5.0, 5.0, -5.0, 5.0)
    step_size_m: float = 0.25
    connect_distance_m: float = 0.30
    goal_bias: float = 0.20
    max_iterations: int = 3000
    clearance_m: float = 0.20
    apf_influence_m: float = 0.80
    apf_attraction_gain: float = 1.0
    apf_repulsion_gain: float = 0.35
    apf_max_repulsion: float = 2.0
    perturbation_gain: float = 0.40
    connect_max_steps: int = 1000
    enable_shortcut: bool = True
    shortcut_iterations: int = 150
    densify_spacing_m: float = 0.20
    random_seed: int = 7

    @classmethod
    def from_mapping(cls, values: Mapping[str, object]) -> "PlannerConfig":
        """Build from a YAML-derived mapping, with a few readable aliases."""

        aliases = {
            "bounds": "bounds_xy",
            "step_size": "step_size_m",
            "connect_distance": "connect_distance_m",
            "clearance": "clearance_m",
            "apf_influence": "apf_influence_m",
            "attraction_gain": "apf_attraction_gain",
            "repulsion_gain": "apf_repulsion_gain",
            "repulsion_distance_m": "apf_influence_m",
            "random_force_gain": "perturbation_gain",
            "waypoint_spacing_m": "densify_spacing_m",
            "waypoint_spacing": "densify_spacing_m",
            "seed": "random_seed",
            "max_iter": "max_iterations",
        }
        translated = {
            aliases.get(str(key), str(key)): value
            for key, value in values.items()
        }
        return cls(**translated)

    def __post_init__(self) -> None:
        bounds = np.asarray(self.bounds_xy, dtype=float)
        if bounds.shape != (4,) or not np.all(np.isfinite(bounds)):
            raise PlanningError(
                "bounds_xy must contain finite (x_min, x_max, y_min, y_max)"
            )
        if bounds[0] >= bounds[1] or bounds[2] >= bounds[3]:
            raise PlanningError("bounds_xy minima must be less than maxima")
        object.__setattr__(self, "bounds_xy", tuple(float(v) for v in bounds))
        object.__setattr__(
            self, "step_size_m", _positive(self.step_size_m, "step_size_m")
        )
        object.__setattr__(
            self,
            "connect_distance_m",
            _positive(self.connect_distance_m, "connect_distance_m"),
        )
        goal_bias = float(self.goal_bias)
        if not np.isfinite(goal_bias) or not 0.0 <= goal_bias <= 1.0:
            raise PlanningError("goal_bias must be finite and in [0, 1]")
        object.__setattr__(self, "goal_bias", goal_bias)
        if (
            int(self.max_iterations) != self.max_iterations
            or self.max_iterations <= 0
        ):
            raise PlanningError("max_iterations must be a positive integer")
        object.__setattr__(self, "max_iterations", int(self.max_iterations))
        object.__setattr__(
            self, "clearance_m", _nonnegative(self.clearance_m, "clearance_m")
        )
        object.__setattr__(
            self,
            "apf_influence_m",
            _positive(self.apf_influence_m, "apf_influence_m"),
        )
        object.__setattr__(
            self,
            "apf_attraction_gain",
            _nonnegative(self.apf_attraction_gain, "apf_attraction_gain"),
        )
        object.__setattr__(
            self,
            "apf_repulsion_gain",
            _nonnegative(self.apf_repulsion_gain, "apf_repulsion_gain"),
        )
        object.__setattr__(
            self,
            "apf_max_repulsion",
            _positive(self.apf_max_repulsion, "apf_max_repulsion"),
        )
        object.__setattr__(
            self,
            "perturbation_gain",
            _nonnegative(self.perturbation_gain, "perturbation_gain"),
        )
        if (
            int(self.connect_max_steps) != self.connect_max_steps
            or self.connect_max_steps <= 0
        ):
            raise PlanningError("connect_max_steps must be a positive integer")
        object.__setattr__(
            self, "connect_max_steps", int(self.connect_max_steps)
        )
        object.__setattr__(self, "enable_shortcut", bool(self.enable_shortcut))
        if (
            int(self.shortcut_iterations) != self.shortcut_iterations
            or self.shortcut_iterations < 0
        ):
            raise PlanningError(
                "shortcut_iterations must be a non-negative integer"
            )
        object.__setattr__(
            self, "shortcut_iterations", int(self.shortcut_iterations)
        )
        object.__setattr__(
            self,
            "densify_spacing_m",
            _positive(self.densify_spacing_m, "densify_spacing_m"),
        )
        if isinstance(self.random_seed, bool):
            raise PlanningError("random_seed must be an integer")
        try:
            seed = int(self.random_seed)
        except (TypeError, ValueError, OverflowError) as error:
            raise PlanningError("random_seed must be an integer") from error
        if seed != self.random_seed:
            raise PlanningError("random_seed must be an integer")
        object.__setattr__(self, "random_seed", seed)


@dataclass(frozen=True)
class PlanResult:
    """Planner outcome; failures never contain a partial path."""

    success: bool
    path_xy: np.ndarray
    reason: str
    iterations: int
    min_clearance_m: float
    used_smoothing: bool
    raw_waypoint_count: int = 0

    def __post_init__(self) -> None:
        path = _path_xy(self.path_xy)
        path.flags.writeable = False
        object.__setattr__(self, "path_xy", path)
        object.__setattr__(self, "success", bool(self.success))
        object.__setattr__(self, "reason", str(self.reason))
        object.__setattr__(self, "iterations", int(self.iterations))
        object.__setattr__(
            self, "min_clearance_m", float(self.min_clearance_m)
        )
        object.__setattr__(
            self, "used_smoothing", bool(self.used_smoothing)
        )
        object.__setattr__(
            self, "raw_waypoint_count", int(self.raw_waypoint_count)
        )
        if not self.success and path.shape[0] != 0:
            raise PlanningError(
                "a failed PlanResult must not contain a partial path"
            )

    @property
    def path(self) -> np.ndarray:
        """Short alias convenient for mission code."""

        return self.path_xy


def point_in_bounds(
    point_xy: Sequence[float], bounds_xy: Sequence[float]
) -> bool:
    """Return whether a point lies in the closed rectangular workspace."""

    point = _point_xy(point_xy, "point_xy")
    bounds = np.asarray(bounds_xy, dtype=float)
    if bounds.shape != (4,) or not np.all(np.isfinite(bounds)):
        raise PlanningError("bounds_xy must have four finite values")
    return bool(
        bounds[0] - _EPS <= point[0] <= bounds[1] + _EPS
        and bounds[2] - _EPS <= point[1] <= bounds[3] + _EPS
    )


def point_is_collision_free(
    point_xy: Sequence[float],
    obstacles: Iterable[BoxObstacle],
    flight_height_m: float,
    clearance_m: float,
) -> bool:
    """Return whether a point avoids every active inflated obstacle."""

    point = _point_xy(point_xy, "point_xy")
    clearance = _nonnegative(clearance_m, "clearance_m")
    return not any(
        obstacle.contains_xy(point, flight_height_m, clearance)
        for obstacle in obstacles
    )


def segment_is_collision_free(
    start_xy: Sequence[float],
    end_xy: Sequence[float],
    obstacles: Iterable[BoxObstacle],
    flight_height_m: float,
    clearance_m: float,
) -> bool:
    """Return whether a closed segment avoids every inflated footprint."""

    start = _point_xy(start_xy, "start_xy")
    end = _point_xy(end_xy, "end_xy")
    clearance = _nonnegative(clearance_m, "clearance_m")
    return not any(
        obstacle.segment_intersects_xy(start, end, flight_height_m, clearance)
        for obstacle in obstacles
    )


def path_is_collision_free(
    path_xy: Sequence[Sequence[float]],
    obstacles: Iterable[BoxObstacle],
    flight_height_m: float,
    clearance_m: float,
) -> bool:
    """Recheck every point/segment of a path."""

    path = _path_xy(path_xy)
    if path.shape[0] == 0:
        return False
    obstacle_list = tuple(obstacles)
    if not all(
        point_is_collision_free(
            point, obstacle_list, flight_height_m, clearance_m
        )
        for point in path
    ):
        return False
    return all(
        segment_is_collision_free(
            start, end, obstacle_list, flight_height_m, clearance_m
        )
        for start, end in zip(path[:-1], path[1:])
    )


def densify_path(
    path_xy: Sequence[Sequence[float]], max_spacing_m: float
) -> np.ndarray:
    """Subdivide path segments while preserving the exact endpoints."""

    path = _path_xy(path_xy)
    spacing = _positive(max_spacing_m, "max_spacing_m")
    if path.shape[0] <= 1:
        return path

    dense = [path[0].copy()]
    for start, end in zip(path[:-1], path[1:]):
        distance = float(np.linalg.norm(end - start))
        if distance <= _EPS:
            continue
        subdivisions = max(1, int(np.ceil(distance / spacing)))
        for index in range(1, subdivisions + 1):
            dense.append(start + (index / subdivisions) * (end - start))
    if len(dense) == 1:
        dense.append(path[-1].copy())
    result = np.asarray(dense)
    result[0] = path[0]
    result[-1] = path[-1]
    return result


def shortcut_path(
    path_xy: Sequence[Sequence[float]],
    obstacles: Iterable[BoxObstacle],
    flight_height_m: float,
    clearance_m: float,
    iterations: int = 0,
    rng: Optional[np.random.Generator] = None,
) -> np.ndarray:
    """Remove waypoints using only revalidated visible segments.

    Optional seeded random attempts run before a deterministic greedy pass.
    """

    path = _path_xy(path_xy)
    if path.shape[0] <= 2:
        return path
    obstacle_list = tuple(obstacles)
    if int(iterations) != iterations or iterations < 0:
        raise PlanningError("iterations must be a non-negative integer")
    working = path.copy()
    generator = rng if rng is not None else np.random.default_rng(0)
    for _ in range(int(iterations)):
        if working.shape[0] <= 2:
            break
        first, second = sorted(
            int(index)
            for index in generator.integers(0, working.shape[0], size=2)
        )
        if second <= first + 1:
            continue
        if segment_is_collision_free(
            working[first],
            working[second],
            obstacle_list,
            flight_height_m,
            clearance_m,
        ):
            working = np.vstack(
                (working[: first + 1], working[second:])
            )

    shortened = [working[0].copy()]
    current = 0
    while current < working.shape[0] - 1:
        selected = current + 1
        for candidate in range(working.shape[0] - 1, current, -1):
            if segment_is_collision_free(
                working[current],
                working[candidate],
                obstacle_list,
                flight_height_m,
                clearance_m,
            ):
                selected = candidate
                break
        shortened.append(working[selected].copy())
        current = selected
    return np.asarray(shortened)


def minimum_path_clearance(
    path_xy: Sequence[Sequence[float]],
    obstacles: Iterable[BoxObstacle],
    flight_height_m: float,
    sample_spacing_m: float = 0.05,
) -> float:
    """Estimate minimum physical-box clearance by dense path sampling."""

    path = densify_path(path_xy, sample_spacing_m)
    active = tuple(
        obstacle
        for obstacle in obstacles
        if obstacle.active_at_height(flight_height_m, 0.0)
    )
    if not active:
        return float("inf")
    return min(
        obstacle.signed_distance_xy(point, 0.0)
        for point in path
        for obstacle in active
    )


class _Tree:
    def __init__(self, root_xy: np.ndarray, root_is_start: bool) -> None:
        self.nodes = [root_xy.copy()]
        self.parents = [-1]
        self.root_is_start = root_is_start

    def nearest_index(self, point_xy: np.ndarray) -> int:
        nodes = np.asarray(self.nodes)
        distances_sq = np.sum((nodes - point_xy) ** 2, axis=1)
        return int(np.argmin(distances_sq))

    def add(self, point_xy: np.ndarray, parent: int) -> int:
        self.nodes.append(point_xy.copy())
        self.parents.append(parent)
        return len(self.nodes) - 1

    def root_to(self, index: int) -> list[np.ndarray]:
        reverse_path = []
        while index >= 0:
            reverse_path.append(self.nodes[index])
            index = self.parents[index]
        return list(reversed(reverse_path))


@dataclass(frozen=True)
class _ExtendResult:
    status: str
    node_index: Optional[int]


class BiApfRrtConnectPlanner:
    """Goal-biased bidirectional APF-guided RRT-Connect planner."""

    def __init__(self, config: Optional[PlannerConfig] = None) -> None:
        self.config = config if config is not None else PlannerConfig()
        if not isinstance(self.config, PlannerConfig):
            raise PlanningError("config must be a PlannerConfig")

    def plan(
        self,
        start_xy: Sequence[float],
        goal_xy: Sequence[float],
        obstacles: BoxObstacle | Iterable[BoxObstacle],
        flight_z: float,
        margin: Optional[float] = None,
    ) -> PlanResult:
        """Plan a checked XY path.

        ``margin`` optionally overrides ``config.clearance_m`` for this call;
        this is useful when a mission adds a formation support radius at
        runtime.
        """

        if margin is not None:
            try:
                clearance = _nonnegative(margin, "margin")
            except PlanningError as error:
                return self._failure(f"invalid_input: {error}", 0)
            override = replace(self.config, clearance_m=clearance)
            return BiApfRrtConnectPlanner(override).plan(
                start_xy, goal_xy, obstacles, flight_z
            )

        try:
            start = _point_xy(start_xy, "start_xy")
            goal = _point_xy(goal_xy, "goal_xy")
            height = float(flight_z)
            if not np.isfinite(height):
                raise PlanningError("flight_z must be finite")
            if isinstance(obstacles, BoxObstacle):
                obstacle_list = (obstacles,)
            else:
                obstacle_list = tuple(obstacles)
            if not all(
                isinstance(item, BoxObstacle) for item in obstacle_list
            ):
                raise PlanningError(
                    "obstacles must contain only BoxObstacle values"
                )
        except (PlanningError, GeometryError, TypeError) as error:
            return self._failure(f"invalid_input: {error}", 0)

        bounds = self.config.bounds_xy
        if not point_in_bounds(start, bounds):
            return self._failure("start_out_of_bounds", 0)
        if not point_in_bounds(goal, bounds):
            return self._failure("goal_out_of_bounds", 0)
        if not point_is_collision_free(
            start, obstacle_list, height, self.config.clearance_m
        ):
            return self._failure("start_in_collision", 0)
        if not point_is_collision_free(
            goal, obstacle_list, height, self.config.clearance_m
        ):
            return self._failure("goal_in_collision", 0)

        if float(np.linalg.norm(goal - start)) <= _EPS:
            path = start.reshape(1, 2)
            return self._success(
                path,
                "start_equals_goal",
                0,
                False,
                1,
                obstacle_list,
                height,
            )

        # Safe deterministic fast path, important for runtime and tests.
        if segment_is_collision_free(
            start, goal, obstacle_list, height, self.config.clearance_m
        ):
            path = densify_path(
                np.vstack((start, goal)), self.config.densify_spacing_m
            )
            return self._success(
                path, "direct_path", 0, False, 2, obstacle_list, height
            )

        rng = np.random.default_rng(self.config.random_seed)
        tree_a = _Tree(start, root_is_start=True)
        tree_b = _Tree(goal, root_is_start=False)

        for iteration in range(1, self.config.max_iterations + 1):
            sample = self._sample(tree_b.nodes[0], rng)
            extension = self._extend_once(
                tree_a, sample, obstacle_list, height, rng
            )
            if (
                extension.status != "trapped"
                and extension.node_index is not None
            ):
                meeting_target = tree_a.nodes[extension.node_index]
                connection = self._connect(
                    tree_b, meeting_target, obstacle_list, height, rng
                )
                if (
                    connection.status == "reached"
                    and connection.node_index is not None
                ):
                    raw_path = self._join_paths(
                        tree_a,
                        extension.node_index,
                        tree_b,
                        connection.node_index,
                    )
                    result = self._finalize_path(
                        raw_path, obstacle_list, height, iteration, rng
                    )
                    if result is not None:
                        return result
            tree_a, tree_b = tree_b, tree_a

        return self._failure(
            "max_iterations_exceeded", self.config.max_iterations
        )

    def _sample(
        self, opposite_root: np.ndarray, rng: np.random.Generator
    ) -> np.ndarray:
        if float(rng.random()) < self.config.goal_bias:
            return opposite_root.copy()
        x_min, x_max, y_min, y_max = self.config.bounds_xy
        return np.asarray(
            [rng.uniform(x_min, x_max), rng.uniform(y_min, y_max)]
        )

    def _repulsive_force(
        self,
        point_xy: np.ndarray,
        obstacles: tuple[BoxObstacle, ...],
        flight_height_m: float,
    ) -> np.ndarray:
        force = np.zeros(2)
        influence = self.config.apf_influence_m
        for obstacle in obstacles:
            if not obstacle.active_at_height(
                flight_height_m, self.config.clearance_m
            ):
                continue
            distance, outward = obstacle.signed_distance_and_direction_xy(
                point_xy, self.config.clearance_m
            )
            if not np.isfinite(distance) or distance >= influence:
                continue
            safe_distance = max(distance, 1.0e-4)
            magnitude = (1.0 / safe_distance - 1.0 / influence) / (
                safe_distance * safe_distance
            )
            magnitude = min(max(magnitude, 0.0), self.config.apf_max_repulsion)
            force += magnitude * outward
        return force

    def _steering_directions(
        self,
        origin: np.ndarray,
        target: np.ndarray,
        obstacles: tuple[BoxObstacle, ...],
        flight_height_m: float,
        rng: np.random.Generator,
    ) -> list[np.ndarray]:
        delta = target - origin
        distance = float(np.linalg.norm(delta))
        if distance <= _EPS:
            return []
        attractive = delta / distance
        repulsive = self._repulsive_force(origin, obstacles, flight_height_m)
        total = (
            self.config.apf_attraction_gain * attractive
            + self.config.apf_repulsion_gain * repulsive
        )

        directions: list[np.ndarray] = []
        total_norm = float(np.linalg.norm(total))
        if total_norm > _EPS:
            directions.append(total / total_norm)

        # Always retain the ordinary RRT direction for probabilistic coverage.
        aligned = (
            directions
            and float(np.dot(directions[0], attractive)) >= 1.0 - 1.0e-10
        )
        if not aligned:
            directions.append(attractive)

        # Corrected stochastic perturbation: activate on potential degeneracy
        # or after likely trapping, not when safely far from obstacles as the
        # paper's printed inequality would imply.
        perturbation_scale = self.config.perturbation_gain
        if perturbation_scale > 0.0:
            random_vector = rng.normal(size=2)
            random_norm = float(np.linalg.norm(random_vector))
            if random_norm > _EPS:
                perturbed = (
                    attractive
                    + perturbation_scale * random_vector / random_norm
                )
                perturbed_norm = float(np.linalg.norm(perturbed))
                if perturbed_norm > _EPS:
                    directions.append(perturbed / perturbed_norm)
            # Mirroring the perpendicular direction avoids a one-sided trap
            # while remaining deterministic for the configured seed.
            side = 1.0 if float(rng.random()) >= 0.5 else -1.0
            perpendicular = np.asarray([-attractive[1], attractive[0]]) * side
            mixed = attractive + perturbation_scale * perpendicular
            directions.append(mixed / float(np.linalg.norm(mixed)))
        return directions

    def _extend_once(
        self,
        tree: _Tree,
        target: np.ndarray,
        obstacles: tuple[BoxObstacle, ...],
        flight_height_m: float,
        rng: np.random.Generator,
    ) -> _ExtendResult:
        nearest_index = tree.nearest_index(target)
        origin = tree.nodes[nearest_index]
        target_distance = float(np.linalg.norm(target - origin))
        if target_distance <= _EPS:
            return _ExtendResult("reached", nearest_index)

        close_to_target = target_distance <= self.config.step_size_m
        if close_to_target and segment_is_collision_free(
            origin, target, obstacles, flight_height_m,
            self.config.clearance_m
        ):
            return _ExtendResult("reached", tree.add(target, nearest_index))

        for direction in self._steering_directions(
            origin, target, obstacles, flight_height_m, rng
        ):
            candidate = origin + self.config.step_size_m * direction
            if not point_in_bounds(candidate, self.config.bounds_xy):
                continue
            if not point_is_collision_free(
                candidate, obstacles, flight_height_m, self.config.clearance_m
            ):
                continue
            if not segment_is_collision_free(
                origin,
                candidate,
                obstacles,
                flight_height_m,
                self.config.clearance_m,
            ):
                continue
            new_index = tree.add(candidate, nearest_index)
            return _ExtendResult("advanced", new_index)
        return _ExtendResult("trapped", None)

    def _connect(
        self,
        tree: _Tree,
        target: np.ndarray,
        obstacles: tuple[BoxObstacle, ...],
        flight_height_m: float,
        rng: np.random.Generator,
    ) -> _ExtendResult:
        last_result = _ExtendResult("trapped", None)
        previous_distance = float("inf")
        for _ in range(self.config.connect_max_steps):
            nearest_index = tree.nearest_index(target)
            nearest = tree.nodes[nearest_index]
            nearest_distance = float(np.linalg.norm(nearest - target))
            if (
                nearest_distance <= self.config.connect_distance_m
                and segment_is_collision_free(
                    nearest,
                    target,
                    obstacles,
                    flight_height_m,
                    self.config.clearance_m,
                )
            ):
                if nearest_distance <= _EPS:
                    return _ExtendResult("reached", nearest_index)
                return _ExtendResult(
                    "reached", tree.add(target, nearest_index)
                )
            result = self._extend_once(
                tree, target, obstacles, flight_height_m, rng
            )
            if result.status == "trapped" or result.node_index is None:
                return result
            if result.status == "reached":
                return result
            distance = float(
                np.linalg.norm(tree.nodes[result.node_index] - target)
            )
            if distance >= previous_distance - _EPS:
                return result
            previous_distance = distance
            last_result = result
        return last_result

    @staticmethod
    def _join_paths(
        first_tree: _Tree,
        first_index: int,
        second_tree: _Tree,
        second_index: int,
    ) -> np.ndarray:
        first_branch = first_tree.root_to(first_index)
        second_branch = second_tree.root_to(second_index)
        if first_tree.root_is_start:
            start_branch = first_branch
            goal_branch = second_branch
        else:
            start_branch = second_branch
            goal_branch = first_branch
        return np.asarray(start_branch + list(reversed(goal_branch))[1:])

    def _finalize_path(
        self,
        raw_path: np.ndarray,
        obstacles: tuple[BoxObstacle, ...],
        flight_height_m: float,
        iterations: int,
        rng: np.random.Generator,
    ) -> Optional[PlanResult]:
        if not path_is_collision_free(
            raw_path, obstacles, flight_height_m, self.config.clearance_m
        ):
            return None
        raw_count = int(raw_path.shape[0])
        selected = raw_path
        used_smoothing = False
        if self.config.enable_shortcut and self.config.shortcut_iterations > 0:
            candidate = shortcut_path(
                raw_path,
                obstacles,
                flight_height_m,
                self.config.clearance_m,
                self.config.shortcut_iterations,
                rng,
            )
            # Required post-shortcut segment recheck. Fall back to the raw RRT
            # path on any safety discrepancy.
            if path_is_collision_free(
                candidate, obstacles, flight_height_m, self.config.clearance_m
            ):
                selected = candidate
                used_smoothing = candidate.shape[0] < raw_path.shape[0]

        dense = densify_path(selected, self.config.densify_spacing_m)
        if not path_is_collision_free(
            dense, obstacles, flight_height_m, self.config.clearance_m
        ):
            # Densification cannot create a collision, but keeping this hard
            # gate makes future changes fail closed.
            return None
        return self._success(
            dense,
            "rrt_connect_path",
            iterations,
            used_smoothing,
            raw_count,
            obstacles,
            flight_height_m,
        )

    def _success(
        self,
        path_xy: np.ndarray,
        reason: str,
        iterations: int,
        used_smoothing: bool,
        raw_waypoint_count: int,
        obstacles: tuple[BoxObstacle, ...],
        flight_height_m: float,
    ) -> PlanResult:
        clearance = minimum_path_clearance(
            path_xy,
            obstacles,
            flight_height_m,
            sample_spacing_m=min(0.05, self.config.densify_spacing_m),
        )
        return PlanResult(
            success=True,
            path_xy=path_xy,
            reason=reason,
            iterations=iterations,
            min_clearance_m=clearance,
            used_smoothing=used_smoothing,
            raw_waypoint_count=raw_waypoint_count,
        )

    @staticmethod
    def _failure(reason: str, iterations: int) -> PlanResult:
        return PlanResult(
            success=False,
            path_xy=np.empty((0, 2)),
            reason=reason,
            iterations=iterations,
            min_clearance_m=float("nan"),
            used_smoothing=False,
            raw_waypoint_count=0,
        )


# Shorter class name kept as the public default.
BiApfRrtPlanner = BiApfRrtConnectPlanner


def plan_path(
    start_xy: Sequence[float],
    goal_xy: Sequence[float],
    obstacles: BoxObstacle | Iterable[BoxObstacle],
    flight_z: float,
    config: Optional[PlannerConfig] = None,
    margin: Optional[float] = None,
) -> PlanResult:
    """Convenience wrapper used by mission code and standalone dry-runs."""

    return BiApfRrtConnectPlanner(config).plan(
        start_xy, goal_xy, obstacles, flight_z, margin
    )


plan_bi_apf_rrt = plan_path
