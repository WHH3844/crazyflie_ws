"""ROS visualization helpers for obstacles and planned formation paths.

The helpers accept :class:`~.obstacle_source.ResolvedObstacle` instances as
well as duck-typed geometry objects exposing ``center``/``size``/``yaw`` (or
``center_xyz``/``size_xyz``).  This intentionally avoids coupling the mission
visualization to a particular planner geometry implementation.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import re
from typing import (
    Any,
    Dict,
    Iterable,
    List,
    Mapping,
    Optional,
    Sequence,
    Tuple,
)

from .obstacle_source import ResolvedObstacle

try:  # Allow documentation and pure unit tests to import this module sans ROS.
    from geometry_msgs.msg import Point, PoseStamped, TransformStamped
    from nav_msgs.msg import Path
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from tf2_ros import StaticTransformBroadcaster
    from visualization_msgs.msg import Marker, MarkerArray
except ImportError:  # pragma: no cover - depends on the host ROS installation.
    Point = PoseStamped = TransformStamped = Any
    Path = Any
    DurabilityPolicy = QoSProfile = ReliabilityPolicy = Any
    StaticTransformBroadcaster = Any
    Marker = MarkerArray = Any


Vector3 = Tuple[float, float, float]
ColorRGBA = Tuple[float, float, float, float]


# High-contrast, color-blind-friendly hues.  A stable name checksum selects a
# color so planned and measured traces of the same vehicle always match.
_VEHICLE_PALETTE: Tuple[ColorRGBA, ...] = (
    (0.00, 0.45, 0.70, 1.00),
    (0.90, 0.62, 0.00, 1.00),
    (0.00, 0.62, 0.45, 1.00),
    (0.80, 0.47, 0.65, 1.00),
    (0.34, 0.71, 0.91, 1.00),
    (0.84, 0.37, 0.00, 1.00),
    (0.94, 0.89, 0.26, 1.00),
    (0.49, 0.18, 0.56, 1.00),
)


@dataclass(frozen=True)
class _VisualObstacle:
    name: str
    center_xyz: Vector3
    size_xyz: Vector3
    yaw: float


def _finite_vector3(value: Any, field: str) -> Vector3:
    """Convert an array-like xyz field to a finite tuple."""

    if isinstance(value, (str, bytes)):
        raise ValueError(f"{field} must contain exactly three numbers")
    try:
        values = tuple(value)
    except TypeError as exc:
        raise ValueError(
            f"{field} must contain exactly three numbers"
        ) from exc
    if len(values) != 3:
        raise ValueError(f"{field} must contain exactly three numbers")
    result = tuple(float(component) for component in values)
    if not all(math.isfinite(component) for component in result):
        raise ValueError(f"{field} must contain only finite numbers")
    return result  # type: ignore[return-value]


def _attribute(source: Any, names: Sequence[str], default: Any = None) -> Any:
    """Read the first available mapping key or object attribute."""

    for name in names:
        if isinstance(source, Mapping) and name in source:
            return source[name]
        if hasattr(source, name):
            return getattr(source, name)
    return default


def _visual_obstacle(
    source: ResolvedObstacle | Any, fallback_name: str
) -> _VisualObstacle:
    """Normalize a resolved or duck-typed box obstacle for ROS messages."""

    name = str(_attribute(source, ("name",), fallback_name)).strip()
    if not name:
        name = fallback_name
    center = _finite_vector3(
        _attribute(source, ("center_xyz", "center")), "obstacle center"
    )
    size = _finite_vector3(
        _attribute(source, ("size_xyz", "size")), "obstacle size"
    )
    if any(component <= 0.0 for component in size):
        raise ValueError("obstacle size components must be greater than zero")
    yaw = float(_attribute(source, ("yaw",), 0.0))
    if not math.isfinite(yaw):
        raise ValueError("obstacle yaw must be finite")
    return _VisualObstacle(name, center, size, yaw)


def _safe_frame_component(name: str) -> str:
    """Create a deterministic TF-safe component from a mission name."""

    safe = re.sub(r"[^A-Za-z0-9_-]+", "_", name).strip("_")
    return safe or "unnamed"


def _path_points(path: Any) -> Iterable[Any]:
    """Accept an iterable or a planner result with ``path_xy``/``path``."""

    if hasattr(path, "path_xy"):
        return path.path_xy
    if hasattr(path, "path"):
        return path.path
    return path


def _point_xyz(point: Any, flight_height: Optional[float]) -> Vector3:
    """Normalize one 2-D or 3-D waypoint."""

    if hasattr(point, "x") and hasattr(point, "y"):
        values = (point.x, point.y)
        if hasattr(point, "z"):
            values = (point.x, point.y, point.z)
    else:
        try:
            values = tuple(point)
        except TypeError as exc:
            raise ValueError(
                "each waypoint must contain two or three numbers"
            ) from exc

    if len(values) == 2:
        if flight_height is None:
            raise ValueError(
                "flight_height is required for two-dimensional paths"
            )
        values = (values[0], values[1], flight_height)
    if len(values) != 3:
        raise ValueError("each waypoint must contain two or three numbers")
    return _finite_vector3(values, "waypoint")


def _positive(value: Any, field: str) -> float:
    """Return a positive finite visualization scale."""

    result = float(value)
    if not math.isfinite(result) or result <= 0.0:
        raise ValueError(f"{field} must be a positive finite number")
    return result


def _normalise_path(
    path: Any,
    flight_height: Optional[float],
    field: str = "planned path",
) -> List[Vector3]:
    """Convert a supported path representation to a non-empty xyz list."""

    points = [
        _point_xyz(point, flight_height) for point in _path_points(path)
    ]
    if not points:
        raise ValueError(f"{field} must contain at least one waypoint")
    return points


def _normalise_named_paths(
    paths: Mapping[str, Any],
    flight_height: Optional[float],
    field: str,
) -> Tuple[Dict[str, List[Vector3]], Dict[str, str]]:
    """Validate named paths and detect topic-name sanitisation collisions."""

    if not isinstance(paths, Mapping):
        raise ValueError(
            f"{field} must be a mapping of vehicle names to paths"
        )
    normalised: Dict[str, List[Vector3]] = {}
    safe_names: Dict[str, str] = {}
    owners: Dict[str, str] = {}
    for raw_name, path in paths.items():
        name = str(raw_name).strip()
        if not name:
            raise ValueError(f"{field} vehicle names must be non-empty")
        safe = _safe_frame_component(name)
        if safe in owners and owners[safe] != name:
            raise ValueError(
                f"{field} vehicle names {owners[safe]!r} and {name!r} "
                f"both map to ROS component {safe!r}"
            )
        owners[safe] = name
        safe_names[name] = safe
        normalised[name] = _normalise_path(
            path, flight_height, f"{field} for {name}"
        )
    return normalised, safe_names


def _topic_prefix(value: Any, field: str) -> str:
    """Normalise a non-empty ROS topic prefix without a trailing slash."""

    prefix = str(value).strip().rstrip("/")
    if not prefix or prefix == "~":
        raise ValueError(f"{field} must be a non-empty ROS topic prefix")
    return prefix


def _vehicle_color(name: str, alpha: float = 1.0) -> ColorRGBA:
    """Choose a deterministic palette color for a vehicle name."""

    checksum = sum(
        (index + 1) * byte for index, byte in enumerate(name.encode("utf-8"))
    )
    red, green, blue, _ = _VEHICLE_PALETTE[
        checksum % len(_VEHICLE_PALETTE)
    ]
    return red, green, blue, float(alpha)


def _point_message(point: Vector3) -> Any:
    """Create a geometry message from an xyz tuple."""

    message = Point()
    message.x, message.y, message.z = point
    return message


def _set_color(marker: Any, color: ColorRGBA) -> None:
    """Assign an RGBA tuple to a marker."""

    marker.color.r, marker.color.g, marker.color.b, marker.color.a = color


def _path_message(
    waypoints: Sequence[Vector3], stamp: Any, world_frame: str
) -> Any:
    """Build a ``nav_msgs/Path`` with a common timestamp and frame."""

    message = Path()
    message.header.stamp = stamp
    message.header.frame_id = world_frame
    for x, y, z in waypoints:
        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = world_frame
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = z
        pose.pose.orientation.w = 1.0
        message.poses.append(pose)
    return message


class MissionVisualizer:
    """Publish a complete, paper-style formation mission scene.

    Marker and path publishers use reliable, transient-local QoS so RViz may
    start after planning and still receive the latest scene.  Obstacle markers
    and all line/landmark/snapshot markers share one cached ``MarkerArray``;
    each update republishes the complete scene so late subscribers never see
    only half of it.  Actual trajectories are recorded only when one of the
    explicit record/update methods is called; this helper never controls a
    vehicle or changes mission timing.

    Args:
        node: Active ROS 2 node used for publishers, timestamps, and TF.
        world_frame: Common frame for resolved obstacles and paths.
        marker_topic: Topic carrying obstacle and waypoint ``MarkerArray``.
        path_topic: Topic carrying the planned centroid ``nav_msgs/Path``.
        planned_vehicle_path_prefix: Prefix for one planned ``Path`` topic per
            vehicle.
        actual_vehicle_path_prefix: Prefix for one measured ``Path`` topic per
            vehicle.
        max_actual_points: Maximum cached samples in each measured trace.
    """

    def __init__(
        self,
        node: Any,
        world_frame: str = "world",
        marker_topic: str = "/bi_apf_rrt/mission_markers",
        path_topic: str = "/bi_apf_rrt/centroid_path",
        *,
        planned_vehicle_path_prefix: str = "/bi_apf_rrt/planned_paths",
        actual_vehicle_path_prefix: str = "/bi_apf_rrt/actual_paths",
        max_actual_points: int = 5000,
    ) -> None:
        if MarkerArray is Any or QoSProfile is Any:
            raise RuntimeError(
                "MissionVisualizer requires a ROS 2 environment"
            )
        self._node = node
        self.world_frame = str(world_frame).strip()
        if not self.world_frame:
            raise ValueError("world_frame must be a non-empty string")

        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._marker_publisher = node.create_publisher(
            MarkerArray, marker_topic, latched_qos
        )
        self._path_publisher = node.create_publisher(
            Path, path_topic, latched_qos
        )
        self._latched_qos = latched_qos
        self._planned_path_prefix = _topic_prefix(
            planned_vehicle_path_prefix, "planned_vehicle_path_prefix"
        )
        self._actual_path_prefix = _topic_prefix(
            actual_vehicle_path_prefix, "actual_vehicle_path_prefix"
        )
        if isinstance(max_actual_points, bool):
            raise ValueError("max_actual_points must be a positive integer")
        try:
            actual_limit = int(max_actual_points)
        except (TypeError, ValueError, OverflowError) as error:
            raise ValueError(
                "max_actual_points must be a positive integer"
            ) from error
        if actual_limit != max_actual_points or actual_limit <= 0:
            raise ValueError("max_actual_points must be a positive integer")
        self._max_actual_points = actual_limit
        self._static_tf = StaticTransformBroadcaster(node)
        self._obstacles: List[_VisualObstacle] = []
        self._waypoints: List[Vector3] = []
        self._waypoint_scale_m = 0.06
        self._centroid_line_scale_m = 0.025
        self._planned_vehicle_paths: Dict[str, List[Vector3]] = {}
        self._planned_vehicle_line_scale_m = 0.018
        self._actual_vehicle_paths: Dict[str, List[Vector3]] = {}
        self._actual_vehicle_line_scale_m = 0.028
        self._planned_path_publishers: Dict[str, Any] = {}
        self._actual_path_publishers: Dict[str, Any] = {}
        self._landmarks: Dict[str, Vector3] = {}
        self._landmark_scale_m = 0.11
        self._formation_snapshots: List[
            Tuple[str, Dict[str, Vector3]]
        ] = []
        self._snapshot_member_scale_m = 0.065
        self._snapshot_line_scale_m = 0.012

    def publish_obstacles(self, obstacles: Iterable[Any]) -> None:
        """Publish obstacle box markers and independent fixed TF frames.

        Each obstacle may be a ``ResolvedObstacle``, a mapping, or a
        duck-typed box exposing ``center``/``size``/``yaw``.  The generated
        child frame is ``obstacle_<name>_fixed`` and therefore does not
        conflict with the motion-capture bridge's
        ``<rigid_body_name>_mocap`` frame.
        """

        visual = [
            _visual_obstacle(obstacle, f"obstacle_{index}")
            for index, obstacle in enumerate(obstacles)
        ]
        frame_names = [
            f"obstacle_{_safe_frame_component(obstacle.name)}_fixed"
            for obstacle in visual
        ]
        if len(set(frame_names)) != len(frame_names):
            raise ValueError(
                "obstacle names produce duplicate fixed TF frames"
            )

        stamp = self._node.get_clock().now().to_msg()
        transforms = []
        for obstacle, child_frame in zip(visual, frame_names):
            transform = TransformStamped()
            transform.header.stamp = stamp
            transform.header.frame_id = self.world_frame
            transform.child_frame_id = child_frame
            transform.transform.translation.x = obstacle.center_xyz[0]
            transform.transform.translation.y = obstacle.center_xyz[1]
            transform.transform.translation.z = obstacle.center_xyz[2]
            transform.transform.rotation.z = math.sin(obstacle.yaw / 2.0)
            transform.transform.rotation.w = math.cos(obstacle.yaw / 2.0)
            transforms.append(transform)
        if transforms:
            self._static_tf.sendTransform(transforms)

        self._obstacles = visual
        self._publish_marker_scene(stamp)

    def publish_path(
        self,
        path: Any,
        *,
        flight_height: Optional[float] = None,
        waypoint_scale_m: float = 0.06,
        line_scale_m: float = 0.025,
    ) -> None:
        """Publish the centroid ``Path``, waypoint spheres, and line strip.

        Args:
            path: Iterable of xy/xyz points, or a duck-typed planner result
                exposing ``path_xy`` or ``path``.
            flight_height: Z coordinate applied to two-dimensional points.
            waypoint_scale_m: Diameter of each spherical waypoint marker.
            line_scale_m: Width of the centroid ``LINE_STRIP`` marker.
        """

        scale = _positive(waypoint_scale_m, "waypoint_scale_m")
        line_scale = _positive(line_scale_m, "line_scale_m")
        waypoints = _normalise_path(path, flight_height)

        stamp = self._node.get_clock().now().to_msg()
        self._path_publisher.publish(
            _path_message(waypoints, stamp, self.world_frame)
        )

        self._waypoints = waypoints
        self._waypoint_scale_m = scale
        self._centroid_line_scale_m = line_scale
        self._publish_marker_scene(stamp)

    def publish_vehicle_paths(
        self,
        paths: Mapping[str, Any],
        *,
        flight_height: Optional[float] = None,
        line_scale_m: float = 0.018,
    ) -> None:
        """Replace and publish each vehicle's independently planned path.

        Every vehicle receives both a colored ``LINE_STRIP`` in the common
        marker scene and a separate ``nav_msgs/Path`` topic at
        ``<planned_vehicle_path_prefix>/<sanitised-name>``.  Passing an empty
        mapping clears the planned vehicle traces.
        """

        line_scale = _positive(line_scale_m, "line_scale_m")
        normalised, safe_names = _normalise_named_paths(
            paths, flight_height, "planned vehicle paths"
        )
        stamp = self._node.get_clock().now().to_msg()
        self._publish_named_paths(
            normalised,
            safe_names,
            self._planned_path_publishers,
            self._planned_path_prefix,
            stamp,
            clear_missing=set(self._planned_vehicle_paths).difference(
                normalised
            ),
        )
        self._planned_vehicle_paths = normalised
        self._planned_vehicle_line_scale_m = line_scale
        self._publish_marker_scene(stamp)

    def publish_landmarks(
        self,
        *,
        start: Any = None,
        goal: Any = None,
        staging: Any = None,
        flight_height: Optional[float] = None,
        scale_m: float = 0.11,
    ) -> None:
        """Replace mission start, goal, and pre-obstacle staging landmarks.

        Omitted values are cleared.  ``staging`` is the point reached before
        stopping or beginning an avoidance manoeuvre; publishing it has no
        effect on either mission's command sequence.
        """

        scale = _positive(scale_m, "scale_m")
        landmarks: Dict[str, Vector3] = {}
        for name, value in (
            ("start", start),
            ("goal", goal),
            ("staging", staging),
        ):
            if value is not None:
                landmarks[name] = _point_xyz(value, flight_height)
        self._landmarks = landmarks
        self._landmark_scale_m = scale
        self._publish_marker_scene(self._node.get_clock().now().to_msg())

    def publish_formation_snapshots(
        self,
        snapshots: Any,
        *,
        flight_height: Optional[float] = None,
        member_scale_m: float = 0.065,
        line_scale_m: float = 0.012,
    ) -> None:
        """Replace selected formation snapshots used for plan interpretation.

        ``snapshots`` may be a mapping from labels to ``{vehicle: xyz}``
        mappings, or an iterable of such vehicle mappings.  Each snapshot is
        rendered as colored member spheres and a thin outline.  This is a
        visualization of discrete synchronized targets, not a dynamics model.
        """

        member_scale = _positive(member_scale_m, "member_scale_m")
        line_scale = _positive(line_scale_m, "line_scale_m")
        if isinstance(snapshots, Mapping):
            raw_items = list(snapshots.items())
        else:
            if isinstance(snapshots, (str, bytes)):
                raise ValueError("snapshots must contain formation mappings")
            try:
                raw_items = [
                    (f"snapshot_{index}", positions)
                    for index, positions in enumerate(snapshots)
                ]
            except TypeError as error:
                raise ValueError(
                    "snapshots must contain formation mappings"
                ) from error

        normalised: List[Tuple[str, Dict[str, Vector3]]] = []
        safe_labels: Dict[str, str] = {}
        for raw_label, positions in raw_items:
            label = str(raw_label).strip()
            if not label:
                raise ValueError("snapshot labels must be non-empty")
            safe_label = _safe_frame_component(label)
            if safe_label in safe_labels and safe_labels[safe_label] != label:
                raise ValueError(
                    "snapshot labels produce duplicate marker namespaces"
                )
            safe_labels[safe_label] = label
            if not isinstance(positions, Mapping) or not positions:
                raise ValueError(
                    f"formation snapshot {label!r} must be a non-empty mapping"
                )
            paths = {name: [point] for name, point in positions.items()}
            converted, _ = _normalise_named_paths(
                paths, flight_height, f"formation snapshot {label}"
            )
            normalised.append(
                (label, {name: path[0] for name, path in converted.items()})
            )

        self._formation_snapshots = normalised
        self._snapshot_member_scale_m = member_scale
        self._snapshot_line_scale_m = line_scale
        self._publish_marker_scene(self._node.get_clock().now().to_msg())

    def publish_formation_plan(
        self,
        formation_path: Any,
        *,
        approach_index: Optional[int] = None,
        mission_kind: Optional[str] = None,
        waypoint_scale_m: float = 0.06,
    ) -> None:
        """Publish all planned views from a duck-typed ``FormationPath``.

        The object must expose equally sized ``centroids`` and ``targets``;
        each target is a ``{vehicle: xyz}`` mapping.  Start/end snapshots are
        always generated.  When ``approach_index`` is supplied, the
        pre-obstacle landmark and snapshot are generated too.  For
        ``mission_kind='stop'``, an approach index is required and goal
        landmarks/snapshots are intentionally omitted; the displayed plan ends
        at staging.  ``'avoid'`` and the backward-compatible ``None`` show the
        final goal as well.
        """

        if not hasattr(formation_path, "centroids") or not hasattr(
            formation_path, "targets"
        ):
            raise ValueError(
                "formation_path must expose centroids and targets"
            )
        centroids = _normalise_path(
            formation_path.centroids, None, "formation centroid path"
        )
        target_steps = list(formation_path.targets)
        if len(target_steps) != len(centroids) or not target_steps:
            raise ValueError(
                "formation targets must match the centroid waypoint count"
            )
        if not isinstance(target_steps[0], Mapping) or not target_steps[0]:
            raise ValueError(
                "each formation target must be a non-empty mapping"
            )
        vehicle_names = set(target_steps[0])
        if any(
            not isinstance(step, Mapping) or set(step) != vehicle_names
            for step in target_steps
        ):
            raise ValueError(
                "every formation target must contain the same vehicles"
            )
        selected_approach: Optional[int] = None
        if approach_index is not None:
            if isinstance(approach_index, bool):
                raise ValueError(
                    "approach_index must be a valid waypoint index"
                )
            try:
                selected_approach = int(approach_index)
            except (TypeError, ValueError, OverflowError) as error:
                raise ValueError(
                    "approach_index must be a valid waypoint index"
                ) from error
            if (
                selected_approach != approach_index
                or not 0 <= selected_approach < len(centroids)
            ):
                raise ValueError(
                    "approach_index must be a valid waypoint index"
                )

        kind = None
        if mission_kind is not None:
            kind = str(mission_kind).strip().lower()
            if kind not in ("stop", "avoid"):
                raise ValueError("mission_kind must be 'stop' or 'avoid'")
        if kind == "stop" and selected_approach is None:
            raise ValueError(
                "mission_kind='stop' requires an approach_index"
            )

        planned_centroids = centroids
        planned_target_steps = target_steps
        if kind == "stop":
            planned_centroids = centroids[: selected_approach + 1]
            planned_target_steps = target_steps[: selected_approach + 1]
        vehicle_paths = {
            name: [step[name] for step in planned_target_steps]
            for name in sorted(vehicle_names)
        }

        # All inputs are validated before the first publication, preventing a
        # malformed plan from leaving a partially updated scene.
        _normalise_named_paths(vehicle_paths, None, "planned vehicle paths")
        self.publish_path(
            planned_centroids, waypoint_scale_m=waypoint_scale_m
        )
        self.publish_vehicle_paths(vehicle_paths)
        self.publish_landmarks(
            start=centroids[0],
            goal=centroids[-1] if kind != "stop" else None,
            staging=(
                centroids[selected_approach]
                if selected_approach is not None
                else None
            ),
        )
        snapshots: Dict[str, Mapping[str, Any]] = {
            "start": target_steps[0],
        }
        if selected_approach is not None:
            snapshots["staging"] = target_steps[selected_approach]
        if kind != "stop":
            snapshots["goal"] = target_steps[-1]
        self.publish_formation_snapshots(snapshots)

    def record_actual_positions(
        self,
        positions: Mapping[str, Any],
        *,
        flight_height: Optional[float] = None,
        publish: bool = True,
    ) -> None:
        """Append one measured xyz sample per supplied vehicle and republish.

        At most ``max_actual_points`` samples are retained per vehicle.  This
        method is intended for a timer or pose callback owned by the caller.
        Set ``publish=False`` to retain a high-rate sample without rebuilding
        ROS Path/Marker messages on every motion-capture frame.
        """

        if not isinstance(positions, Mapping):
            raise ValueError("positions must map vehicle names to xyz samples")
        one_point_paths = {
            name: [point] for name, point in positions.items()
        }
        converted, _ = _normalise_named_paths(
            one_point_paths, flight_height, "actual vehicle positions"
        )
        # Detect sanitisation collisions with traces recorded by earlier calls.
        combined = {
            name: path for name, path in self._actual_vehicle_paths.items()
        }
        combined.update(converted)
        _, all_safe_names = _normalise_named_paths(
            combined, None, "actual vehicle paths"
        )
        for name, path in converted.items():
            samples = self._actual_vehicle_paths.setdefault(name, [])
            samples.append(path[0])
            del samples[:-self._max_actual_points]
        if not publish:
            return
        stamp = self._node.get_clock().now().to_msg()
        self._publish_named_paths(
            {
                name: self._actual_vehicle_paths[name]
                for name in converted
            },
            {name: all_safe_names[name] for name in converted},
            self._actual_path_publishers,
            self._actual_path_prefix,
            stamp,
        )
        self._publish_marker_scene(stamp)

    def update_actual_paths(
        self,
        paths: Mapping[str, Any],
        *,
        flight_height: Optional[float] = None,
        line_scale_m: float = 0.028,
    ) -> None:
        """Replace complete measured trajectories and republish them.

        Passing an empty mapping clears all actual traces.  Longer input paths
        are truncated to the most recent ``max_actual_points`` samples.
        """

        line_scale = _positive(line_scale_m, "line_scale_m")
        normalised, safe_names = _normalise_named_paths(
            paths, flight_height, "actual vehicle paths"
        )
        normalised = {
            name: path[-self._max_actual_points:]
            for name, path in normalised.items()
        }
        stamp = self._node.get_clock().now().to_msg()
        self._publish_named_paths(
            normalised,
            safe_names,
            self._actual_path_publishers,
            self._actual_path_prefix,
            stamp,
            clear_missing=set(self._actual_vehicle_paths).difference(
                normalised
            ),
        )
        self._actual_vehicle_paths = normalised
        self._actual_vehicle_line_scale_m = line_scale
        self._publish_marker_scene(stamp)

    def actual_tracks(self) -> Dict[str, Tuple[Vector3, ...]]:
        """Return a detached, immutable-per-track snapshot for plotting.

        The returned dictionary is new and each track is a tuple of immutable
        xyz tuples, so callers cannot mutate the visualizer's live cache.
        Samples intentionally carry no timestamp; a mission-side plotting
        adapter may associate them with its own sample clock if needed.
        """

        return {
            name: tuple(tuple(point) for point in path)
            for name, path in self._actual_vehicle_paths.items()
        }

    def _publish_named_paths(
        self,
        paths: Mapping[str, Sequence[Vector3]],
        safe_names: Mapping[str, str],
        publishers: Dict[str, Any],
        topic_prefix: str,
        stamp: Any,
        clear_missing: Iterable[str] = (),
    ) -> None:
        """Publish named paths, lazily creating stable per-vehicle topics."""

        for name in sorted(paths):
            publisher = publishers.get(name)
            if publisher is None:
                publisher = self._node.create_publisher(
                    Path,
                    f"{topic_prefix}/{safe_names[name]}",
                    self._latched_qos,
                )
                publishers[name] = publisher
            publisher.publish(
                _path_message(paths[name], stamp, self.world_frame)
            )
        for name in sorted(clear_missing):
            if name in publishers:
                publishers[name].publish(
                    _path_message([], stamp, self.world_frame)
                )

    def _publish_marker_scene(self, stamp: Any) -> None:
        """Republish the complete cached mission scene."""

        message = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        message.markers.append(clear)

        for index, obstacle in enumerate(self._obstacles):
            marker = Marker()
            marker.header.stamp = stamp
            marker.header.frame_id = (
                f"obstacle_{_safe_frame_component(obstacle.name)}_fixed"
            )
            marker.ns = "static_obstacles"
            marker.id = index
            marker.type = Marker.CUBE
            marker.action = Marker.ADD
            marker.pose.orientation.w = 1.0
            marker.scale.x = obstacle.size_xyz[0]
            marker.scale.y = obstacle.size_xyz[1]
            marker.scale.z = obstacle.size_xyz[2]
            marker.color.r = 0.90
            marker.color.g = 0.20
            marker.color.b = 0.12
            marker.color.a = 0.65
            message.markers.append(marker)

        if self._waypoints:
            waypoint_marker = Marker()
            waypoint_marker.header.stamp = stamp
            waypoint_marker.header.frame_id = self.world_frame
            waypoint_marker.ns = "planned_waypoints"
            waypoint_marker.id = 0
            waypoint_marker.type = Marker.SPHERE_LIST
            waypoint_marker.action = Marker.ADD
            waypoint_marker.pose.orientation.w = 1.0
            waypoint_marker.scale.x = self._waypoint_scale_m
            waypoint_marker.scale.y = self._waypoint_scale_m
            waypoint_marker.scale.z = self._waypoint_scale_m
            _set_color(waypoint_marker, (0.10, 0.80, 1.00, 0.95))
            waypoint_marker.points = [
                _point_message(point) for point in self._waypoints
            ]
            message.markers.append(waypoint_marker)

            if len(self._waypoints) >= 2:
                centroid_line = Marker()
                centroid_line.header.stamp = stamp
                centroid_line.header.frame_id = self.world_frame
                centroid_line.ns = "planned_centroid_path"
                centroid_line.id = 0
                centroid_line.type = Marker.LINE_STRIP
                centroid_line.action = Marker.ADD
                centroid_line.pose.orientation.w = 1.0
                centroid_line.scale.x = self._centroid_line_scale_m
                _set_color(centroid_line, (0.05, 0.90, 1.00, 0.95))
                centroid_line.points = [
                    _point_message(point) for point in self._waypoints
                ]
                message.markers.append(centroid_line)

        for index, name in enumerate(sorted(self._planned_vehicle_paths)):
            path = self._planned_vehicle_paths[name]
            if len(path) < 2:
                continue
            marker = Marker()
            marker.header.stamp = stamp
            marker.header.frame_id = self.world_frame
            marker.ns = "planned_vehicle_paths"
            marker.id = index
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            marker.pose.orientation.w = 1.0
            marker.scale.x = self._planned_vehicle_line_scale_m
            _set_color(marker, _vehicle_color(name, 0.72))
            marker.points = [_point_message(point) for point in path]
            message.markers.append(marker)

        for index, name in enumerate(sorted(self._actual_vehicle_paths)):
            path = self._actual_vehicle_paths[name]
            if len(path) < 2:
                continue
            marker = Marker()
            marker.header.stamp = stamp
            marker.header.frame_id = self.world_frame
            marker.ns = "actual_vehicle_paths"
            marker.id = index
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            marker.pose.orientation.w = 1.0
            marker.scale.x = self._actual_vehicle_line_scale_m
            _set_color(marker, _vehicle_color(name))
            marker.points = [_point_message(point) for point in path]
            message.markers.append(marker)

        landmark_styles = {
            "start": (
                Marker.CYLINDER,
                (0.10, 0.90, 0.25, 0.95),
                "START",
            ),
            "staging": (
                Marker.CUBE,
                (1.00, 0.60, 0.05, 0.95),
                "PRE-OBSTACLE",
            ),
            "goal": (
                Marker.SPHERE,
                (0.85, 0.20, 1.00, 0.95),
                "GOAL",
            ),
        }
        for index, name in enumerate(("start", "staging", "goal")):
            if name not in self._landmarks:
                continue
            marker_type, color, label = landmark_styles[name]
            point = self._landmarks[name]
            symbol = Marker()
            symbol.header.stamp = stamp
            symbol.header.frame_id = self.world_frame
            symbol.ns = "mission_landmarks"
            symbol.id = index
            symbol.type = marker_type
            symbol.action = Marker.ADD
            symbol.pose.orientation.w = 1.0
            symbol.pose.position.x = point[0]
            symbol.pose.position.y = point[1]
            symbol.pose.position.z = point[2]
            symbol.scale.x = self._landmark_scale_m
            symbol.scale.y = self._landmark_scale_m
            symbol.scale.z = 0.6 * self._landmark_scale_m
            _set_color(symbol, color)
            message.markers.append(symbol)

            text_marker = Marker()
            text_marker.header.stamp = stamp
            text_marker.header.frame_id = self.world_frame
            text_marker.ns = "mission_landmark_labels"
            text_marker.id = index
            text_marker.type = Marker.TEXT_VIEW_FACING
            text_marker.action = Marker.ADD
            text_marker.pose.orientation.w = 1.0
            text_marker.pose.position.x = point[0]
            text_marker.pose.position.y = point[1]
            text_marker.pose.position.z = (
                point[2] + 1.3 * self._landmark_scale_m
            )
            text_marker.scale.z = 0.75 * self._landmark_scale_m
            _set_color(text_marker, color)
            text_marker.text = label
            message.markers.append(text_marker)

        for index, (label, positions) in enumerate(
            self._formation_snapshots
        ):
            color = _VEHICLE_PALETTE[index % len(_VEHICLE_PALETTE)]
            ordered = [positions[name] for name in sorted(positions)]

            members = Marker()
            members.header.stamp = stamp
            members.header.frame_id = self.world_frame
            members.ns = "formation_snapshot_members"
            members.id = index
            members.type = Marker.SPHERE_LIST
            members.action = Marker.ADD
            members.pose.orientation.w = 1.0
            members.scale.x = self._snapshot_member_scale_m
            members.scale.y = self._snapshot_member_scale_m
            members.scale.z = self._snapshot_member_scale_m
            _set_color(
                members,
                (color[0], color[1], color[2], 0.72),
            )
            members.points = [_point_message(point) for point in ordered]
            message.markers.append(members)

            if len(ordered) >= 2:
                outline = Marker()
                outline.header.stamp = stamp
                outline.header.frame_id = self.world_frame
                outline.ns = "formation_snapshot_outlines"
                outline.id = index
                outline.type = Marker.LINE_STRIP
                outline.action = Marker.ADD
                outline.pose.orientation.w = 1.0
                outline.scale.x = self._snapshot_line_scale_m
                _set_color(
                    outline,
                    (color[0], color[1], color[2], 0.55),
                )
                outline_points = list(ordered)
                if len(outline_points) >= 3:
                    outline_points.append(outline_points[0])
                outline.points = [
                    _point_message(point) for point in outline_points
                ]
                message.markers.append(outline)

            centroid = tuple(
                sum(point[axis] for point in ordered) / len(ordered)
                for axis in range(3)
            )
            snapshot_label = Marker()
            snapshot_label.header.stamp = stamp
            snapshot_label.header.frame_id = self.world_frame
            snapshot_label.ns = "formation_snapshot_labels"
            snapshot_label.id = index
            snapshot_label.type = Marker.TEXT_VIEW_FACING
            snapshot_label.action = Marker.ADD
            snapshot_label.pose.orientation.w = 1.0
            snapshot_label.pose.position.x = centroid[0]
            snapshot_label.pose.position.y = centroid[1]
            snapshot_label.pose.position.z = (
                centroid[2] + 1.5 * self._snapshot_member_scale_m
            )
            snapshot_label.scale.z = self._snapshot_member_scale_m
            _set_color(
                snapshot_label,
                (color[0], color[1], color[2], 0.85),
            )
            snapshot_label.text = str(label).upper()
            message.markers.append(snapshot_label)

        self._marker_publisher.publish(message)


# A descriptive alias for callers interested only in obstacle visualization.
ObstacleVisualizer = MissionVisualizer
