"""Load and validate mission YAML files.

The configuration is deliberately kept outside ``crazyflies.yaml``: the
former describes a mission and its physical obstacle, while the latter
describes radio-connected vehicles.
"""

from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Mapping, Sequence

import numpy as np
import yaml


class ConfigError(ValueError):
    """Raised when a mission configuration is incomplete or unsafe."""


def _mapping(value, path: str) -> Mapping:
    if not isinstance(value, Mapping):
        raise ConfigError(f'{path} must be a mapping')
    return value


def _vector(value, length: int, path: str) -> np.ndarray:
    if not isinstance(value, Sequence) or isinstance(value, (str, bytes)):
        raise ConfigError(f'{path} must contain {length} numbers')
    if len(value) != length:
        raise ConfigError(f'{path} must contain exactly {length} numbers')
    try:
        result = np.asarray(value, dtype=float)
    except (TypeError, ValueError) as exc:
        raise ConfigError(f'{path} must contain only numbers') from exc
    if not np.all(np.isfinite(result)):
        raise ConfigError(f'{path} contains NaN or infinity')
    return result


def _positive(value, path: str, allow_zero: bool = False) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError) as exc:
        raise ConfigError(f'{path} must be a number') from exc
    valid = result >= 0.0 if allow_zero else result > 0.0
    if not np.isfinite(result) or not valid:
        qualifier = 'non-negative' if allow_zero else 'positive'
        raise ConfigError(f'{path} must be a finite {qualifier} number')
    return result


@dataclass(frozen=True)
class ObstacleConfig:
    """One fixed box, optionally localized from a mocap rigid body."""

    name: str
    source: str
    size_xyz: np.ndarray
    center_xyz: np.ndarray
    yaw_rad: float
    geometry_yaw_offset_rad: float
    rigid_body_name: str
    center_offset_xyz: np.ndarray
    sample_count: int
    sample_timeout_s: float
    max_age_s: float
    max_position_span_m: float
    max_yaw_span_rad: float
    max_live_drift_m: float

    def source_dict(self) -> dict:
        """Return the plain dictionary expected by the mocap resolver."""
        return {
            'name': self.name,
            'source': self.source,
            'size_xyz': self.size_xyz.tolist(),
            'center_xyz': self.center_xyz.tolist(),
            'yaw': self.yaw_rad,
            'geometry_yaw_offset_rad': self.geometry_yaw_offset_rad,
            'rigid_body_name': self.rigid_body_name,
            'center_offset_xyz': self.center_offset_xyz.tolist(),
            'sample_count': self.sample_count,
            'sample_timeout_s': self.sample_timeout_s,
            'max_age_s': self.max_age_s,
            'max_position_span_m': self.max_position_span_m,
            'max_yaw_span_rad': self.max_yaw_span_rad,
            'max_live_drift_m': self.max_live_drift_m,
        }


@dataclass(frozen=True)
class FlightConfig:
    height_m: float
    takeoff_duration_s: float
    land_height_m: float
    land_duration_s: float
    cruise_speed_mps: float
    min_segment_duration_s: float
    settle_time_s: float
    approach_hover_s: float
    goal_hover_s: float


@dataclass(frozen=True)
class SafetyConfig:
    vehicle_radius_m: float
    obstacle_clearance_m: float
    stop_standoff_m: float
    emergency_obstacle_clearance_m: float
    tracking_reserve_m: float
    min_pair_distance_m: float
    min_start_pair_distance_m: float
    max_start_drift_m: float
    touchdown_tolerance_m: float
    pose_wait_s: float
    require_live_pose: bool
    require_status: bool
    max_status_age_s: float
    workspace_min_xyz: np.ndarray
    workspace_max_xyz: np.ndarray


@dataclass(frozen=True)
class FormationConfig:
    offsets_xyz: Dict[str, np.ndarray] = field(default_factory=dict)
    adaptive: bool = False
    rotate_with_path: bool = False
    min_scale: float = 1.0
    influence_distance_m: float = 0.8


@dataclass(frozen=True)
class PlannerSettings:
    bounds_xy: np.ndarray
    step_size_m: float
    connect_distance_m: float
    max_iterations: int
    goal_bias: float
    attraction_gain: float
    repulsion_gain: float
    repulsion_distance_m: float
    random_force_gain: float
    shortcut_iterations: int
    waypoint_spacing_m: float
    random_seed: int


@dataclass(frozen=True)
class OperationConfig:
    dry_run: bool
    require_confirmation: bool
    arm_before_takeoff: bool
    allow_missing_arm_service: bool
    monitor_obstacle_in_flight: bool


@dataclass(frozen=True)
class FigureConfig:
    """Paper-style trajectory figure export settings."""

    enabled: bool
    output_directory: Path
    dpi: int


@dataclass(frozen=True)
class MissionConfig:
    world_frame: str
    robot_names: List[str]
    expected_uris: Dict[str, str]
    goal_xyz: np.ndarray
    primary_obstacle: str
    obstacles: List[ObstacleConfig]
    flight: FlightConfig
    safety: SafetyConfig
    formation: FormationConfig
    planner: PlannerSettings
    operation: OperationConfig
    figures: FigureConfig


def _obstacle(raw, index: int) -> ObstacleConfig:
    data = _mapping(raw, f'obstacles[{index}]')
    prefix = f'obstacles[{index}]'
    name = str(data.get('name', '')).strip()
    if not name:
        raise ConfigError(f'{prefix}.name must not be empty')
    source = str(data.get('source', 'fixed')).strip().lower()
    if source not in {'fixed', 'mocap'}:
        raise ConfigError(f'{prefix}.source must be fixed or mocap')
    size = _vector(data.get('size_xyz'), 3, f'{prefix}.size_xyz')
    if np.any(size <= 0.0):
        raise ConfigError(f'{prefix}.size_xyz values must be positive')

    center_default = [0.0, 0.0, 0.0]
    center = _vector(data.get('center_xyz', center_default), 3,
                     f'{prefix}.center_xyz')
    offset = _vector(data.get('center_offset_xyz', center_default), 3,
                     f'{prefix}.center_offset_xyz')
    rigid_body_name = str(data.get('rigid_body_name', '')).strip()
    if source == 'mocap' and not rigid_body_name:
        raise ConfigError(
            f'{prefix}.rigid_body_name is required for source=mocap'
        )
    sample_count = int(data.get('sample_count', 30))
    if sample_count < 3:
        raise ConfigError(f'{prefix}.sample_count must be at least 3')
    try:
        yaw_rad = float(data.get('yaw_rad', 0.0))
        geometry_yaw_offset_rad = float(
            data.get('geometry_yaw_offset_rad', 0.0))
    except (TypeError, ValueError) as error:
        raise ConfigError(
            f'{prefix}.yaw values must be finite numbers') from error
    if not np.isfinite(yaw_rad) or not np.isfinite(
            geometry_yaw_offset_rad):
        raise ConfigError(f'{prefix}.yaw values must be finite numbers')

    return ObstacleConfig(
        name=name,
        source=source,
        size_xyz=size,
        center_xyz=center,
        yaw_rad=yaw_rad,
        geometry_yaw_offset_rad=geometry_yaw_offset_rad,
        rigid_body_name=rigid_body_name,
        center_offset_xyz=offset,
        sample_count=sample_count,
        sample_timeout_s=_positive(
            data.get('sample_timeout_s', 5.0),
            f'{prefix}.sample_timeout_s'),
        max_age_s=_positive(data.get('max_age_s', 0.25),
                            f'{prefix}.max_age_s'),
        max_position_span_m=_positive(
            data.get('max_position_span_m', 0.02),
            f'{prefix}.max_position_span_m'),
        max_yaw_span_rad=_positive(
            data.get('max_yaw_span_rad', 0.10),
            f'{prefix}.max_yaw_span_rad'),
        max_live_drift_m=_positive(
            data.get('max_live_drift_m', 0.03),
            f'{prefix}.max_live_drift_m'),
    )


def load_config(path: str) -> MissionConfig:
    """Read a mission YAML file and fail early on dangerous omissions."""
    config_path = Path(path).expanduser().resolve()
    if not config_path.is_file():
        raise ConfigError(f'configuration file does not exist: {config_path}')
    try:
        raw = yaml.safe_load(config_path.read_text(encoding='utf-8'))
    except yaml.YAMLError as exc:
        raise ConfigError(f'invalid YAML in {config_path}: {exc}') from exc
    data = _mapping(raw, 'root')

    world_frame = str(data.get('world_frame', 'world')).strip().lstrip('/')
    if not world_frame:
        raise ConfigError('world_frame must not be empty')

    robot_names_raw = data.get('robot_names', [])
    if not isinstance(robot_names_raw, list):
        raise ConfigError('robot_names must be a list')
    robot_names = [str(name).strip() for name in robot_names_raw]
    if (
            any(not name for name in robot_names)
            or len(set(robot_names)) != len(robot_names)):
        raise ConfigError('robot_names must contain unique, non-empty names')

    uri_raw = _mapping(data.get('expected_uris', {}), 'expected_uris')
    expected_uris = {str(key): str(value) for key, value in uri_raw.items()}

    route = _mapping(data.get('route', {}), 'route')
    goal = _vector(route.get('goal_xyz'), 3, 'route.goal_xyz')

    obstacle_values = data.get('obstacles')
    if not isinstance(obstacle_values, list) or not obstacle_values:
        raise ConfigError('obstacles must be a non-empty list')
    obstacles = [_obstacle(item, index)
                 for index, item in enumerate(obstacle_values)]
    obstacle_names = [item.name for item in obstacles]
    if len(set(obstacle_names)) != len(obstacle_names):
        raise ConfigError('obstacle names must be unique')
    primary = str(data.get('primary_obstacle', obstacle_names[0])).strip()
    if primary not in obstacle_names:
        raise ConfigError('primary_obstacle must name an item in obstacles')

    flight_data = _mapping(data.get('flight', {}), 'flight')
    flight = FlightConfig(
        height_m=_positive(flight_data.get('height_m'), 'flight.height_m'),
        takeoff_duration_s=_positive(
            flight_data.get('takeoff_duration_s', 3.0),
            'flight.takeoff_duration_s'),
        land_height_m=_positive(
            flight_data.get('land_height_m', 0.04),
            'flight.land_height_m', allow_zero=True),
        land_duration_s=_positive(
            flight_data.get('land_duration_s', 3.0),
            'flight.land_duration_s'),
        cruise_speed_mps=_positive(
            flight_data.get('cruise_speed_mps', 0.25),
            'flight.cruise_speed_mps'),
        min_segment_duration_s=_positive(
            flight_data.get('min_segment_duration_s', 1.0),
            'flight.min_segment_duration_s'),
        settle_time_s=_positive(
            flight_data.get('settle_time_s', 0.3),
            'flight.settle_time_s', allow_zero=True),
        approach_hover_s=_positive(
            flight_data.get('approach_hover_s', 1.0),
            'flight.approach_hover_s', allow_zero=True),
        goal_hover_s=_positive(
            flight_data.get('goal_hover_s', 1.0),
            'flight.goal_hover_s', allow_zero=True),
    )

    safety_data = _mapping(data.get('safety', {}), 'safety')
    workspace_min = _vector(
        safety_data.get('workspace_min_xyz'), 3,
        'safety.workspace_min_xyz')
    workspace_max = _vector(
        safety_data.get('workspace_max_xyz'), 3,
        'safety.workspace_max_xyz')
    if np.any(workspace_min >= workspace_max):
        raise ConfigError(
            'every workspace_min_xyz value must be below workspace_max_xyz'
        )
    obstacle_clearance = _positive(
        safety_data.get('obstacle_clearance_m', 0.10),
        'safety.obstacle_clearance_m')
    emergency_obstacle_clearance = _positive(
        safety_data.get('emergency_obstacle_clearance_m', 0.03),
        'safety.emergency_obstacle_clearance_m', allow_zero=True)
    tracking_reserve = _positive(
        safety_data.get('tracking_reserve_m', 0.05),
        'safety.tracking_reserve_m', allow_zero=True)
    required_planning_clearance = (
        emergency_obstacle_clearance + tracking_reserve
    )
    if obstacle_clearance + 1e-9 < required_planning_clearance:
        raise ConfigError(
            'safety.obstacle_clearance_m must be at least '
            'safety.emergency_obstacle_clearance_m + '
            'safety.tracking_reserve_m '
            f'({obstacle_clearance:.9g} < '
            f'{emergency_obstacle_clearance:.9g} + '
            f'{tracking_reserve:.9g})'
        )

    safety = SafetyConfig(
        vehicle_radius_m=_positive(
            safety_data.get('vehicle_radius_m', 0.07),
            'safety.vehicle_radius_m'),
        obstacle_clearance_m=obstacle_clearance,
        stop_standoff_m=_positive(
            safety_data.get('stop_standoff_m', 0.10),
            'safety.stop_standoff_m'),
        emergency_obstacle_clearance_m=emergency_obstacle_clearance,
        tracking_reserve_m=tracking_reserve,
        min_pair_distance_m=_positive(
            safety_data.get('min_pair_distance_m', 0.25),
            'safety.min_pair_distance_m'),
        min_start_pair_distance_m=_positive(
            safety_data.get('min_start_pair_distance_m', 0.45),
            'safety.min_start_pair_distance_m'),
        max_start_drift_m=_positive(
            safety_data.get('max_start_drift_m', 0.08),
            'safety.max_start_drift_m'),
        touchdown_tolerance_m=_positive(
            safety_data.get('touchdown_tolerance_m', 0.10),
            'safety.touchdown_tolerance_m'),
        pose_wait_s=_positive(
            safety_data.get('pose_wait_s', 2.0),
            'safety.pose_wait_s'),
        require_live_pose=bool(safety_data.get('require_live_pose', True)),
        require_status=bool(safety_data.get('require_status', False)),
        max_status_age_s=_positive(
            safety_data.get('max_status_age_s', 2.0),
            'safety.max_status_age_s'),
        workspace_min_xyz=workspace_min,
        workspace_max_xyz=workspace_max,
    )

    formation_data = _mapping(data.get('formation', {}), 'formation')
    offsets_raw = _mapping(
        formation_data.get('offsets_xyz', {}), 'formation.offsets_xyz')
    offsets = {
        str(name): _vector(value, 3, f'formation.offsets_xyz.{name}')
        for name, value in offsets_raw.items()
    }
    min_scale = float(formation_data.get('min_scale', 1.0))
    if not 0.0 < min_scale <= 1.0:
        raise ConfigError('formation.min_scale must be in (0, 1]')
    formation = FormationConfig(
        offsets_xyz=offsets,
        adaptive=bool(formation_data.get('adaptive', False)),
        rotate_with_path=bool(
            formation_data.get('rotate_with_path', False)),
        min_scale=min_scale,
        influence_distance_m=_positive(
            formation_data.get('influence_distance_m', 0.8),
            'formation.influence_distance_m'),
    )

    planner_data = _mapping(data.get('planner', {}), 'planner')
    bounds = _vector(planner_data.get('bounds_xy'), 4, 'planner.bounds_xy')
    if bounds[0] >= bounds[1] or bounds[2] >= bounds[3]:
        raise ConfigError(
            'planner.bounds_xy must be [xmin, xmax, ymin, ymax]'
        )
    goal_bias = float(planner_data.get('goal_bias', 0.20))
    if not 0.0 <= goal_bias <= 1.0:
        raise ConfigError('planner.goal_bias must be in [0, 1]')
    max_iterations = int(planner_data.get('max_iterations', 4000))
    if max_iterations <= 0:
        raise ConfigError('planner.max_iterations must be positive')
    shortcut_iterations = int(planner_data.get('shortcut_iterations', 150))
    if shortcut_iterations < 0:
        raise ConfigError('planner.shortcut_iterations must be non-negative')
    planner = PlannerSettings(
        bounds_xy=bounds,
        step_size_m=_positive(
            planner_data.get('step_size_m', 0.20),
            'planner.step_size_m'),
        connect_distance_m=_positive(
            planner_data.get('connect_distance_m', 0.25),
            'planner.connect_distance_m'),
        max_iterations=max_iterations,
        goal_bias=goal_bias,
        attraction_gain=_positive(
            planner_data.get('attraction_gain', 1.0),
            'planner.attraction_gain', allow_zero=True),
        repulsion_gain=_positive(
            planner_data.get('repulsion_gain', 0.6),
            'planner.repulsion_gain', allow_zero=True),
        repulsion_distance_m=_positive(
            planner_data.get('repulsion_distance_m', 0.8),
            'planner.repulsion_distance_m'),
        random_force_gain=_positive(
            planner_data.get('random_force_gain', 0.25),
            'planner.random_force_gain', allow_zero=True),
        shortcut_iterations=shortcut_iterations,
        waypoint_spacing_m=_positive(
            planner_data.get('waypoint_spacing_m', 0.25),
            'planner.waypoint_spacing_m'),
        random_seed=int(planner_data.get('random_seed', 7)),
    )

    operation_data = _mapping(data.get('operation', {}), 'operation')
    operation = OperationConfig(
        dry_run=bool(operation_data.get('dry_run', True)),
        require_confirmation=bool(
            operation_data.get('require_confirmation', True)),
        arm_before_takeoff=bool(
            operation_data.get('arm_before_takeoff', True)),
        allow_missing_arm_service=bool(
            operation_data.get('allow_missing_arm_service', False)),
        monitor_obstacle_in_flight=bool(
            operation_data.get('monitor_obstacle_in_flight', True)),
    )

    figure_data = _mapping(data.get('figures', {}), 'figures')
    figure_enabled = bool(figure_data.get('enabled', False))
    output_value = str(figure_data.get(
        'output_directory', '~/.ros/crazyflie_bi_apf_rrt/figures')).strip()
    if not output_value:
        raise ConfigError('figures.output_directory must not be empty')
    try:
        figure_dpi = int(figure_data.get('dpi', 180))
    except (TypeError, ValueError, OverflowError) as error:
        raise ConfigError('figures.dpi must be an integer') from error
    if figure_dpi < 72 or figure_dpi > 1200:
        raise ConfigError('figures.dpi must be between 72 and 1200')
    figures = FigureConfig(
        enabled=figure_enabled,
        output_directory=Path(output_value).expanduser().resolve(),
        dpi=figure_dpi,
    )
    if not operation.dry_run and safety.require_live_pose:
        if not robot_names:
            raise ConfigError(
                'a hardware flight config must explicitly list robot_names')
        missing_uris = set(robot_names).difference(expected_uris)
        if missing_uris:
            raise ConfigError(
                'a hardware flight config must provide expected_uris for '
                f'{sorted(missing_uris)}')
        if not safety.require_status:
            raise ConfigError(
                'a hardware flight config must set safety.require_status=true')
        if not operation.require_confirmation:
            raise ConfigError(
                'a hardware flight config must require the FLY confirmation')
        if not operation.arm_before_takeoff:
            raise ConfigError(
                'a hardware flight config must Arm before takeoff')
        if operation.allow_missing_arm_service:
            raise ConfigError(
                'a hardware flight config cannot allow a missing Arm service')

    return MissionConfig(
        world_frame=world_frame,
        robot_names=robot_names,
        expected_uris=expected_uris,
        goal_xyz=goal,
        primary_obstacle=primary,
        obstacles=obstacles,
        flight=flight,
        safety=safety,
        formation=formation,
        planner=planner,
        operation=operation,
        figures=figures,
    )
