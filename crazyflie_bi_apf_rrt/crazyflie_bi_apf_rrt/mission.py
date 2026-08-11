"""Shared implementation of the stop and static-obstacle avoidance missions."""

from dataclasses import dataclass
from datetime import datetime
from itertools import combinations
import math
import queue
import threading
from typing import Dict, List, Sequence

from ament_index_python.packages import get_package_share_directory
from crazyflie_py import Crazyswarm
import numpy as np
import rclpy

from .config import MissionConfig, load_config
from .formation import (
    FormationPath,
    build_formation_path,
    create_formation,
    validate_formation_path,
)
from .geometry import BoxObstacle, GeometryError, first_path_intersection
from .obstacle_source import ObstacleSource
from .paper_plot import (
    save_avoid_trajectory_plot,
    save_stop_trajectory_plot,
)
from .planner import BiApfRrtPlanner, PlannerConfig
from .runtime import (
    FlightController,
    RuntimeSafetyError,
    SafetyMonitor,
    measured_start_positions,
    select_crazyflies,
    verify_uris,
)
from .visualization import MissionVisualizer


STOP_HOVER_DURATION_S = 5.0


class MissionError(RuntimeError):
    """Raised when a requested mission cannot be planned or completed."""


class _ObstacleHealthGroup:
    def __init__(self, sources: Sequence[ObstacleSource]):
        self.sources = tuple(sources)

    def assert_healthy(self):
        for source in self.sources:
            source.assert_healthy()


@dataclass(frozen=True)
class PreparedMission:
    formation_path: FormationPath
    approach_index: int
    description: str
    planner_reason: str
    planner_iterations: int
    planner_clearance_m: float


def _save_paper_figure(
        node, kind, mode, config, plan, boxes, mission_id,
        phase, actual_tracks=None):
    """Best-effort export of a stop- or avoid-specific paper figure."""
    if not config.figures.enabled:
        return None
    prefix = config.figures.output_directory / (
        f'{mission_id}_{kind}_{mode}_{phase}')
    title_kind = 'Stop-hover-land' if kind == 'stop' else 'Obstacle avoidance'
    title = f'{title_kind} mission ({mode}, z={config.flight.height_m:.2f} m)'
    save = (
        save_stop_trajectory_plot
        if kind == 'stop' else save_avoid_trajectory_plot
    )
    try:
        artifacts = save(
            plan.formation_path,
            boxes,
            config.safety.vehicle_radius_m +
            config.safety.emergency_obstacle_clearance_m,
            plan.approach_index,
            prefix,
            actual_tracks=actual_tracks,
            title=title,
            dpi=config.figures.dpi,
            planning_margin_m=(
                config.safety.vehicle_radius_m +
                config.safety.obstacle_clearance_m
            ),
        )
    except Exception as error:
        node.get_logger().warning(
            f'论文轨迹图导出失败（不影响安全门禁或飞行控制）：{error}')
        return None
    node.get_logger().info(
        f'论文轨迹图已保存：{artifacts.png_path}；{artifacts.svg_path}')
    return artifacts


def _resolve_obstacles(node, config: MissionConfig):
    sources = []
    resolved = []
    for item in config.obstacles:
        source_config = item.source_dict()
        source_config['world_frame'] = config.world_frame
        source = ObstacleSource(source_config, node=node)
        if item.source == 'mocap':
            node.get_logger().info(
                f'采集静态障碍刚体 {item.rigid_body_name}: '
                f'{item.sample_count} 个样本')
            obstacle = source.wait_until_resolved(item.sample_timeout_s)
        else:
            obstacle = source.resolve()
        sources.append(source)
        resolved.append(obstacle)
        node.get_logger().info(
            f'障碍 {obstacle.name}: center={list(obstacle.center_xyz)}, '
            f'size={list(obstacle.size_xyz)}, yaw={obstacle.yaw:.4f} rad, '
            f'source={obstacle.source}')
    boxes = [
        BoxObstacle(
            center=item.center_xyz,
            size=item.size_xyz,
            yaw=item.yaw,
            name=item.name,
        )
        for item in resolved
    ]
    return sources, resolved, boxes


def _route_heading(start_xyz, goal_xyz) -> float:
    delta = np.asarray(goal_xyz)[:2] - np.asarray(start_xyz)[:2]
    if np.linalg.norm(delta) < 1e-9:
        raise MissionError('route start and goal have the same XY coordinate')
    return float(math.atan2(delta[1], delta[0]))


def _planner_config(
        config: MissionConfig, clearance_m: float) -> PlannerConfig:
    settings = config.planner
    bounds = settings.bounds_xy
    diagonal = math.hypot(bounds[1] - bounds[0], bounds[3] - bounds[2])
    return PlannerConfig(
        bounds_xy=tuple(settings.bounds_xy),
        step_size_m=settings.step_size_m,
        connect_distance_m=settings.connect_distance_m,
        goal_bias=settings.goal_bias,
        max_iterations=settings.max_iterations,
        clearance_m=clearance_m,
        apf_influence_m=settings.repulsion_distance_m,
        apf_attraction_gain=settings.attraction_gain,
        apf_repulsion_gain=settings.repulsion_gain,
        perturbation_gain=settings.random_force_gain,
        connect_max_steps=max(
            10, int(math.ceil(4.0 * diagonal / settings.step_size_m))),
        enable_shortcut=settings.shortcut_iterations > 0,
        shortcut_iterations=settings.shortcut_iterations,
        densify_spacing_m=settings.waypoint_spacing_m,
        random_seed=settings.random_seed,
    )


def _formation_configuration_obstacles(model, boxes, adaptive, min_scale):
    """Build a tighter centroid configuration space for an unrotated formation.

    A circular formation-radius inflation is needlessly conservative when, for
    example, three vehicles form a line perpendicular to the flight direction.
    For a fixed world-frame offset ``xi``, collision of ``q + xi`` with a box
    is exactly collision of centroid ``q`` with the same box translated by
    ``-xi``.  We therefore plan against translated copies for every vehicle,
    plus the original box so the centroid itself still visibly goes around it.

    Adaptive scaling is sampled across its allowed interval.  Each translated
    box is additionally inflated by half a scale sample step times the largest
    formation offset.  This covers every translation between adjacent samples;
    the final continuously scaled trajectory is nevertheless still checked
    vehicle-by-vehicle before Arm.
    """
    if model.rotate_with_path:
        # A path-dependent rotation invalidates static translated copies.  The
        # full nominal radius is required because scale may be anywhere up to
        # one, even when adaptive compression is enabled.
        return list(boxes), model.radius_xy

    if adaptive and min_scale < 1.0:
        scales = np.linspace(min_scale, 1.0, 9)
    else:
        scales = np.asarray([1.0])
    offsets = [np.zeros(2)]
    offsets.extend(np.asarray(model.offsets[name][:2]) for name in model.names)
    sample_padding = 0.0
    if len(scales) > 1:
        maximum_offset = max(float(np.linalg.norm(offset))
                             for offset in offsets)
        maximum_scale_step = float(np.max(np.diff(scales)))
        sample_padding = 0.5 * maximum_scale_step * maximum_offset

    result = []
    seen = set()
    for obstacle in boxes:
        for scale in scales:
            for offset in offsets:
                shifted = np.asarray(obstacle.center, dtype=float).copy()
                shifted[:2] -= float(scale) * offset
                key = (
                    obstacle.name,
                    round(float(shifted[0]), 9),
                    round(float(shifted[1]), 9),
                )
                if key in seen:
                    continue
                seen.add(key)
                result.append(BoxObstacle(
                    center=shifted,
                    size=obstacle.size,
                    yaw=obstacle.yaw,
                    name=f'{obstacle.name}_formation_cspace',
                ))
    return result, sample_padding


def _formation_staging_point(
        start_xy, goal_xy, model, boxes, flight_z, margin, standoff):
    """Return the centroid point before the first member/obstacle contact.

    Formation offsets stay in the world frame on the straight approach.  For
    every vehicle, its directed segment is therefore the centroid segment
    translated by that vehicle's nominal offset.  Taking the smallest entry
    parameter across all vehicles and boxes gives the exact discrete-formation
    contact point without replacing the formation by a circular envelope.
    """
    start = np.asarray(start_xy, dtype=float)
    goal = np.asarray(goal_xy, dtype=float)
    if start.shape != (2,) or goal.shape != (2,):
        raise GeometryError('staging start and goal must be XY vectors')
    if not np.all(np.isfinite(start)) or not np.all(np.isfinite(goal)):
        raise GeometryError('staging start and goal must be finite')
    delta = goal - start
    route_length = float(np.linalg.norm(delta))
    if route_length <= 1e-12:
        raise GeometryError('staging start and goal must be different')
    stand_off = float(standoff)
    if not np.isfinite(stand_off) or stand_off <= 0.0:
        raise GeometryError('staging standoff must be finite and positive')
    obstacle_list = (
        (boxes,) if isinstance(boxes, BoxObstacle) else tuple(boxes)
    )

    earliest = None
    for name in model.names:
        offset = np.asarray(model.offsets[name][:2], dtype=float)
        hit = first_path_intersection(
            start + offset,
            goal + offset,
            obstacle_list,
            flight_z,
            margin,
        )
        if hit is not None and (
                earliest is None or hit.t_enter < earliest - 1e-12):
            earliest = hit.t_enter

    if earliest is None:
        return None
    distance_to_contact = earliest * route_length
    if distance_to_contact <= 1e-12:
        raise GeometryError(
            'a formation member starts on or inside an inflated obstacle')
    if distance_to_contact + 1e-12 < stand_off:
        raise GeometryError(
            'insufficient pre-obstacle distance for staging standoff')
    return start + ((distance_to_contact - stand_off) / route_length) * delta


def _prepend_takeoff_state_if_needed(
        path: FormationPath,
        takeoff_positions: Dict[str, np.ndarray]):
    discrepancy = max(
        float(np.linalg.norm(path.targets[0][name] - takeoff_positions[name]))
        for name in takeoff_positions
    )
    if discrepancy <= 1e-4:
        return path, 0
    return FormationPath(
        centroids=[path.centroids[0].copy()] + path.centroids,
        headings=[path.headings[0]] + path.headings,
        scales=[1.0] + path.scales,
        targets=[takeoff_positions] + path.targets,
    ), 1


def _prepare(
        kind: str,
        config: MissionConfig,
        crazyflies,
        current_positions,
        boxes: List[BoxObstacle]) -> PreparedMission:
    flight_z = config.flight.height_m
    if abs(float(config.goal_xyz[2]) - flight_z) > 1e-6:
        raise MissionError(
            'route.goal_xyz[2] must equal flight.height_m for fixed-height '
            '2-D planning')

    takeoff_positions = {
        name: np.asarray([position[0], position[1], flight_z], dtype=float)
        for name, position in current_positions.items()
    }
    start = np.mean(list(takeoff_positions.values()), axis=0)
    heading = _route_heading(start, config.goal_xyz)
    model = create_formation(
        list(crazyflies),
        takeoff_positions,
        config.formation.offsets_xyz,
        heading,
        config.formation.rotate_with_path,
    )

    primary = next(
        obstacle for obstacle in boxes
        if obstacle.name == config.primary_obstacle)
    base_margin = (
        config.safety.vehicle_radius_m +
        config.safety.obstacle_clearance_m
    )
    planning_boxes = boxes
    planning_margin = base_margin
    if kind == 'avoid':
        planning_boxes, configuration_padding = (
            _formation_configuration_obstacles(
                model,
                boxes,
                config.formation.adaptive,
                config.formation.min_scale,
            )
        )
        planning_margin = base_margin + configuration_padding
    primary_staging = _formation_staging_point(
        start[:2], config.goal_xyz[:2], model, [primary], flight_z,
        base_margin, config.safety.stop_standoff_m,
    )
    if primary_staging is None:
        raise MissionError(
            f'no formation-member start-to-goal route intersects primary '
            f'obstacle {primary.name}; check its XYZ/size/yaw, formation '
            f'offsets, and route goal')
    staging_xy = _formation_staging_point(
        start[:2], config.goal_xyz[:2], model, boxes, flight_z,
        base_margin, config.safety.stop_standoff_m,
    )
    if staging_xy is None:  # Primary intersection makes this defensive.
        raise MissionError(
            'no active obstacle was found on the approach route')
    staging = np.asarray([staging_xy[0], staging_xy[1], flight_z])

    if kind == 'stop':
        center_points = [start, staging]
        planner_reason = 'not_used_for_stop_mission'
        planner_iterations = 0
        planner_clearance = float('nan')
        description = (
            f'到障碍前 {staging.tolist()}，悬停 '
            f'{STOP_HOVER_DURATION_S:.1f} s 后降落')
    elif kind == 'avoid':
        planner = BiApfRrtPlanner(
            _planner_config(config, planning_margin))
        result = planner.plan(
            staging[:2], config.goal_xyz[:2], planning_boxes, flight_z)
        if not result.success:
            raise MissionError(
                f'BI-APF-RRT failed before takeoff: {result.reason} '
                f'after {result.iterations} iterations')
        detour = [
            np.asarray([point[0], point[1], flight_z])
            for point in result.path
        ]
        center_points = [start] + detour
        planner_reason = result.reason
        planner_iterations = result.iterations
        planner_clearance = result.min_clearance_m
        description = (
            f'先到障碍前 {staging.tolist()}，再用 {len(detour)} 个质心航点'
            f'绕障至 {config.goal_xyz.tolist()}')
    else:
        raise MissionError(f'unknown mission kind: {kind}')

    formation_path = build_formation_path(
        center_points,
        model,
        boxes,
        adaptive=(kind == 'avoid' and config.formation.adaptive),
        min_scale=config.formation.min_scale,
        influence_distance=config.formation.influence_distance_m,
    )
    formation_path, shift = _prepend_takeoff_state_if_needed(
        formation_path, takeoff_positions)
    validate_formation_path(
        formation_path,
        boxes,
        base_margin,
        config.safety.min_pair_distance_m,
        config.safety.workspace_min_xyz,
        config.safety.workspace_max_xyz,
    )
    return PreparedMission(
        formation_path=formation_path,
        approach_index=1 + shift,
        description=description,
        planner_reason=planner_reason,
        planner_iterations=planner_iterations,
        planner_clearance_m=planner_clearance,
    )


def _print_plan(node, config, crazyflies, plan: PreparedMission):
    path = plan.formation_path
    node.get_logger().info(f'任务预案：{plan.description}')
    node.get_logger().info(
        f'选中飞机：{list(crazyflies)}；质心航点数：{len(path.centroids)}；'
        f'缩放范围：[{min(path.scales):.3f}, {max(path.scales):.3f}]')
    emergency_margin = (
        config.safety.vehicle_radius_m +
        config.safety.emergency_obstacle_clearance_m
    )
    planning_margin = (
        config.safety.vehicle_radius_m +
        config.safety.obstacle_clearance_m
    )
    node.get_logger().info(
        f'障碍中心边界：红色紧急 {emergency_margin:.3f} m，'
        f'橙色规划 {planning_margin:.3f} m，'
        f'跟踪储备 {config.safety.tracking_reserve_m:.3f} m')
    if plan.planner_iterations:
        node.get_logger().info(
            f'规划器：{plan.planner_reason}，迭代 {plan.planner_iterations}，'
            f'估计最小实体净距 {plan.planner_clearance_m:.3f} m')
    for index, targets in enumerate(path.targets):
        formatted = ', '.join(
            f'{name}=({point[0]:.3f},{point[1]:.3f},{point[2]:.3f})'
            for name, point in targets.items())
        node.get_logger().info(
            f'waypoint[{index}] scale={path.scales[index]:.3f}: {formatted}')
    node.get_logger().info(
        f'dry_run={config.operation.dry_run}; '
        '所有几何和逐机线段已完成起飞前碰撞复核')


def _check_start_alignment(crazyflies, plan, config):
    """Ensure no vehicle was moved after its absolute path was planned."""
    if not config.safety.require_live_pose:
        return
    planned = plan.formation_path.targets[0]
    for name, cf in crazyflies.items():
        current = np.asarray(cf.get_position(), dtype=float)
        drift = float(np.linalg.norm(current[:2] - planned[name][:2]))
        if drift > config.safety.max_start_drift_m:
            raise RuntimeSafetyError(
                f'{name} 在等待 FLY 时移动了 {drift:.3f} m，超过 '
                f'{config.safety.max_start_drift_m:.3f} m；请重新运行以重规划')


def _check_start_separations(positions, config):
    """Apply the stricter takeoff-area separation only before Arm."""
    threshold = config.safety.min_start_pair_distance_m
    for first, second in combinations(positions, 2):
        distance = float(np.linalg.norm(
            np.asarray(positions[first])[:2] -
            np.asarray(positions[second])[:2]))
        if distance < threshold:
            raise RuntimeSafetyError(
                f'{first}/{second} 起飞前水平间距 {distance:.3f} m，小于 '
                f'{threshold:.3f} m')


def _confirm(config: MissionConfig, kind: str, mode: str, time_helper) -> bool:
    if not config.operation.require_confirmation:
        return True
    responses = queue.Queue(maxsize=1)

    def _read_confirmation():
        try:
            answer = input(
                f'确认坐标、障碍尺寸、净空、落地区域、URI、急停终端均已检查；'
                f'输入 FLY 一键执行 Arm、起飞、{kind}/{mode}、降落：'
            ).strip()
        except EOFError:
            answer = ''
        responses.put(answer)

    # Keep spinning pose/status/obstacle callbacks while the operator reads
    # the plan. Blocking input() would otherwise make fresh poses look stale.
    thread = threading.Thread(
        target=_read_confirmation,
        name='obstacle_mission_confirmation',
        daemon=True,
    )
    thread.start()
    while thread.is_alive():
        time_helper.sleep(0.05)
    try:
        return responses.get_nowait() == 'FLY'
    except queue.Empty:
        return False


def _execute(node, kind, config, crazyflies, plan, monitor):
    exact_enabled_set = set(crazyflies) == set(node.crazyfliesByName)
    controller = FlightController(
        crazyflies,
        monitor,
        config,
        broadcast_allcfs=node if exact_enabled_set else None,
    )
    try:
        node.get_logger().info('[4/6] FLY 已确认，执行最终状态检查和 Arm')
        monitor.wait_for_fresh_live_poses(config.safety.pose_wait_s)
        monitor.wait_for_fresh_status(config.safety.pose_wait_s)
        monitor.check(require_armed=False)
        controller.arm()
        command_mode = (
            '广播同步起降' if exact_enabled_set
            else '逐机快速下发起降（存在未选中的 enabled 飞机）'
        )
        node.get_logger().info(
            f'[5/6] 一键起飞至 {config.flight.height_m:.2f} m 并执行任务；'
            f'{command_mode}')
        controller.takeoff()

        targets = plan.formation_path.targets
        for index in range(1, len(targets)):
            duration = controller.go_to_targets(
                targets[index - 1], targets[index])
            node.get_logger().info(
                f'已到 waypoint[{index}]，指令时长 {duration:.2f} s')
            if kind == 'avoid' and index == plan.approach_index:
                if config.flight.approach_hover_s > 0.0:
                    node.get_logger().info(
                        f'已到障碍前，停留 '
                        f'{config.flight.approach_hover_s:.2f} s 后开始绕障')
                    monitor.sleep(
                        config.flight.approach_hover_s,
                        require_armed=(
                            True if controller.armed_names else None),
                    )
                else:
                    node.get_logger().info('已到障碍前，立即开始绕障')

        if kind == 'stop':
            node.get_logger().info(
                f'障碍前悬停 {STOP_HOVER_DURATION_S:.1f} s')
            monitor.sleep(
                STOP_HOVER_DURATION_S,
                require_armed=True if controller.armed_names else None)
        else:
            node.get_logger().info(
                f'绕障完成，终点悬停 {config.flight.goal_hover_s:.2f} s')
            monitor.sleep(
                config.flight.goal_hover_s,
                require_armed=True if controller.armed_names else None)

        node.get_logger().info('[6/6] 任务航段完成，降落并 Disarm')
        controller.land()
        controller.disarm()
        node.get_logger().info('任务完成：已降落并完成所选飞机 Disarm')
    except BaseException as mission_error:
        if controller.airborne or controller.armed_names:
            node.get_logger().error(
                f'任务异常：{mission_error}；尝试受控降落和逐机 Disarm')
            try:
                controller.recover()
            except Exception as recovery_error:
                node.get_logger().error(
                    f'自动恢复未完全成功：{recovery_error}；请使用独立急停终端')
        raise


def run(kind: str, mode: str) -> None:
    """Connect to a running Crazyswarm server, plan, then optionally fly."""
    swarm = None
    try:
        swarm = Crazyswarm()
        node = swarm.allcfs
        time_helper = swarm.timeHelper
        package_share = get_package_share_directory('crazyflie_bi_apf_rrt')
        default_name = f'mission_fixed_{mode}.yaml'
        default_config = f'{package_share}/config/{default_name}'
        node.declare_parameter('config_file', default_config)
        config_path = node.get_parameter('config_file').value
        config = load_config(config_path)

        node.get_logger().info('[1/6] 发现并核对任务中的 Crazyflie')
        crazyflies = select_crazyflies(
            node, config.robot_names, mode)
        verify_uris(crazyflies, config.expected_uris)
        node.get_logger().info(
            f'加载配置 {config_path}；任务={kind}，模式={mode}')
        for name, cf in crazyflies.items():
            node.get_logger().info(f'{name}: URI={cf.uri}')

        node.get_logger().info('[2/6] 等待最新飞机 pose/status')
        current_positions = measured_start_positions(
            crazyflies,
            time_helper,
            config.safety.pose_wait_s,
            config.safety.require_live_pose,
        )
        for name, point in current_positions.items():
            status = crazyflies[name].get_status()
            battery = ''
            if status:
                battery = f"，battery={status['battery']:.3f} V"
            node.get_logger().info(
                f'{name} 起点：({point[0]:.3f}, {point[1]:.3f}, '
                f'{point[2]:.3f}) m{battery}')
        _check_start_separations(current_positions, config)

        node.get_logger().info('[3/6] 冻结静态障碍坐标、规划并逐机复核')
        sources, resolved, boxes = _resolve_obstacles(node, config)
        health_group = _ObstacleHealthGroup(sources)
        health_group.assert_healthy()
        plan = _prepare(
            kind, config, crazyflies, current_positions, boxes)

        visualizer = MissionVisualizer(node, config.world_frame)
        visualizer.publish_obstacles(resolved)
        visualizer.publish_formation_plan(
            plan.formation_path,
            approach_index=plan.approach_index,
            mission_kind=kind,
        )
        _print_plan(node, config, crazyflies, plan)

        last_visual_publish = [float('-inf')]

        def _record_trajectory_sample(stamp, positions):
            publish = stamp - last_visual_publish[0] >= 0.20
            visualizer.record_actual_positions(
                positions, publish=publish)
            if publish:
                last_visual_publish[0] = stamp

        monitor = SafetyMonitor(
            node,
            time_helper,
            crazyflies,
            config,
            obstacle_tracker=health_group,
            obstacles=boxes,
            trajectory_sample_hook=_record_trajectory_sample,
        )
        # RRT planning and figure rendering are CPU-bound and intentionally
        # happen before Arm.  Refresh asynchronous telemetry after either one
        # instead of weakening its age limits.
        monitor.wait_for_fresh_live_poses(config.safety.pose_wait_s)
        monitor.wait_for_fresh_status(config.safety.pose_wait_s)
        monitor.check(require_armed=False)
        pre_plot_pose_stamps = monitor.pose_stamps()
        pre_plot_status_stamps = monitor.status_stamps()

        mission_id = datetime.now().strftime('%Y%m%d_%H%M%S')
        _save_paper_figure(
            node, kind, mode, config, plan, boxes,
            mission_id, 'planned')

        # PNG/SVG export is synchronous and can exceed the 0.25 s pose-age
        # limit.  Require a new collective pose frame, then repeat the entire
        # status/pose/obstacle gate; never compensate by enlarging the limit.
        monitor.wait_for_fresh_live_poses(
            config.safety.pose_wait_s,
            newer_than=pre_plot_pose_stamps,
        )
        monitor.wait_for_fresh_status(
            config.safety.pose_wait_s,
            newer_than=pre_plot_status_stamps,
        )
        monitor.check(require_armed=False)
        node.get_logger().info(
            '论文图保存后已收到全部飞机的新 pose，并重新通过 '
            'status/pose/障碍健康门禁')

        if config.operation.dry_run:
            node.get_logger().warning(
                'DRY-RUN 完成：未 Arm、未起飞。检查 RViz/日志后再复制配置并将 '
                'operation.dry_run 改为 false。')
            time_helper.sleep(1.0)
            return
        if not _confirm(config, kind, mode, time_helper):
            node.get_logger().warning('未输入 FLY，任务取消；未 Arm')
            return
        # Mirror the proven NOKOV experiment sequence: after confirmation,
        # spin briefly and repeat every live gate immediately before Arm.
        time_helper.sleep(0.5)
        verify_uris(crazyflies, config.expected_uris)
        health_group.assert_healthy()
        monitor.check_status(require_armed=False)
        monitor.check_live_poses()
        _check_start_alignment(crazyflies, plan, config)
        if config.safety.require_live_pose:
            _check_start_separations(
                {name: cf.get_position() for name, cf in crazyflies.items()},
                config,
            )
        try:
            _execute(node, kind, config, crazyflies, plan, monitor)
        finally:
            actual_tracks = visualizer.actual_tracks()
            if actual_tracks:
                try:
                    visualizer.update_actual_paths(actual_tracks)
                except Exception as error:
                    node.get_logger().warning(
                        f'最终实际轨迹发布失败（不影响飞行结果）：{error}')
                _save_paper_figure(
                    node, kind, mode, config, plan, boxes,
                    mission_id, 'actual', actual_tracks)
    except (GeometryError, RuntimeSafetyError, MissionError) as error:
        if swarm is not None:
            swarm.allcfs.get_logger().error(str(error))
        raise
    finally:
        if rclpy.ok():
            rclpy.shutdown()
