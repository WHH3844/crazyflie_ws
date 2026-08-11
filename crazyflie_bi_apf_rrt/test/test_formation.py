from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from crazyflie_bi_apf_rrt.config import load_config
from crazyflie_bi_apf_rrt.formation import (
    FormationError,
    FormationPath,
    build_formation_path,
    create_formation,
    validate_formation_path,
)
from crazyflie_bi_apf_rrt.geometry import (
    BoxObstacle,
    first_path_intersection,
)
from crazyflie_bi_apf_rrt.mission import (
    MissionError,
    STOP_HOVER_DURATION_S,
    _formation_configuration_obstacles,
    _formation_staging_point,
    _prepare,
)


CONFIG_DIR = Path(__file__).parents[1] / 'config'


def test_single_vehicle_affine_transform_degenerates_to_centroid():
    positions = {'cf1': np.asarray([0.0, 0.0, 0.5])}
    model = create_formation(['cf1'], positions, {}, 0.0, True)
    assert model.radius_xy == 0.0
    target = model.positions([1.0, 2.0, 0.5], 1.2, 0.5)
    np.testing.assert_allclose(target['cf1'], [1.0, 2.0, 0.5])


def test_adaptive_scale_compresses_near_box_and_restores_far_away():
    positions = {
        'left': np.asarray([0.0, -0.4, 0.5]),
        'right': np.asarray([0.0, 0.4, 0.5]),
    }
    model = create_formation(list(positions), positions, {}, 0.0, False)
    obstacle = BoxObstacle([1.0, 0.0, 0.5], [0.4, 0.8, 1.0])
    path = build_formation_path(
        [np.asarray([-1.0, 0.0, 0.5]), np.asarray([0.2, 0.0, 0.5])],
        model,
        [obstacle],
        adaptive=True,
        min_scale=0.75,
        influence_distance=1.0,
    )
    assert path.scales[0] == pytest.approx(1.0)
    assert path.scales[1] == pytest.approx(0.75)


def test_swept_pair_separation_is_checked_between_waypoints():
    path = FormationPath(
        centroids=[np.zeros(3), np.zeros(3)],
        headings=[0.0, 0.0],
        scales=[1.0, 1.0],
        targets=[
            {'a': np.asarray([-0.5, 0.0, 0.5]),
             'b': np.asarray([0.5, 0.0, 0.5])},
            {'a': np.asarray([0.5, 0.0, 0.5]),
             'b': np.asarray([-0.5, 0.0, 0.5])},
        ],
    )
    with pytest.raises(FormationError, match='swept separation'):
        validate_formation_path(
            path, [], 0.1, 0.25,
            np.asarray([-2.0, -2.0, 0.0]),
            np.asarray([2.0, 2.0, 1.0]),
        )


def test_staging_uses_first_discrete_member_contact_for_rotated_box():
    positions = {
        'lower': np.asarray([0.0, -0.4, 0.5]),
        'upper': np.asarray([0.0, 0.4, 0.5]),
    }
    model = create_formation(
        list(positions), positions, {}, 0.0, rotate_with_path=False)
    obstacle = BoxObstacle(
        [2.0, 0.2, 0.5], [0.2, 0.2, 1.0], yaw=0.1)
    start = np.asarray([0.0, 0.0])
    goal = np.asarray([4.0, 0.0])
    margin = 0.1
    standoff = 0.2

    staging = _formation_staging_point(
        start, goal, model, [obstacle], 0.5, margin, standoff)
    member_hits = [
        first_path_intersection(
            start + model.offsets[name][:2],
            goal + model.offsets[name][:2],
            obstacle,
            0.5,
            margin,
        )
        for name in model.names
    ]
    first_t = min(hit.t_enter for hit in member_hits if hit is not None)
    expected = start + (
        (first_t * np.linalg.norm(goal - start) - standoff) /
        np.linalg.norm(goal - start)
    ) * (goal - start)
    np.testing.assert_allclose(staging, expected)

    # The old centroid-footprint construction would stop at a protruding OBB
    # corner that neither actual formation member reaches yet.
    center_hit = first_path_intersection(
        start, goal, obstacle, 0.5, margin)
    center_staging_x = center_hit.point_xy[0] - standoff
    assert staging[0] > center_staging_x + 0.15


def test_adaptive_configuration_sampling_returns_half_step_padding():
    positions = {
        'left': np.asarray([0.0, -0.4, 0.5]),
        'center': np.asarray([0.0, 0.0, 0.5]),
        'right': np.asarray([0.0, 0.4, 0.5]),
    }
    model = create_formation(
        list(positions), positions, {}, 0.0, rotate_with_path=False)
    obstacle = BoxObstacle([1.0, 0.0, 0.5], [0.4, 0.8, 1.0])

    translated, padding = _formation_configuration_obstacles(
        model, [obstacle], adaptive=True, min_scale=0.75)

    scale_step = (1.0 - 0.75) / 8.0
    assert padding == pytest.approx(0.5 * scale_step * model.radius_xy)
    assert translated


def test_rotating_configuration_fallback_uses_full_nominal_radius():
    positions = {
        'left': np.asarray([0.0, -0.4, 0.5]),
        'right': np.asarray([0.0, 0.4, 0.5]),
    }
    model = create_formation(
        list(positions), positions, {}, 0.0, rotate_with_path=True)
    obstacle = BoxObstacle([1.0, 0.0, 0.5], [0.4, 0.8, 1.0])

    planning_boxes, padding = _formation_configuration_obstacles(
        model, [obstacle], adaptive=True, min_scale=0.25)

    assert planning_boxes == [obstacle]
    assert padding == pytest.approx(model.radius_xy)


@pytest.mark.parametrize('kind', ['stop', 'avoid'])
@pytest.mark.parametrize('fleet', ['single', 'multi'])
def test_complete_simulation_plans_pass_per_vehicle_checks(kind, fleet):
    config = load_config(str(CONFIG_DIR / f'mission_sim_{fleet}.yaml'))
    names = ['cf1'] if fleet == 'single' else ['cf1', 'cf2', 'cf3']
    starts = [[0.0, 0.0, 0.0]] if fleet == 'single' else [
        [0.0, -0.4, 0.0],
        [0.0, 0.0, 0.0],
        [0.0, 0.4, 0.0],
    ]
    positions = {
        name: np.asarray(point) for name, point in zip(names, starts)
    }
    item = config.obstacles[0]
    obstacle = BoxObstacle(
        item.center_xyz, item.size_xyz, item.yaw_rad, item.name)
    result = _prepare(
        kind,
        config,
        {name: object() for name in names},
        positions,
        [obstacle],
    )
    assert result.formation_path.targets
    assert result.approach_index == 1
    np.testing.assert_allclose(
        result.formation_path.centroids[result.approach_index],
        [0.68, 0.0, 0.5],
    )
    if kind == 'avoid':
        assert result.planner_iterations > 0


def test_primary_obstacle_must_intersect_a_formation_member_route():
    config = load_config(str(CONFIG_DIR / 'mission_sim_multi.yaml'))
    names = ['cf1', 'cf2', 'cf3']
    positions = {
        name: np.asarray(point)
        for name, point in zip(names, [
            [0.0, -0.4, 0.0],
            [0.0, 0.0, 0.0],
            [0.0, 0.4, 0.0],
        ])
    }
    obstacle = BoxObstacle(
        [1.2, 1.4, 0.5], [0.4, 0.2, 1.0],
        name=config.primary_obstacle,
    )

    with pytest.raises(MissionError, match='no formation-member'):
        _prepare(
            'stop',
            config,
            {name: object() for name in names},
            positions,
            [obstacle],
        )


def test_approach_index_shifts_with_prepended_takeoff_state():
    config = load_config(str(CONFIG_DIR / 'mission_sim_multi.yaml'))
    names = ['cf1', 'cf2', 'cf3']
    positions = {
        name: np.asarray(point)
        for name, point in zip(names, [
            [0.0, -0.4, 0.0],
            [0.0, 0.0, 0.0],
            [0.0, 0.4, 0.0],
        ])
    }
    configured_offsets = {
        'cf1': np.asarray([0.0, -0.3, 0.0]),
        'cf2': np.asarray([0.0, 0.0, 0.0]),
        'cf3': np.asarray([0.0, 0.3, 0.0]),
    }
    config = replace(
        config,
        formation=replace(
            config.formation,
            offsets_xyz=configured_offsets,
            adaptive=False,
        ),
    )
    item = config.obstacles[0]
    obstacle = BoxObstacle(
        item.center_xyz, item.size_xyz, item.yaw_rad, item.name)

    result = _prepare(
        'stop',
        config,
        {name: object() for name in names},
        positions,
        [obstacle],
    )

    assert result.approach_index == 2
    np.testing.assert_allclose(
        result.formation_path.centroids[result.approach_index],
        [0.68, 0.0, 0.5],
    )


def test_stop_hover_duration_is_exactly_five_seconds():
    assert STOP_HOVER_DURATION_S == 5.0
