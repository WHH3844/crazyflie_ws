import numpy as np
import pytest

from crazyflie_bi_apf_rrt.geometry import BoxObstacle
from crazyflie_bi_apf_rrt.planner import (
    BiApfRrtPlanner,
    PlannerConfig,
    densify_path,
    path_is_collision_free,
    plan_path,
    shortcut_path,
)


def _detour_config(**overrides):
    values = dict(
        bounds_xy=(-3.0, 3.0, -3.0, 3.0),
        step_size_m=0.25,
        goal_bias=0.2,
        max_iterations=3000,
        clearance_m=0.2,
        densify_spacing_m=0.15,
        random_seed=11,
    )
    values.update(overrides)
    return PlannerConfig(**values)


def test_direct_fast_path_preserves_endpoints_and_spacing():
    config = PlannerConfig(
        bounds_xy=(-2.0, 2.0, -2.0, 2.0),
        densify_spacing_m=0.3,
        random_seed=123,
    )
    result = BiApfRrtPlanner(config).plan(
        [-1.0, -1.0], [1.0, 1.0], [], 1.0
    )
    assert result.success
    assert result.reason == "direct_path"
    assert result.iterations == 0
    assert not result.used_smoothing
    np.testing.assert_array_equal(result.path[0], [-1.0, -1.0])
    np.testing.assert_array_equal(result.path[-1], [1.0, 1.0])
    distances = np.linalg.norm(np.diff(result.path, axis=0), axis=1)
    assert np.max(distances) <= 0.3 + 1.0e-12
    assert np.isinf(result.min_clearance_m)


def test_seeded_bi_apf_rrt_connect_detours_obb_and_is_repeatable():
    obstacle = BoxObstacle([0.0, 0.0, 1.0], [1.0, 2.0, 2.0], name="box")
    config = _detour_config()
    first = plan_path([-2.0, 0.0], [2.0, 0.0], [obstacle], 1.0, config)
    second = plan_path([-2.0, 0.0], [2.0, 0.0], [obstacle], 1.0, config)

    assert first.success
    assert first.reason == "rrt_connect_path"
    assert 0 < first.iterations <= config.max_iterations
    assert first.used_smoothing
    assert first.min_clearance_m >= config.clearance_m - 1.0e-6
    assert path_is_collision_free(
        first.path, [obstacle], 1.0, config.clearance_m
    )
    np.testing.assert_array_equal(first.path, second.path)
    assert first.iterations == second.iterations
    np.testing.assert_array_equal(first.path[0], [-2.0, 0.0])
    np.testing.assert_array_equal(first.path[-1], [2.0, 0.0])


def test_runtime_margin_override_changes_collision_envelope():
    obstacle = BoxObstacle([0.0, 0.8, 1.0], [1.0, 1.0, 2.0])
    config = _detour_config(clearance_m=0.0)
    direct = BiApfRrtPlanner(config).plan(
        [-2.0, 0.0], [2.0, 0.0], [obstacle], 1.0
    )
    inflated = BiApfRrtPlanner(config).plan(
        [-2.0, 0.0], [2.0, 0.0], [obstacle], 1.0, 0.4
    )
    assert direct.reason == "direct_path"
    assert inflated.success
    assert inflated.reason == "rrt_connect_path"
    assert path_is_collision_free(inflated.path, [obstacle], 1.0, 0.4)


def test_vertical_inactive_obstacle_does_not_block_direct_path():
    obstacle = BoxObstacle([0.0, 0.0, 4.0], [1.0, 2.0, 1.0])
    result = plan_path(
        [-2.0, 0.0], [2.0, 0.0], [obstacle], 1.0, _detour_config()
    )
    assert result.success
    assert result.reason == "direct_path"


def test_invalid_endpoints_fail_without_partial_path():
    config = _detour_config()
    obstacle = BoxObstacle([0.0, 0.0, 1.0], [1.0, 1.0, 2.0])
    out_of_bounds = BiApfRrtPlanner(config).plan(
        [-4.0, 0.0], [2.0, 0.0], [obstacle], 1.0
    )
    in_collision = BiApfRrtPlanner(config).plan(
        [0.0, 0.0], [2.0, 0.0], [obstacle], 1.0
    )
    assert not out_of_bounds.success
    assert out_of_bounds.reason == "start_out_of_bounds"
    assert out_of_bounds.path.shape == (0, 2)
    assert not in_collision.success
    assert in_collision.reason == "start_in_collision"
    assert in_collision.path.shape == (0, 2)


def test_max_iterations_failure_for_workspace_spanning_wall():
    wall = BoxObstacle([0.0, 0.0, 1.0], [0.4, 10.0, 2.0])
    config = _detour_config(max_iterations=35, connect_max_steps=30)
    result = BiApfRrtPlanner(config).plan(
        [-2.0, 0.0], [2.0, 0.0], [wall], 1.0
    )
    assert not result.success
    assert result.reason == "max_iterations_exceeded"
    assert result.iterations == config.max_iterations
    assert result.path.shape == (0, 2)


def test_shortcut_never_cuts_obstacle_and_densify_rechecks_cleanly():
    obstacle = BoxObstacle([0.0, 0.0, 1.0], [1.0, 1.0, 2.0])
    raw = np.asarray(
        [
            [-2.0, 0.0],
            [-1.0, 1.0],
            [0.0, 1.0],
            [1.0, 1.0],
            [2.0, 0.0],
        ]
    )
    shortened = shortcut_path(raw, [obstacle], 1.0, 0.1)
    dense = densify_path(shortened, 0.1)
    assert shortened.shape[0] < raw.shape[0]
    assert shortened.shape[0] > 2
    np.testing.assert_array_equal(shortened[0], raw[0])
    np.testing.assert_array_equal(shortened[-1], raw[-1])
    assert path_is_collision_free(shortened, [obstacle], 1.0, 0.1)
    assert path_is_collision_free(dense, [obstacle], 1.0, 0.1)


def test_config_from_yaml_mapping_aliases_and_validation():
    config = PlannerConfig.from_mapping(
        {
            "bounds": [-2.0, 2.0, -1.0, 1.0],
            "step_size": 0.3,
            "connect_distance_m": 0.4,
            "clearance": 0.25,
            "attraction_gain": 0.0,
            "repulsion_gain": 0.0,
            "shortcut_iterations": 20,
            "waypoint_spacing_m": 0.12,
            "seed": 9,
        }
    )
    assert config.bounds_xy == (-2.0, 2.0, -1.0, 1.0)
    assert config.step_size_m == pytest.approx(0.3)
    assert config.connect_distance_m == pytest.approx(0.4)
    assert config.clearance_m == pytest.approx(0.25)
    assert config.apf_attraction_gain == pytest.approx(0.0)
    assert config.apf_repulsion_gain == pytest.approx(0.0)
    assert config.shortcut_iterations == 20
    assert config.densify_spacing_m == pytest.approx(0.12)
    assert config.random_seed == 9
    with pytest.raises(ValueError):
        PlannerConfig(bounds_xy=(1.0, -1.0, -1.0, 1.0))
    with pytest.raises(ValueError):
        PlannerConfig(goal_bias=1.1)
