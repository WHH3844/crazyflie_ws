from pathlib import Path

from matplotlib.figure import Figure
import numpy as np
import pytest

from crazyflie_bi_apf_rrt.formation import FormationPath
from crazyflie_bi_apf_rrt.geometry import BoxObstacle
from crazyflie_bi_apf_rrt.paper_plot import (
    TrajectoryPlotError,
    _set_xy_limits,
    save_avoid_trajectory_plot,
    save_stop_trajectory_plot,
    trajectory_diagnostics,
)


def _formation_path(centroids, scales):
    centers = [np.asarray([x, y, 0.5]) for x, y in centroids]
    targets = []
    for center, scale in zip(centers, scales):
        targets.append({
            'cf1': center + np.asarray([0.0, -0.2 * scale, 0.0]),
            'cf2': center + np.asarray([0.0, 0.2 * scale, 0.0]),
        })
    return FormationPath(
        centroids=centers,
        headings=[0.0] * len(centers),
        scales=list(scales),
        targets=targets,
    )


def _assert_plot_files(artifacts):
    assert artifacts.png_path.is_file()
    assert artifacts.svg_path.is_file()
    assert artifacts.png_path.read_bytes().startswith(b'\x89PNG\r\n\x1a\n')
    svg = artifacts.svg_path.read_text(encoding='utf-8')
    assert '<svg' in svg
    assert 'Physical obstacle' in svg
    assert 'Emergency safety outline' in svg
    assert 'Formation scale' in svg
    assert 'Minimum pair distance' in svg
    return svg


def test_stop_plot_outputs_png_svg_without_goal_or_avoidance(tmp_path):
    path = _formation_path(
        [(0.0, 0.0), (0.45, 0.0)],
        [1.0, 0.8],
    )
    obstacle = BoxObstacle(
        [1.0, 0.0, 0.5], [0.3, 0.6, 1.0], yaw=0.15)

    artifacts = save_stop_trajectory_plot(
        path,
        [obstacle],
        0.12,
        1,
        tmp_path / 'stop_trajectory',
    )

    svg = _assert_plot_files(artifacts)
    assert 'Planned centroid (stop)' in svg
    assert 'Obstacle-front endpoint' in svg
    assert 'Obstacle-front point' in svg
    assert 'Avoidance route' not in svg
    assert '<!-- Goal -->' not in svg


def test_avoid_plot_outputs_split_route_and_actual_tracks(tmp_path):
    path = _formation_path(
        [
            (0.0, 0.0),
            (0.45, 0.0),
            (0.65, -0.7),
            (1.5, -0.7),
            (2.0, 0.0),
        ],
        [1.0, 0.9, 0.7, 0.8, 1.0],
    )
    obstacle = BoxObstacle(
        [1.0, 0.0, 0.5], [0.4, 0.7, 1.0], yaw=0.2)
    actual = {
        'cf1': np.asarray([
            [0.0, -0.2],
            [0.7, -0.85],
            [2.0, -0.2],
        ]),
    }

    artifacts = save_avoid_trajectory_plot(
        path,
        [obstacle],
        0.1,
        1,
        tmp_path / 'avoid_trajectory.svg',
        actual_tracks=actual,
    )

    svg = _assert_plot_files(artifacts)
    assert artifacts.png_path == Path(tmp_path / 'avoid_trajectory.png')
    assert 'Approach route' in svg
    assert 'Avoidance route' in svg
    assert 'Actual cf1' in svg
    assert '<!-- Goal -->' in svg


def test_larger_planning_margin_adds_second_outline(tmp_path):
    path = _formation_path(
        [(0.0, 0.0), (0.4, 0.0), (1.2, 0.5)],
        [1.0, 0.8, 1.0],
    )
    obstacle = BoxObstacle(
        [0.8, 0.2, 0.5], [0.3, 0.5, 1.0], yaw=0.2)

    artifacts = save_avoid_trajectory_plot(
        path,
        [obstacle],
        0.1,
        1,
        tmp_path / 'dual_outline',
        planning_margin_m=0.25,
    )

    svg = _assert_plot_files(artifacts)
    assert 'Planning clearance outline' in svg


def test_default_or_equal_planning_margin_keeps_single_outline(tmp_path):
    path = _formation_path(
        [(0.0, 0.0), (0.4, 0.0)], [1.0, 1.0])
    obstacle = BoxObstacle(
        [0.8, 0.0, 0.5], [0.2, 0.4, 1.0], yaw=0.0)

    default_artifacts = save_stop_trajectory_plot(
        path, [obstacle], 0.1, 1, tmp_path / 'default_margin')
    equal_artifacts = save_stop_trajectory_plot(
        path,
        [obstacle],
        0.1,
        1,
        tmp_path / 'equal_margin',
        planning_margin_m=0.1,
    )

    for artifacts in (default_artifacts, equal_artifacts):
        svg = _assert_plot_files(artifacts)
        assert 'Planning clearance outline' not in svg


@pytest.mark.parametrize('planning_margin', [np.nan, np.inf, -0.01])
def test_planning_margin_must_be_finite_and_nonnegative(
        tmp_path, planning_margin):
    path = _formation_path(
        [(0.0, 0.0), (0.4, 0.0)], [1.0, 1.0])

    with pytest.raises(
            TrajectoryPlotError,
            match='planning_margin_m must be finite and non-negative'):
        save_stop_trajectory_plot(
            path,
            [],
            0.1,
            1,
            tmp_path / 'invalid_planning_margin',
            planning_margin_m=planning_margin,
        )


def test_planning_margin_cannot_be_smaller_than_emergency_margin(tmp_path):
    path = _formation_path(
        [(0.0, 0.0), (0.4, 0.0)], [1.0, 1.0])

    with pytest.raises(TrajectoryPlotError, match='greater than or equal'):
        save_stop_trajectory_plot(
            path,
            [],
            0.1,
            1,
            tmp_path / 'planning_inside_emergency',
            planning_margin_m=0.09,
        )


def test_xy_limits_include_larger_planning_outline():
    figure = Figure()
    axis = figure.subplots()
    centroids = np.asarray([[0.0, 0.0], [0.1, 0.0]])
    obstacle = BoxObstacle(
        [0.0, 0.0, 0.5], [0.2, 0.2, 1.0], yaw=0.3)
    planning_vertices = obstacle.vertices_xy(0.5)

    _set_xy_limits(
        axis,
        centroids,
        {},
        [obstacle],
        0.5,
        {},
    )

    x_limits = axis.get_xlim()
    y_limits = axis.get_ylim()
    assert x_limits[0] < np.min(planning_vertices[:, 0])
    assert x_limits[1] > np.max(planning_vertices[:, 0])
    assert y_limits[0] < np.min(planning_vertices[:, 1])
    assert y_limits[1] > np.max(planning_vertices[:, 1])


def test_diagnostics_report_scale_and_minimum_pair_distance():
    path = _formation_path(
        [(0.0, 0.0), (0.3, 0.4), (1.3, 0.4)],
        [1.0, 0.75, 0.5],
    )

    diagnostics = trajectory_diagnostics(path)

    np.testing.assert_allclose(
        diagnostics.cumulative_distance_m, [0.0, 0.5, 1.5])
    np.testing.assert_allclose(
        diagnostics.formation_scale, [1.0, 0.75, 0.5])
    np.testing.assert_allclose(
        diagnostics.minimum_pair_distance_m, [0.4, 0.3, 0.2])
    assert not diagnostics.formation_scale.flags.writeable


def test_single_vehicle_plot_marks_pair_distance_not_applicable(tmp_path):
    centers = [
        np.asarray([0.0, 0.0, 0.5]),
        np.asarray([0.4, 0.0, 0.5]),
        np.asarray([1.0, 0.4, 0.5]),
    ]
    path = FormationPath(
        centroids=centers,
        headings=[0.0, 0.0, 0.3],
        scales=[1.0, 1.0, 1.0],
        targets=[{'cf1': center.copy()} for center in centers],
    )

    artifacts = save_avoid_trajectory_plot(
        path, [], 0.1, 1, tmp_path / 'single_avoid')

    svg = artifacts.svg_path.read_text(encoding='utf-8')
    assert 'Minimum pair distance: N/A (single vehicle)' in svg
    assert np.all(np.isnan(
        artifacts.diagnostics.minimum_pair_distance_m))


def test_stop_and_avoid_plot_contracts_are_strictly_separate(tmp_path):
    stop_path = _formation_path(
        [(0.0, 0.0), (0.4, 0.0)], [1.0, 1.0])
    avoid_path = _formation_path(
        [(0.0, 0.0), (0.4, 0.0), (1.0, 0.5)],
        [1.0, 0.8, 1.0],
    )

    with pytest.raises(TrajectoryPlotError, match='distinct endpoint'):
        save_avoid_trajectory_plot(
            stop_path, [], 0.1, 1, tmp_path / 'invalid_avoid')
    with pytest.raises(TrajectoryPlotError, match='trajectory endpoint'):
        save_stop_trajectory_plot(
            avoid_path, [], 0.1, 1, tmp_path / 'invalid_stop')
