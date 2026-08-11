"""Offline, paper-style plots for planned and measured formation tracks.

This module deliberately has no ROS dependency and does not issue flight
commands.  Stop and avoidance missions use separate public entry points so a
stop trajectory cannot accidentally be presented as a completed avoidance
trajectory (or vice versa).
"""

from __future__ import annotations

from dataclasses import dataclass
from itertools import combinations
from numbers import Integral
from pathlib import Path
from typing import Mapping, Optional, Sequence

from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
from matplotlib.patches import Polygon
import matplotlib.cm as cm
import numpy as np

from .formation import FormationPath
from .geometry import BoxObstacle


__all__ = [
    'PlotArtifacts',
    'TrajectoryDiagnostics',
    'TrajectoryPlotError',
    'save_avoid_trajectory_plot',
    'save_stop_trajectory_plot',
    'trajectory_diagnostics',
]


class TrajectoryPlotError(ValueError):
    """Raised when trajectory data cannot be plotted unambiguously."""


@dataclass(frozen=True)
class TrajectoryDiagnostics:
    """Numerical series shown in the lower subplot."""

    cumulative_distance_m: np.ndarray
    formation_scale: np.ndarray
    minimum_pair_distance_m: np.ndarray


@dataclass(frozen=True)
class PlotArtifacts:
    """Files and diagnostics produced by one plotting call."""

    png_path: Path
    svg_path: Path
    diagnostics: TrajectoryDiagnostics


def _readonly(values) -> np.ndarray:
    result = np.asarray(values, dtype=float)
    result.flags.writeable = False
    return result


def _validated_path(path: FormationPath):
    if not isinstance(path, FormationPath):
        raise TrajectoryPlotError('formation_path must be a FormationPath')
    count = len(path.centroids)
    if count < 2:
        raise TrajectoryPlotError(
            'formation_path must contain at least two waypoints')
    if not (
            len(path.headings) == count
            and len(path.scales) == count
            and len(path.targets) == count):
        raise TrajectoryPlotError(
            'centroids, headings, scales, and targets must have equal length')

    centroids = np.asarray(path.centroids, dtype=float)
    headings = np.asarray(path.headings, dtype=float)
    scales = np.asarray(path.scales, dtype=float)
    if centroids.shape != (count, 3) or not np.all(np.isfinite(centroids)):
        raise TrajectoryPlotError('centroids must be finite XYZ vectors')
    if headings.shape != (count,) or not np.all(np.isfinite(headings)):
        raise TrajectoryPlotError('headings must be finite scalars')
    if (
            scales.shape != (count,)
            or not np.all(np.isfinite(scales))
            or np.any(scales <= 0.0)
            or np.any(scales > 1.0)):
        raise TrajectoryPlotError('scales must be finite and in (0, 1]')

    names = tuple(path.targets[0])
    if not names:
        raise TrajectoryPlotError('formation targets must not be empty')
    expected_names = set(names)
    tracks = {name: [] for name in names}
    for index, targets in enumerate(path.targets):
        if set(targets) != expected_names:
            raise TrajectoryPlotError(
                f'target names change at waypoint {index}')
        for name in names:
            point = np.asarray(targets[name], dtype=float)
            if point.shape != (3,) or not np.all(np.isfinite(point)):
                raise TrajectoryPlotError(
                    f'{name} target {index} must be a finite XYZ vector')
            tracks[name].append(point)
    return centroids, scales, {
        name: np.asarray(points, dtype=float)
        for name, points in tracks.items()
    }


def trajectory_diagnostics(
        formation_path: FormationPath) -> TrajectoryDiagnostics:
    """Compute distance, scale, and waypoint-wise minimum pair distance."""
    centroids, scales, tracks = _validated_path(formation_path)
    segment_lengths = np.linalg.norm(
        np.diff(centroids[:, :2], axis=0), axis=1)
    cumulative = np.concatenate(([0.0], np.cumsum(segment_lengths)))

    names = tuple(tracks)
    minimum_pair = np.full(len(centroids), np.nan)
    if len(names) >= 2:
        for index in range(len(centroids)):
            minimum_pair[index] = min(
                float(np.linalg.norm(
                    tracks[first][index] - tracks[second][index]))
                for first, second in combinations(names, 2)
            )
    return TrajectoryDiagnostics(
        cumulative_distance_m=_readonly(cumulative),
        formation_scale=_readonly(scales.copy()),
        minimum_pair_distance_m=_readonly(minimum_pair),
    )


def _validated_obstacles(obstacles) -> tuple[BoxObstacle, ...]:
    try:
        result = tuple(obstacles)
    except TypeError as error:
        raise TrajectoryPlotError(
            'obstacles must be an iterable of BoxObstacle values') from error
    if not all(isinstance(item, BoxObstacle) for item in result):
        raise TrajectoryPlotError(
            'obstacles must contain only BoxObstacle values')
    return result


def _validated_actual_tracks(actual_tracks):
    if actual_tracks is None:
        return {}
    if not isinstance(actual_tracks, Mapping):
        raise TrajectoryPlotError('actual_tracks must be a name-to-track map')
    result = {}
    for raw_name, values in actual_tracks.items():
        name = str(raw_name)
        points = np.asarray(values, dtype=float)
        if (
                points.ndim != 2
                or points.shape[0] < 1
                or points.shape[1] not in (2, 3)
                or not np.all(np.isfinite(points))):
            raise TrajectoryPlotError(
                f'actual track {name} must be a finite N-by-2 or N-by-3 '
                'array')
        result[name] = points.copy()
    return result


def _validate_common(
        formation_path, obstacles, margin_m, approach_index,
        actual_tracks, mission_kind, planning_margin_m):
    centroids, scales, planned_tracks = _validated_path(formation_path)
    obstacle_list = _validated_obstacles(obstacles)
    try:
        margin = float(margin_m)
    except (TypeError, ValueError) as error:
        raise TrajectoryPlotError(
            'margin_m must be finite and non-negative') from error
    if not np.isfinite(margin) or margin < 0.0:
        raise TrajectoryPlotError('margin_m must be finite and non-negative')
    if planning_margin_m is None:
        planning_margin = margin
    else:
        try:
            planning_margin = float(planning_margin_m)
        except (TypeError, ValueError) as error:
            raise TrajectoryPlotError(
                'planning_margin_m must be finite and non-negative'
            ) from error
        if not np.isfinite(planning_margin) or planning_margin < 0.0:
            raise TrajectoryPlotError(
                'planning_margin_m must be finite and non-negative')
        if planning_margin < margin:
            raise TrajectoryPlotError(
                'planning_margin_m must be greater than or equal to '
                'margin_m')
    if (
            isinstance(approach_index, bool)
            or not isinstance(approach_index, Integral)):
        raise TrajectoryPlotError('approach_index must be an integer')
    approach = int(approach_index)
    if not 0 < approach < len(centroids):
        raise TrajectoryPlotError(
            'approach_index must identify a waypoint after the start')

    final_index = len(centroids) - 1
    if mission_kind == 'stop' and approach != final_index:
        raise TrajectoryPlotError(
            'stop plot requires the obstacle-front waypoint to be the '
            'trajectory endpoint')
    if mission_kind == 'avoid' and approach >= final_index:
        raise TrajectoryPlotError(
            'avoid plot requires a distinct endpoint after the '
            'obstacle-front waypoint')
    return (
        centroids,
        scales,
        planned_tracks,
        obstacle_list,
        margin,
        planning_margin,
        approach,
        _validated_actual_tracks(actual_tracks),
    )


def _output_paths(output_prefix) -> tuple[Path, Path]:
    prefix = Path(output_prefix).expanduser()
    if prefix.suffix.lower() in {'.png', '.svg'}:
        prefix = prefix.with_suffix('')
    if not prefix.name:
        raise TrajectoryPlotError('output_prefix must include a file name')
    prefix.parent.mkdir(parents=True, exist_ok=True)
    return prefix.with_suffix('.png'), prefix.with_suffix('.svg')


def _snapshot_indices(count: int, approach: int, mission_kind: str):
    indices = {0, approach, count - 1}
    if mission_kind == 'avoid' and count - approach > 2:
        indices.add((approach + count - 1) // 2)
    return tuple(sorted(indices))


def _plot_obstacles(axis, obstacles, emergency_margin, planning_margin):
    for index, obstacle in enumerate(obstacles):
        physical = Polygon(
            obstacle.vertices_xy(0.0),
            closed=True,
            facecolor='#8f8f8f',
            edgecolor='#222222',
            linewidth=1.2,
            alpha=0.75,
            label='Physical obstacle' if index == 0 else None,
            zorder=2,
        )
        emergency = Polygon(
            obstacle.vertices_xy(emergency_margin),
            closed=True,
            fill=False,
            edgecolor='#d62728',
            linestyle='--',
            linewidth=1.4,
            label='Emergency safety outline' if index == 0 else None,
            zorder=2,
        )
        if planning_margin > emergency_margin:
            planning = Polygon(
                obstacle.vertices_xy(planning_margin),
                closed=True,
                fill=False,
                edgecolor='#ff7f0e',
                linestyle='-.',
                linewidth=1.4,
                label=(
                    'Planning clearance outline'
                    if index == 0 else None
                ),
                zorder=2,
            )
            axis.add_patch(planning)
        axis.add_patch(emergency)
        axis.add_patch(physical)
        axis.text(
            obstacle.center[0],
            obstacle.center[1],
            obstacle.name,
            fontsize=8,
            horizontalalignment='center',
            verticalalignment='center',
            zorder=3,
        )


def _plot_centroid(axis, centroids, approach, mission_kind):
    if mission_kind == 'stop':
        axis.plot(
            centroids[:, 0],
            centroids[:, 1],
            color='#111111',
            linestyle='--',
            linewidth=2.0,
            label='Planned centroid (stop)',
            zorder=4,
        )
    else:
        axis.plot(
            centroids[:approach + 1, 0],
            centroids[:approach + 1, 1],
            color='#111111',
            linestyle='--',
            linewidth=1.8,
            label='Approach route',
            zorder=4,
        )
        axis.plot(
            centroids[approach:, 0],
            centroids[approach:, 1],
            color='#174a7e',
            linewidth=2.4,
            label='Avoidance route',
            zorder=4,
        )


def _plot_planned_tracks(axis, planned_tracks):
    color_map = cm.get_cmap('tab10')
    colors = {}
    for index, (name, points) in enumerate(planned_tracks.items()):
        color = color_map(index % 10)
        colors[name] = color
        axis.plot(
            points[:, 0],
            points[:, 1],
            color=color,
            linewidth=1.45,
            alpha=0.9,
            label=f'Planned {name}',
            zorder=4,
        )
    return colors


def _plot_actual_tracks(axis, actual_tracks, colors):
    for name, points in actual_tracks.items():
        color = colors.get(name, '#9467bd')
        axis.plot(
            points[:, 0],
            points[:, 1],
            color=color,
            linestyle=':',
            linewidth=2.0,
            alpha=0.9,
            label=f'Actual {name}',
            zorder=5,
        )


def _plot_snapshots(
        axis, centroids, planned_tracks, approach, mission_kind, colors):
    for snapshot_number, index in enumerate(_snapshot_indices(
            len(centroids), approach, mission_kind)):
        center = centroids[index, :2]
        for name, points in planned_tracks.items():
            point = points[index, :2]
            axis.plot(
                [center[0], point[0]],
                [center[1], point[1]],
                color=colors[name],
                linewidth=0.8,
                alpha=0.38,
                zorder=3,
            )
            axis.scatter(
                point[0],
                point[1],
                s=22,
                facecolor='white',
                edgecolor=colors[name],
                linewidth=1.0,
                zorder=6,
            )
        axis.scatter(
            center[0],
            center[1],
            s=13,
            color='#111111',
            zorder=6,
            label=(
                'Formation snapshots'
                if snapshot_number == 0 else None
            ),
        )


def _plot_landmarks(axis, centroids, approach, mission_kind):
    axis.scatter(
        centroids[0, 0],
        centroids[0, 1],
        marker='o',
        s=65,
        facecolor='#2ca02c',
        edgecolor='white',
        linewidth=0.8,
        label='Start',
        zorder=7,
    )
    axis.scatter(
        centroids[approach, 0],
        centroids[approach, 1],
        marker='D',
        s=68,
        facecolor='#ff7f0e',
        edgecolor='white',
        linewidth=0.8,
        label=(
            'Obstacle-front endpoint'
            if mission_kind == 'stop'
            else 'Obstacle-front point'
        ),
        zorder=7,
    )
    if mission_kind == 'avoid':
        axis.scatter(
            centroids[-1, 0],
            centroids[-1, 1],
            marker='*',
            s=115,
            facecolor='#1f77b4',
            edgecolor='white',
            linewidth=0.8,
            label='Goal',
            zorder=7,
        )


def _set_xy_limits(axis, centroids, planned_tracks, obstacles, margin,
                   actual_tracks):
    values = [centroids[:, :2]]
    values.extend(points[:, :2] for points in planned_tracks.values())
    values.extend(points[:, :2] for points in actual_tracks.values())
    values.extend(obstacle.vertices_xy(margin) for obstacle in obstacles)
    points = np.vstack(values)
    lower = np.min(points, axis=0)
    upper = np.max(points, axis=0)
    span = np.maximum(upper - lower, 0.5)
    padding = 0.10 * span
    axis.set_xlim(lower[0] - padding[0], upper[0] + padding[0])
    axis.set_ylim(lower[1] - padding[1], upper[1] + padding[1])


def _plot_diagnostics(axis, diagnostics, approach, mission_kind):
    distance = diagnostics.cumulative_distance_m
    scale = diagnostics.formation_scale
    pair = diagnostics.minimum_pair_distance_m
    axis.plot(
        distance,
        scale,
        color='#1f77b4',
        marker='o',
        markersize=3.2,
        linewidth=1.7,
        label='Formation scale',
    )
    axis.set_xlabel('Centroid path distance (m)')
    axis.set_ylabel('Formation scale', color='#1f77b4')
    axis.tick_params(axis='y', labelcolor='#1f77b4')
    axis.grid(True, alpha=0.25)
    axis.axvline(
        distance[approach],
        color='#ff7f0e',
        linestyle='--',
        linewidth=1.0,
        label='Obstacle-front point',
    )

    pair_axis = axis.twinx()
    if np.any(np.isfinite(pair)):
        pair_axis.plot(
            distance,
            pair,
            color='#c51b7d',
            marker='s',
            markersize=3.0,
            linewidth=1.5,
            label='Minimum pair distance',
        )
    else:
        pair_axis.text(
            0.99,
            0.08,
            'Minimum pair distance: N/A (single vehicle)',
            transform=pair_axis.transAxes,
            horizontalalignment='right',
            color='#c51b7d',
            fontsize=8,
        )
    pair_axis.set_ylabel('Minimum pair distance (m)', color='#c51b7d')
    pair_axis.tick_params(axis='y', labelcolor='#c51b7d')

    handles, labels = axis.get_legend_handles_labels()
    pair_handles, pair_labels = pair_axis.get_legend_handles_labels()
    axis.legend(
        handles + pair_handles,
        labels + pair_labels,
        loc='best',
        fontsize=8,
        framealpha=0.9,
    )
    axis.set_title(
        'Stop diagnostics' if mission_kind == 'stop'
        else 'Avoidance diagnostics')


def _save_plot(
        mission_kind: str,
        formation_path: FormationPath,
        obstacles: Sequence[BoxObstacle],
        margin_m: float,
        approach_index: int,
        output_prefix: str | Path,
        actual_tracks: Optional[
            Mapping[str, Sequence[Sequence[float]]]
        ] = None,
        title: Optional[str] = None,
        dpi: int = 180,
        planning_margin_m: Optional[float] = None) -> PlotArtifacts:
    (
        centroids,
        _scales,
        planned_tracks,
        obstacle_list,
        margin,
        planning_margin,
        approach,
        measured_tracks,
    ) = _validate_common(
        formation_path,
        obstacles,
        margin_m,
        approach_index,
        actual_tracks,
        mission_kind,
        planning_margin_m,
    )
    resolution = int(dpi)
    if resolution < 72:
        raise TrajectoryPlotError('dpi must be at least 72')
    png_path, svg_path = _output_paths(output_prefix)
    diagnostics = trajectory_diagnostics(formation_path)

    figure = Figure(figsize=(10.5, 8.0), constrained_layout=True)
    FigureCanvasAgg(figure)
    grid = figure.add_gridspec(2, 1, height_ratios=(2.3, 1.0))
    trajectory_axis = figure.add_subplot(grid[0])
    diagnostics_axis = figure.add_subplot(grid[1])

    _plot_obstacles(
        trajectory_axis,
        obstacle_list,
        margin,
        planning_margin,
    )
    _plot_centroid(
        trajectory_axis, centroids, approach, mission_kind)
    colors = _plot_planned_tracks(trajectory_axis, planned_tracks)
    _plot_actual_tracks(trajectory_axis, measured_tracks, colors)
    _plot_snapshots(
        trajectory_axis,
        centroids,
        planned_tracks,
        approach,
        mission_kind,
        colors,
    )
    _plot_landmarks(
        trajectory_axis, centroids, approach, mission_kind)
    _set_xy_limits(
        trajectory_axis,
        centroids,
        planned_tracks,
        obstacle_list,
        planning_margin,
        measured_tracks,
    )
    trajectory_axis.set_aspect('equal', adjustable='box')
    trajectory_axis.set_xlabel('World x (m)')
    trajectory_axis.set_ylabel('World y (m)')
    trajectory_axis.grid(True, alpha=0.22)
    trajectory_axis.set_title(
        title or (
            'Stop mission trajectory and formation snapshots'
            if mission_kind == 'stop'
            else 'Avoidance trajectory and formation snapshots'
        )
    )
    trajectory_axis.legend(
        loc='best', fontsize=7.5, framealpha=0.92, ncol=2)
    _plot_diagnostics(
        diagnostics_axis, diagnostics, approach, mission_kind)

    figure.savefig(png_path, dpi=resolution, format='png')
    figure.savefig(svg_path, format='svg')
    figure.clear()
    return PlotArtifacts(png_path, svg_path, diagnostics)


def save_stop_trajectory_plot(
        formation_path: FormationPath,
        obstacles: Sequence[BoxObstacle],
        margin_m: float,
        approach_index: int,
        output_prefix: str | Path,
        *,
        planning_margin_m: Optional[float] = None,
        actual_tracks: Optional[
            Mapping[str, Sequence[Sequence[float]]]
        ] = None,
        title: Optional[str] = None,
        dpi: int = 180) -> PlotArtifacts:
    """Save PNG/SVG figures for a stop-hover-land trajectory.

    The obstacle-front waypoint must be the last planned waypoint.  The figure
    therefore never labels a later goal or avoidance segment.
    ``planning_margin_m`` may add a larger, separately labelled planning
    outline; when omitted, only the emergency ``margin_m`` outline is drawn.
    """
    return _save_plot(
        'stop',
        formation_path,
        obstacles,
        margin_m,
        approach_index,
        output_prefix,
        actual_tracks,
        title,
        dpi,
        planning_margin_m,
    )


def save_avoid_trajectory_plot(
        formation_path: FormationPath,
        obstacles: Sequence[BoxObstacle],
        margin_m: float,
        approach_index: int,
        output_prefix: str | Path,
        *,
        planning_margin_m: Optional[float] = None,
        actual_tracks: Optional[
            Mapping[str, Sequence[Sequence[float]]]
        ] = None,
        title: Optional[str] = None,
        dpi: int = 180) -> PlotArtifacts:
    """Save PNG/SVG figures for approach, avoidance, and goal trajectory.

    The obstacle-front waypoint must precede a distinct final waypoint.  The
    approach and avoidance portions are drawn as separately labelled lines.
    ``planning_margin_m`` may add a larger, separately labelled planning
    outline; when omitted, only the emergency ``margin_m`` outline is drawn.
    """
    return _save_plot(
        'avoid',
        formation_path,
        obstacles,
        margin_m,
        approach_index,
        output_prefix,
        actual_tracks,
        title,
        dpi,
        planning_margin_m,
    )
