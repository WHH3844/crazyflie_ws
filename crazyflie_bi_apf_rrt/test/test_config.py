import math
from pathlib import Path

import numpy as np
import pytest
import yaml

from crazyflie_bi_apf_rrt.config import ConfigError, load_config


CONFIG_DIR = Path(__file__).parents[1] / 'config'


@pytest.mark.parametrize('path', sorted(CONFIG_DIR.glob('mission_*.yaml')))
def test_shipped_mission_configs_are_valid(path):
    config = load_config(str(path))
    assert config.obstacles
    assert config.primary_obstacle in {item.name for item in config.obstacles}
    assert config.goal_xyz[2] == pytest.approx(config.flight.height_m)
    assert config.figures.dpi >= 72


def test_three_stool_configs_enable_paper_figures_at_04_m():
    for name in ('mission_mocap_single.yaml', 'mission_mocap_multi.yaml'):
        config = load_config(str(CONFIG_DIR / name))
        assert config.flight.height_m == pytest.approx(0.40)
        assert config.goal_xyz[2] == pytest.approx(0.40)
        assert config.flight.approach_hover_s == pytest.approx(0.0)
        assert (
            config.safety.vehicle_radius_m
            + config.safety.obstacle_clearance_m
        ) == pytest.approx(0.17)
        assert config.safety.tracking_reserve_m == pytest.approx(0.07)
        assert config.safety.obstacle_clearance_m + 1e-9 >= (
            config.safety.emergency_obstacle_clearance_m
            + config.safety.tracking_reserve_m
        )
        assert config.figures.enabled


def test_three_stool_configs_form_the_calibrated_corner_contact_u_shape():
    snapshot = yaml.safe_load(
        (CONFIG_DIR / 'three_stools_pose_snapshot.yaml').read_text())
    configs = [
        load_config(str(CONFIG_DIR / name))
        for name in ('mission_mocap_single.yaml',
                     'mission_mocap_multi.yaml')
    ]
    expected_sizes = {
        'obstacle1': np.asarray([0.33, 0.23, 0.45]),
        'obstacle2': np.asarray([0.23, 0.33, 0.45]),
        'obstacle3': np.asarray([0.33, 0.23, 0.45]),
    }

    resolved_sets = []
    for config in configs:
        assert config.primary_obstacle == 'obstacle2'
        resolved = {}
        for obstacle in config.obstacles:
            raw = snapshot['rigid_bodies'][obstacle.name]
            origin = np.asarray(raw['rigid_origin_xyz_m'], dtype=float)
            raw_yaw = float(raw['rigid_yaw_rad'])
            cosine, sine = math.cos(raw_yaw), math.sin(raw_yaw)
            rotation = np.asarray([[cosine, -sine], [sine, cosine]])
            center = origin.copy()
            center[:2] += rotation @ obstacle.center_offset_xyz[:2]
            center[2] += obstacle.center_offset_xyz[2]
            geometry_yaw = (
                raw_yaw + obstacle.geometry_yaw_offset_rad + math.pi
            ) % (2.0 * math.pi) - math.pi
            resolved[obstacle.name] = (center, geometry_yaw)
            assert obstacle.size_xyz == pytest.approx(
                expected_sizes[obstacle.name])
        resolved_sets.append(resolved)

    for name in expected_sizes:
        assert resolved_sets[0][name][0] == pytest.approx(
            resolved_sets[1][name][0])
        yaw_error = (
            resolved_sets[0][name][1] - resolved_sets[1][name][1]
            + math.pi
        ) % (2.0 * math.pi) - math.pi
        assert yaw_error == pytest.approx(0.0, abs=1e-12)

    resolved = resolved_sets[0]
    anchor_center, anchor_yaw = resolved['obstacle2']
    cosine, sine = math.cos(anchor_yaw), math.sin(anchor_yaw)
    world_to_anchor = np.asarray([[cosine, sine], [-sine, cosine]])
    local_centers = {
        name: world_to_anchor @ (value[0][:2] - anchor_center[:2])
        for name, value in resolved.items()
    }
    assert local_centers['obstacle1'] == pytest.approx(
        [-0.28, 0.28], abs=1e-6)
    assert local_centers['obstacle2'] == pytest.approx([0.0, 0.0])
    assert local_centers['obstacle3'] == pytest.approx(
        [-0.28, -0.28], abs=1e-6)
    for name in ('obstacle1', 'obstacle3'):
        parallel_error = (
            resolved[name][1] - anchor_yaw + math.pi / 2.0
        ) % math.pi - math.pi / 2.0
        assert parallel_error == pytest.approx(0.0, abs=1e-6)


def test_missing_obstacle_size_fails_closed(tmp_path):
    raw = yaml.safe_load(
        (CONFIG_DIR / 'mission_fixed_single.yaml').read_text())
    del raw['obstacles'][0]['size_xyz']
    path = tmp_path / 'invalid.yaml'
    path.write_text(yaml.safe_dump(raw))
    with pytest.raises(ConfigError, match='size_xyz'):
        load_config(str(path))


def test_nonfinite_geometry_yaw_offset_fails_closed(tmp_path):
    raw = yaml.safe_load(
        (CONFIG_DIR / 'mission_fixed_single.yaml').read_text())
    raw['obstacles'][0]['geometry_yaw_offset_rad'] = float('inf')
    path = tmp_path / 'invalid_yaw.yaml'
    path.write_text(yaml.safe_dump(raw))
    with pytest.raises(ConfigError, match='yaw values'):
        load_config(str(path))


def test_invalid_workspace_and_scale_are_rejected(tmp_path):
    raw = yaml.safe_load(
        (CONFIG_DIR / 'mission_fixed_single.yaml').read_text())
    raw['safety']['workspace_min_xyz'][0] = 5.0
    raw['formation']['min_scale'] = 0.0
    path = tmp_path / 'invalid.yaml'
    path.write_text(yaml.safe_dump(raw))
    with pytest.raises(ConfigError):
        load_config(str(path))


def test_tracking_reserve_defaults_to_five_centimetres(tmp_path):
    raw = yaml.safe_load(
        (CONFIG_DIR / 'mission_fixed_single.yaml').read_text())
    raw['safety'].pop('tracking_reserve_m', None)
    path = tmp_path / 'default_tracking_reserve.yaml'
    path.write_text(yaml.safe_dump(raw))

    config = load_config(str(path))

    assert config.safety.tracking_reserve_m == pytest.approx(0.05)


@pytest.mark.parametrize('value', [-0.001, float('nan'), float('inf')])
def test_tracking_reserve_must_be_finite_and_nonnegative(
        tmp_path, value):
    raw = yaml.safe_load(
        (CONFIG_DIR / 'mission_fixed_single.yaml').read_text())
    raw['safety']['tracking_reserve_m'] = value
    path = tmp_path / 'invalid_tracking_reserve.yaml'
    path.write_text(yaml.safe_dump(raw))

    with pytest.raises(ConfigError, match='tracking_reserve_m'):
        load_config(str(path))


def test_planning_clearance_must_cover_emergency_plus_tracking_reserve(
        tmp_path):
    raw = yaml.safe_load(
        (CONFIG_DIR / 'mission_fixed_single.yaml').read_text())
    raw['safety']['obstacle_clearance_m'] = 0.079
    raw['safety']['emergency_obstacle_clearance_m'] = 0.03
    raw['safety']['tracking_reserve_m'] = 0.05
    path = tmp_path / 'insufficient_planning_clearance.yaml'
    path.write_text(yaml.safe_dump(raw))

    with pytest.raises(
            ConfigError,
            match=r'emergency_obstacle_clearance_m \+ '
                  r'safety\.tracking_reserve_m'):
        load_config(str(path))


@pytest.mark.parametrize('planning_clearance', [0.08, 0.08 - 5e-10])
def test_planning_clearance_accepts_boundary_with_numeric_tolerance(
        tmp_path, planning_clearance):
    raw = yaml.safe_load(
        (CONFIG_DIR / 'mission_fixed_single.yaml').read_text())
    raw['safety']['obstacle_clearance_m'] = planning_clearance
    raw['safety']['emergency_obstacle_clearance_m'] = 0.03
    raw['safety']['tracking_reserve_m'] = 0.05
    path = tmp_path / 'boundary_planning_clearance.yaml'
    path.write_text(yaml.safe_dump(raw))

    config = load_config(str(path))

    assert config.safety.obstacle_clearance_m == pytest.approx(
        planning_clearance)


@pytest.mark.parametrize(
    ('updates', 'message'),
    [
        ({'enabled': True, 'output_directory': ''}, 'must not be empty'),
        ({'enabled': True, 'dpi': 40}, 'between 72 and 1200'),
        ({'enabled': True, 'dpi': 'large'}, 'must be an integer'),
    ],
)
def test_invalid_figure_configuration_is_rejected(
        tmp_path, updates, message):
    raw = yaml.safe_load(
        (CONFIG_DIR / 'mission_fixed_single.yaml').read_text())
    raw['figures'] = updates
    path = tmp_path / 'invalid_figures.yaml'
    path.write_text(yaml.safe_dump(raw))

    with pytest.raises(ConfigError, match=message):
        load_config(str(path))


@pytest.mark.parametrize(
    ('field_path', 'value', 'message'),
    [
        (('robot_names',), [], 'explicitly list robot_names'),
        (('expected_uris',), {}, 'provide expected_uris'),
        (('safety', 'require_status'), False, 'require_status=true'),
        (('operation', 'require_confirmation'), False, 'FLY confirmation'),
        (('operation', 'arm_before_takeoff'), False, 'Arm before takeoff'),
        (('operation', 'allow_missing_arm_service'), True,
         'cannot allow a missing Arm service'),
    ],
)
def test_hardware_flight_configuration_fails_closed(
        tmp_path, field_path, value, message):
    raw = yaml.safe_load(
        (CONFIG_DIR / 'mission_fixed_single.yaml').read_text())
    target = raw
    for key in field_path[:-1]:
        target = target[key]
    target[field_path[-1]] = value
    path = tmp_path / 'unsafe_hardware.yaml'
    path.write_text(yaml.safe_dump(raw))

    with pytest.raises(ConfigError, match=message):
        load_config(str(path))
