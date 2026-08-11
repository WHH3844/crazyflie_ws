"""Tests for fixed and motion-capture obstacle resolution."""

from math import cos, pi, sin
from types import SimpleNamespace

import pytest
from rclpy.qos import qos_profile_sensor_data

from crazyflie_bi_apf_rrt.obstacle_source import (
    ObstacleHealthError,
    ObstacleNotReadyError,
    ObstacleSource,
    ObstacleSourceError,
    ResolvedObstacle,
    resolve_fixed_obstacle,
)


def _message(
    *,
    name="obstacle_body",
    xyz=(1.0, 2.0, 0.0),
    yaw=0.0,
    frame="world",
    quaternion=None,
):
    if quaternion is None:
        quaternion = (0.0, 0.0, sin(yaw / 2.0), cos(yaw / 2.0))
    pose = SimpleNamespace(
        position=SimpleNamespace(x=xyz[0], y=xyz[1], z=xyz[2]),
        orientation=SimpleNamespace(
            x=quaternion[0],
            y=quaternion[1],
            z=quaternion[2],
            w=quaternion[3],
        ),
    )
    return SimpleNamespace(
        header=SimpleNamespace(frame_id=frame),
        poses=[SimpleNamespace(name=name, pose=pose)],
    )


def _mocap_config(**overrides):
    config = {
        "name": "wall",
        "source": "mocap",
        "rigid_body_name": "obstacle_body",
        "size_xyz": [0.4, 0.8, 1.0],
        "center_offset_xyz": [0.0, 0.0, 0.0],
        "sample_count": 3,
        "max_position_span_m": 0.02,
        "max_yaw_span_rad": 0.05,
        "max_age_s": 0.25,
        "max_live_drift_m": 0.03,
        "max_live_yaw_drift_rad": 0.10,
    }
    config.update(overrides)
    return config


class _FakeClock:
    def now(self):
        return SimpleNamespace(nanoseconds=1_000_000_000)


class _FakeNode:
    def __init__(self):
        self.subscription = None

    def get_clock(self):
        return _FakeClock()

    def create_subscription(self, message_type, topic, callback, qos):
        self.subscription = (message_type, topic, callback, qos)
        return object()


def test_fixed_source_resolves_immediately_and_is_always_healthy():
    obstacle = resolve_fixed_obstacle(
        {
            "name": "fixed_wall",
            "source": "fixed",
            "center_xyz": [1.0, -2.0, 0.5],
            "size_xyz": [0.2, 0.8, 1.0],
            "yaw": 3.0 * pi,
        }
    )

    assert obstacle == ResolvedObstacle(
        name="fixed_wall",
        center_xyz=(1.0, -2.0, 0.5),
        size_xyz=(0.2, 0.8, 1.0),
        yaw=-pi,
        source="fixed",
        rigid_body_name=None,
    )
    source = ObstacleSource(
        {
            "source": "fixed",
            "center_xyz": [0.0, 0.0, 0.5],
            "size_xyz": [1.0, 1.0, 1.0],
        }
    )
    source.assert_healthy(now_s=10_000.0)


def test_fixed_source_rotates_body_offset_into_geometry_center():
    obstacle = resolve_fixed_obstacle(
        {
            "name": "offset_wall",
            "source": "fixed",
            "center_xyz": [1.0, 2.0, 0.1],
            "center_offset_xyz": [0.5, 0.0, 0.4],
            "size_xyz": [0.2, 0.8, 1.0],
            "yaw": pi / 2.0,
        }
    )

    assert obstacle.center_xyz == pytest.approx((1.0, 2.5, 0.5))


def test_geometry_yaw_offset_does_not_rotate_the_rigid_frame_translation():
    obstacle = resolve_fixed_obstacle(
        {
            "name": "calibrated_wall",
            "source": "fixed",
            "center_xyz": [1.0, 2.0, 0.1],
            "center_offset_xyz": [0.5, 0.0, 0.4],
            "size_xyz": [0.2, 0.8, 1.0],
            "yaw": pi / 2.0,
            "geometry_yaw_offset_rad": 0.3,
        }
    )

    assert obstacle.center_xyz == pytest.approx((1.0, 2.5, 0.5))
    assert obstacle.yaw == pytest.approx(pi / 2.0 + 0.3)


def test_mocap_uses_sensor_qos_and_configured_topic():
    node = _FakeNode()
    source = ObstacleSource(
        _mocap_config(poses_topic="/tracking/poses"), node=node
    )

    assert source.samples_collected == 0
    assert node.subscription is not None
    assert node.subscription[1] == "/tracking/poses"
    assert node.subscription[3] is qos_profile_sensor_data


def test_mocap_freezes_component_median_and_rotates_body_offset():
    source = ObstacleSource(
        _mocap_config(
            center_offset_xyz=[1.0, 0.0, 0.5],
            max_position_span_m=0.01,
        )
    )
    for received_time, x in ((1.0, 1.000), (1.1, 1.002), (1.2, 0.998)):
        assert source.process_message(
            _message(xyz=(x, 2.0, 0.0), yaw=pi / 2.0), received_time
        )

    obstacle = source.freeze()

    assert obstacle.name == "wall"
    assert obstacle.source == "mocap"
    assert obstacle.rigid_body_name == "obstacle_body"
    assert obstacle.center_xyz == pytest.approx((1.0, 3.0, 0.5))
    assert obstacle.size_xyz == (0.4, 0.8, 1.0)
    assert obstacle.yaw == pytest.approx(pi / 2.0)


def test_mocap_applies_constant_geometry_yaw_calibration_and_stays_healthy():
    source = ObstacleSource(
        _mocap_config(
            sample_count=2,
            geometry_yaw_offset_rad=0.4,
            max_position_span_m=0.001,
        )
    )
    source.process_message(_message(yaw=0.2), received_time_s=1.0)
    source.process_message(_message(yaw=0.2), received_time_s=1.1)

    obstacle = source.resolve()

    assert obstacle.yaw == pytest.approx(0.6)
    source.assert_healthy(now_s=1.2)

    source.process_message(_message(yaw=0.31), received_time_s=1.3)
    with pytest.raises(ObstacleHealthError, match="yaw changed"):
        source.assert_healthy(now_s=1.31)


def test_yaw_calibration_handles_wraparound_at_pi():
    source = ObstacleSource(
        _mocap_config(max_position_span_m=0.001, max_yaw_span_rad=0.05)
    )
    yaws = (pi - 0.01, -pi + 0.01, pi)
    for index, yaw in enumerate(yaws):
        source.process_message(_message(yaw=yaw), received_time_s=1.0 + index)

    obstacle = source.resolve()

    angular_error = (obstacle.yaw - pi + pi) % (2.0 * pi) - pi
    assert abs(angular_error) < 1e-12


def test_resolve_requires_configured_number_of_samples():
    source = ObstacleSource(_mocap_config(sample_count=2))
    source.process_message(_message(), received_time_s=1.0)

    with pytest.raises(ObstacleNotReadyError, match="1/2"):
        source.resolve()


def test_position_span_rejects_a_moving_rigid_body():
    source = ObstacleSource(
        _mocap_config(sample_count=2, max_position_span_m=0.01)
    )
    source.process_message(_message(xyz=(0.0, 0.0, 0.0)), 1.0)
    source.process_message(_message(xyz=(0.02, 0.0, 0.0)), 2.0)

    with pytest.raises(ObstacleSourceError, match="position span"):
        source.resolve()


def test_yaw_span_rejects_a_rotating_rigid_body():
    source = ObstacleSource(
        _mocap_config(sample_count=2, max_yaw_span_rad=0.02)
    )
    source.process_message(_message(yaw=0.0), 1.0)
    source.process_message(_message(yaw=0.03), 2.0)

    with pytest.raises(ObstacleSourceError, match="yaw span"):
        source.resolve()


@pytest.mark.parametrize(
    ("message", "error"),
    [
        (_message(frame="map"), "expected 'world'"),
        (_message(xyz=(float("nan"), 0.0, 0.0)), "position.x"),
        (_message(quaternion=(0.0, 0.0, 0.0, 0.0)), "zero norm"),
        (_message(quaternion=(0.0, 0.0, 0.0, 2.0)), "norm"),
    ],
)
def test_invalid_frame_pose_and_quaternion_are_latched(message, error):
    source = ObstacleSource(_mocap_config())

    with pytest.raises(ObstacleSourceError, match=error):
        source.process_message(message, received_time_s=1.0)
    with pytest.raises(
        ObstacleSourceError, match="invalid motion-capture input"
    ):
        source.resolve()


def test_missing_rigid_body_does_not_count_as_a_sample():
    source = ObstacleSource(_mocap_config())

    found = source.process_message(
        _message(name="some_other_body"), received_time_s=1.0
    )

    assert found is False
    assert source.samples_collected == 0


def test_assert_healthy_checks_receive_age_and_live_translation():
    source = ObstacleSource(
        _mocap_config(
            sample_count=2,
            max_position_span_m=0.001,
            max_live_drift_m=0.03,
            max_age_s=0.25,
        )
    )
    source.process_message(_message(xyz=(1.0, 2.0, 0.0)), 10.0)
    source.process_message(_message(xyz=(1.0, 2.0, 0.0)), 10.1)
    source.resolve()
    source.assert_healthy(now_s=10.2)

    with pytest.raises(ObstacleHealthError, match="stale"):
        source.assert_healthy(now_s=10.36)

    source.process_message(_message(xyz=(1.04, 2.0, 0.0)), 10.4)
    with pytest.raises(ObstacleHealthError, match="moved"):
        source.assert_healthy(now_s=10.41)


def test_assert_healthy_checks_live_yaw_and_clock_domain():
    source = ObstacleSource(
        _mocap_config(
            sample_count=1,
            max_live_yaw_drift_rad=0.05,
            max_age_s=1.0,
        )
    )
    source.process_message(_message(yaw=0.0), 5.0)
    source.resolve()
    source.process_message(_message(yaw=0.06), 5.1)

    with pytest.raises(ObstacleHealthError, match="yaw changed"):
        source.assert_healthy(now_s=5.2)
    with pytest.raises(ObstacleHealthError, match="precedes"):
        source.assert_healthy(now_s=5.0)


@pytest.mark.parametrize(
    "config_update",
    [
        {"size_xyz": [1.0, 0.0, 1.0]},
        {"sample_count": 2.5},
        {"max_age_s": 0.0},
        {"source": "unknown"},
        {"rigid_body_name": ""},
        {"geometry_yaw_offset_rad": float("nan")},
    ],
)
def test_invalid_configuration_is_rejected(config_update):
    config = _mocap_config(**config_update)

    with pytest.raises(ValueError):
        ObstacleSource(config)
