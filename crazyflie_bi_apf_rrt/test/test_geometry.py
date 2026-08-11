import math

import numpy as np
import pytest

from crazyflie_bi_apf_rrt.geometry import (
    BoxObstacle,
    GeometryError,
    first_path_intersection,
    first_staging_point,
)


def test_box_validation_and_immutable_xyz_data():
    obstacle = BoxObstacle(
        center=[1.0, 2.0, 3.0],
        size=[2.0, 4.0, 6.0],
        yaw=0.2,
        name="obstacle1",
    )
    np.testing.assert_allclose(obstacle.center, [1.0, 2.0, 3.0])
    np.testing.assert_allclose(obstacle.half_size, [1.0, 2.0, 3.0])
    assert obstacle.name == "obstacle1"
    assert not obstacle.center.flags.writeable
    with pytest.raises(GeometryError):
        BoxObstacle([0.0, 0.0], [1.0, 1.0, 1.0])
    with pytest.raises(GeometryError):
        BoxObstacle([0.0, 0.0, 0.0], [1.0, 0.0, 1.0])
    with pytest.raises(GeometryError):
        BoxObstacle([0.0, np.nan, 0.0], [1.0, 1.0, 1.0])


def test_yaw_oriented_footprint_and_vertical_gate():
    obstacle = BoxObstacle(
        center=[0.0, 0.0, 1.0],
        size=[2.0, 1.0, 1.0],
        yaw=math.pi / 2.0,
    )
    assert obstacle.contains_xy([0.0, 0.9], 1.0)
    assert not obstacle.contains_xy([0.6, 0.0], 1.0)
    assert obstacle.vertical_intersects(1.6, margin=0.1)
    assert not obstacle.vertical_intersects(1.601, margin=0.1)
    assert not obstacle.contains_xy([0.0, 0.0], 1.7, margin_m=0.1)
    assert obstacle.support_radius_xy([0.0, 1.0]) == pytest.approx(1.0)


def test_segment_collision_is_closed_and_handles_zero_length():
    obstacle = BoxObstacle([0.0, 0.0, 1.0], [2.0, 2.0, 2.0])
    assert obstacle.segment_collides([-2.0, 0.0], [-1.0, 0.0], 1.0)
    assert obstacle.segment_collides([0.0, 0.0], [0.0, 0.0], 1.0)
    assert not obstacle.segment_collides([2.0, 0.0], [2.0, 0.0], 1.0)
    assert not obstacle.segment_collides([-2.0, 1.1], [2.0, 1.1], 1.0)
    assert obstacle.segment_collides(
        [-2.0, 1.1], [2.0, 1.1], 1.0, margin=0.1
    )
    assert not obstacle.segment_collides([-2.0, 0.0], [2.0, 0.0], 3.1)


def test_signed_distance_and_outward_direction_are_well_defined():
    obstacle = BoxObstacle([0.0, 0.0, 1.0], [2.0, 1.0, 2.0])
    distance, direction = obstacle.signed_distance_and_direction_xy([2.0, 0.0])
    assert distance == pytest.approx(1.0)
    np.testing.assert_allclose(direction, [1.0, 0.0])

    distance, direction = obstacle.signed_distance_and_direction_xy([0.0, 0.0])
    assert distance == pytest.approx(-0.5)
    np.testing.assert_allclose(direction, [0.0, 1.0])

    square = BoxObstacle([0.0, 0.0, 1.0], [2.0, 2.0, 2.0])
    distance, direction = square.signed_distance_and_direction_xy([0.0, 0.0])
    assert distance == pytest.approx(-1.0)
    np.testing.assert_allclose(direction, [1.0, 0.0])
    distance = square.signed_distance_xy([2.25, 0.0], margin=0.25)
    assert distance == pytest.approx(1.0)

    distance, direction = obstacle.signed_distance_and_direction_xy(
        [0.0, 0.0], flight_height_m=3.1
    )
    assert math.isinf(distance)
    np.testing.assert_allclose(direction, [0.0, 0.0])


def test_first_intersection_and_staging_point_use_directed_nearest_hit():
    later = BoxObstacle([7.0, 0.0, 1.0], [2.0, 2.0, 2.0], name="later")
    first = BoxObstacle([5.0, 0.0, 1.0], [2.0, 2.0, 2.0], name="first")
    hit = first_path_intersection(
        [0.0, 0.0], [10.0, 0.0], [later, first], 1.0, margin_m=0.5
    )
    assert hit is not None
    assert hit.obstacle.name == "first"
    assert hit.t_enter == pytest.approx(0.35)
    np.testing.assert_allclose(hit.point_xy, [3.5, 0.0])

    # A single obstacle is accepted because this is the common mission case.
    staging = first_staging_point(
        [0.0, 0.0], [10.0, 0.0], first, 1.0, 0.5, 0.5
    )
    np.testing.assert_allclose(staging, [3.0, 0.0])
    assert not first.contains_xy(staging, 1.0, 0.5)


def test_staging_reports_no_hit_and_rejects_unsafe_constructions():
    obstacle = BoxObstacle([5.0, 0.0, 1.0], [2.0, 2.0, 2.0])
    assert (
        first_staging_point(
            [0.0, 3.0], [10.0, 3.0], obstacle, 1.0, 0.2, 0.5
        )
        is None
    )
    with pytest.raises(GeometryError, match="on or inside"):
        first_staging_point(
            [5.0, 0.0], [10.0, 0.0], obstacle, 1.0, 0.2, 0.5
        )
    with pytest.raises(GeometryError, match="insufficient"):
        first_staging_point(
            [3.7, 0.0], [10.0, 0.0], obstacle, 1.0, 0.2, 1.0
        )
