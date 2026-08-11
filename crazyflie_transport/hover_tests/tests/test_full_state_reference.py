import math
import sys
from pathlib import Path

import pytest


HOVER_TESTS = Path(__file__).resolve().parents[1]
CRAZYFLIE_TRANSPORT_ROOT = HOVER_TESTS.parent
if str(CRAZYFLIE_TRANSPORT_ROOT) not in sys.path:
    sys.path.insert(0, str(CRAZYFLIE_TRANSPORT_ROOT))

from hover_tests.identification.full_state_reference import (
    PHASE_PROFILE_CONSTANT,
    PHASE_PROFILE_HOLD_AFTER,
    PHASE_PROFILE_HOLD_BEFORE,
    PHASE_PROFILE_RAMP_DOWN,
    PHASE_PROFILE_RAMP_UP,
    ProfileConfig,
    assert_reference_consistent,
    check_reference_consistency,
    generate_reference,
)


def test_default_50_hz_profile_has_explicit_segments_and_consistent_state():
    config = ProfileConfig(sample_rate_hz=50.0)
    trajectory = generate_reference(
        config,
        initial_position=(1.0, -2.0, 0.4),
        orientation=(0.0, 0.0, math.sqrt(0.5), math.sqrt(0.5)),
    )

    assert trajectory.duration_s == pytest.approx(9.0)
    assert trajectory.sample_period_s == pytest.approx(0.02)
    assert len(trajectory) == 451
    assert trajectory.sample_times_s[0] == 0.0
    assert trajectory.sample_times_s[-1] == pytest.approx(9.0)
    assert [sample.stream_sequence for sample in trajectory] == list(range(451))
    assert trajectory[0].reference_dt_s == 0.0
    assert all(
        sample.reference_dt_s == pytest.approx(0.02)
        for sample in trajectory.samples[1:]
    )

    expected_boundaries = (
        (0.0, PHASE_PROFILE_HOLD_BEFORE, 0),
        (3.0, PHASE_PROFILE_RAMP_UP, 1),
        (3.5, PHASE_PROFILE_CONSTANT, 2),
        (5.5, PHASE_PROFILE_RAMP_DOWN, 3),
        (6.0, PHASE_PROFILE_HOLD_AFTER, 4),
        (9.0, PHASE_PROFILE_HOLD_AFTER, 4),
    )
    for time_s, phase, segment_id in expected_boundaries:
        sample = trajectory.sample_at(time_s)
        assert sample.phase == phase
        assert sample.segment_id == segment_id

    final = trajectory[-1]
    assert final.position == pytest.approx((1.125, -2.0, 0.4))
    assert final.velocity == (0.0, 0.0, 0.0)
    assert final.acceleration == (0.0, 0.0, 0.0)
    assert final.angular_velocity == (0.0, 0.0, 0.0)
    assert all(sample.orientation == trajectory.orientation for sample in trajectory)

    report = check_reference_consistency(trajectory)
    assert report.passed
    assert report.interval_count == 450
    assert report.max_position_velocity_error_mps < 1e-4
    assert report.max_velocity_acceleration_error_mps2 < 0.01
    assert assert_reference_consistent(trajectory) == report


@pytest.mark.parametrize(
    "axis,target_velocity,axis_index",
    [
        ("x", -0.05, 0),
        ("y", 0.10, 1),
        ("y", -0.10, 1),
        ("z", 0.03, 2),
        ("z", -0.03, 2),
    ],
)
def test_axes_and_signed_velocity(axis, target_velocity, axis_index):
    config = ProfileConfig(
        axis=axis,
        target_velocity_mps=target_velocity,
        sample_rate_hz=20.0,
    )
    initial = (0.25, -0.5, 0.75)
    trajectory = generate_reference(config, initial_position=initial)

    assert len(trajectory) == 181
    constant = trajectory.sample_at(4.0)
    assert constant.phase == PHASE_PROFILE_CONSTANT
    assert constant.velocity[axis_index] == pytest.approx(target_velocity)
    assert all(
        constant.velocity[index] == 0.0
        for index in range(3)
        if index != axis_index
    )

    expected_displacement = target_velocity * 2.5
    for index, coordinate in enumerate(trajectory[-1].position):
        expected = initial[index] + (expected_displacement if index == axis_index else 0.0)
        assert coordinate == pytest.approx(expected)

    report = check_reference_consistency(trajectory)
    assert report.passed
    assert report.max_position_velocity_error_mps < 4e-4
    assert report.max_velocity_acceleration_error_mps2 < 0.02


def test_arbitrary_time_evaluation_and_non_grid_final_sample():
    config = ProfileConfig(
        hold_before_s=0.11,
        ramp_up_s=0.31,
        constant_s=0.27,
        ramp_down_s=0.29,
        hold_after_s=0.13,
        sample_rate_hz=20.0,
    )
    trajectory = generate_reference(config, orientation=(0.0, 0.0, 0.0, 2.0))

    assert trajectory.duration_s == pytest.approx(1.11)
    assert trajectory.sample_times_s[-2] == pytest.approx(1.10)
    assert trajectory.sample_times_s[-1] == pytest.approx(1.11)
    assert trajectory[-1].reference_dt_s == pytest.approx(0.01)
    assert trajectory.orientation == (0.0, 0.0, 0.0, 1.0)

    arbitrary = trajectory.sample_at(0.265)
    assert arbitrary.time_s == pytest.approx(0.265)
    assert arbitrary.phase == PHASE_PROFILE_RAMP_UP
    assert arbitrary.velocity[0] > 0.0
    assert arbitrary.position[0] > 0.0
    assert arbitrary.acceleration[0] > 0.0
    assert check_reference_consistency(
        trajectory,
        position_tolerance_mps=3e-3,
        acceleration_tolerance_mps2=0.08,
    ).passed

    with pytest.raises(ValueError, match="time_s must be in"):
        trajectory.sample_at(-0.1)
    with pytest.raises(ValueError, match="time_s must be in"):
        trajectory.sample_at(trajectory.duration_s + 0.1)


@pytest.mark.parametrize(
    "kwargs,error_type,match",
    [
        ({"axis": "yaw"}, ValueError, "axis"),
        ({"axis": 1}, TypeError, "axis"),
        ({"target_velocity_mps": 0.0}, ValueError, "non-zero"),
        ({"target_velocity_mps": math.nan}, ValueError, "finite"),
        ({"hold_before_s": -1.0}, ValueError, "non-negative"),
        ({"ramp_up_s": 0.0}, ValueError, "greater than zero"),
        ({"ramp_down_s": -0.1}, ValueError, "greater than zero"),
        ({"sample_rate_hz": 0.0}, ValueError, "greater than zero"),
        ({"sample_rate_hz": math.inf}, ValueError, "finite"),
    ],
)
def test_invalid_profile_configuration(kwargs, error_type, match):
    with pytest.raises(error_type, match=match):
        ProfileConfig(**kwargs)


@pytest.mark.parametrize(
    "position,orientation,error_type,match",
    [
        ((0.0, 0.0), (0.0, 0.0, 0.0, 1.0), ValueError, "exactly 3"),
        ((0.0, 0.0, math.nan), (0.0, 0.0, 0.0, 1.0), ValueError, "finite"),
        ((0.0, 0.0, 0.0), (0.0, 0.0, 1.0), ValueError, "exactly 4"),
        ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0), ValueError, "non-zero norm"),
    ],
)
def test_invalid_initial_state(position, orientation, error_type, match):
    with pytest.raises(error_type, match=match):
        generate_reference(
            ProfileConfig(), initial_position=position, orientation=orientation
        )


def test_consistency_tolerance_validation_and_failure_report():
    trajectory = generate_reference(ProfileConfig(sample_rate_hz=20.0))
    report = check_reference_consistency(
        trajectory,
        position_tolerance_mps=0.0,
        acceleration_tolerance_mps2=0.0,
    )
    assert not report.passed
    assert not report.is_consistent
    with pytest.raises(AssertionError, match="reference is inconsistent"):
        assert_reference_consistent(
            trajectory,
            position_tolerance_mps=0.0,
            acceleration_tolerance_mps2=0.0,
        )
    with pytest.raises(ValueError, match="non-negative"):
        check_reference_consistency(trajectory, position_tolerance_mps=-1.0)
