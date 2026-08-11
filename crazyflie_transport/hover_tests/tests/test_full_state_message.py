import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest


PACKAGE_ROOT = Path(__file__).resolve().parents[2]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))

from hover_tests.identification.full_state_message import (
    populate_full_state_message,
    validate_full_state_sample,
)
from hover_tests.identification.full_state_reference import ReferenceSample


def _vector():
    return SimpleNamespace(x=0.0, y=0.0, z=0.0)


def _message():
    return SimpleNamespace(
        header=SimpleNamespace(stamp=None, frame_id=""),
        pose=SimpleNamespace(
            position=_vector(),
            orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=0.0),
        ),
        twist=SimpleNamespace(linear=_vector(), angular=_vector()),
        acc=_vector(),
    )


def _sample(**overrides):
    values = {
        "stream_sequence": 7,
        "time_s": 0.14,
        "reference_dt_s": 0.02,
        "phase": "PROFILE_CONSTANT",
        "segment_id": 2,
        "position": (1.25, -0.5, 0.8),
        "orientation": (0.0, 0.0, math.sqrt(0.5), math.sqrt(0.5)),
        "velocity": (0.05, 0.0, -0.01),
        "angular_velocity": (0.1, -0.2, 0.3),
        "acceleration": (0.01, 0.02, -0.03),
    }
    values.update(overrides)
    return ReferenceSample(**values)


def test_populate_full_state_message_maps_every_field_in_ros_order():
    message = _message()
    stamp = object()
    sample = _sample()

    assert populate_full_state_message(message, sample, stamp=stamp) is message
    assert message.header.stamp is stamp
    assert message.header.frame_id == "/world"
    assert (message.pose.position.x, message.pose.position.y, message.pose.position.z) == sample.position
    assert (
        message.pose.orientation.x,
        message.pose.orientation.y,
        message.pose.orientation.z,
        message.pose.orientation.w,
    ) == sample.orientation
    assert (message.twist.linear.x, message.twist.linear.y, message.twist.linear.z) == sample.velocity
    assert (
        message.twist.angular.x,
        message.twist.angular.y,
        message.twist.angular.z,
    ) == sample.angular_velocity
    assert (message.acc.x, message.acc.y, message.acc.z) == sample.acceleration


@pytest.mark.parametrize(
    "field,value",
    [
        ("position", (32.768, 0.0, 0.0)),
        ("velocity", (0.0, -32.769, 0.0)),
        ("acceleration", (0.0, 0.0, 40.0)),
        ("angular_velocity", (33.0, 0.0, 0.0)),
    ],
)
def test_rejects_values_that_would_overflow_fullstate_int16(field, value):
    with pytest.raises(ValueError, match="int16 range"):
        validate_full_state_sample(_sample(**{field: value}))


def test_rejects_nonfinite_and_nonunit_quaternion():
    with pytest.raises(ValueError, match="finite"):
        validate_full_state_sample(_sample(velocity=(math.nan, 0.0, 0.0)))
    with pytest.raises(ValueError, match="unit length"):
        validate_full_state_sample(_sample(orientation=(0.0, 0.0, 0.0, 2.0)))
