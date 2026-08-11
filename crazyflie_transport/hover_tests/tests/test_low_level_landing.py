import math
import sys
from pathlib import Path

import pytest


PACKAGE_ROOT = Path(__file__).resolve().parents[2]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))

from hover_tests.identification.low_level_landing import (
    LandingPhase,
    LandingSafetyConfig,
    LowLevelLandingController,
    MocapSample,
    NotifyResult,
    notify_result_from_service_response,
    QuinticLandingProfile,
    StatusSample,
    StopDisarmResult,
    stop_disarm_result_from_service_response,
    SUPERVISOR_INFO_IS_ARMED,
    check_profile_consistency,
    make_quintic_landing_profile,
)


GROUND_Z = 0.10


def _profile(**kwargs):
    values = {
        "start_z": 0.50,
        "target_z": 0.08,
        "hold_xy": (0.25, -0.20),
        "orientation_xyzw": (0.0, 0.0, math.sqrt(0.5), math.sqrt(0.5)),
        "max_speed_mps": 10.0,
        "max_accel_mps2": 10.0,
        "min_duration_s": 1.0,
    }
    values.update(kwargs)
    return QuinticLandingProfile(**values)


def _safety(**kwargs):
    values = {
        "max_mocap_age_s": 0.30,
        "max_status_age_s": 0.50,
        "max_mocap_interval_s": 0.30,
        "touchdown_height_above_ground_m": 0.02,
        "touchdown_height_below_ground_m": 0.01,
        "touchdown_max_vertical_speed_mps": 0.05,
        "touchdown_max_horizontal_speed_mps": 0.03,
        "touchdown_max_xy_error_m": 0.03,
        "touchdown_min_samples": 3,
        "touchdown_min_duration_s": 0.20,
        "touchdown_confirmation_timeout_s": 0.50,
        "minimum_below_ground_reference_m": 0.005,
        "maximum_below_ground_reference_m": 0.030,
        "max_xy_error_m": 0.30,
        "max_abs_vertical_speed_mps": 2.0,
        "max_horizontal_speed_mps": 1.0,
        "stop_disarm_retry_interval_s": 0.20,
        "stop_disarm_timeout_s": 0.60,
        "disarm_clear_samples": 2,
        "notify_retry_interval_s": 0.20,
        "notify_timeout_s": 0.60,
    }
    values.update(kwargs)
    return LandingSafetyConfig(**values)


def _controller(profile=None, *, start=0.0, safety=None):
    return LowLevelLandingController(
        profile or _profile(),
        ground_z_m=GROUND_Z,
        start_time_s=start,
        safety=safety or _safety(),
    )


def _mocap(profile, sequence, now, *, start=0.0, z=None, x=None, y=None):
    elapsed = now - start
    actual_z = max(profile.sample(elapsed).position[2], GROUND_Z) if z is None else z
    return MocapSample(
        sample_id=f"m{sequence}",
        timestamp_s=now,
        position=(
            profile.hold_xy[0] if x is None else x,
            profile.hold_xy[1] if y is None else y,
            actual_z,
        ),
    )


def _status(sequence, now, *, armed=True, valid=True):
    return StatusSample(
        sample_id=f"s{sequence}",
        timestamp_s=now,
        supervisor_info=SUPERVISOR_INFO_IS_ARMED if armed else 0,
        valid=valid,
    )


def _step(
    controller,
    profile,
    sequence,
    now,
    *,
    start=0.0,
    z=None,
    armed=True,
    status=None,
    stop_result=None,
    notify_result=None,
):
    return controller.step(
        now_s=now,
        mocap=_mocap(profile, sequence, now, start=start, z=z),
        status=_status(sequence, now, armed=armed) if status is None else status,
        stop_disarm_result=stop_result,
        notify_result=notify_result,
    )


def _advance_to_touchdown(controller, profile, *, start=0.0):
    decisions = []
    for sequence in range(12):
        now = start + sequence / 10.0
        decisions.append(
            _step(controller, profile, sequence, now, start=start)
        )
    assert decisions[-1].phase is LandingPhase.STOP_DISARM
    assert decisions[-1].request_stop_disarm
    assert not decisions[-1].continue_stream
    assert controller.touchdown_latched
    return decisions


def _accepted_stop(sequence, now):
    return StopDisarmResult(
        request_id=f"d{sequence}",
        timestamp_s=now,
        accepted=True,
        firmware_response_received=True,
        low_level_quiesced=True,
        stop_link_acked=True,
    )


@pytest.mark.parametrize(
    "max_speed,max_accel,expected_active_limit",
    [(0.10, 100.0, "speed"), (100.0, 0.20, "acceleration")],
)
def test_quintic_duration_respects_exact_speed_and_acceleration_limits(
    max_speed, max_accel, expected_active_limit
):
    profile = make_quintic_landing_profile(
        start_z=1.0,
        target_z=0.0,
        max_speed=max_speed,
        max_accel=max_accel,
        min_duration=0.1,
        hold_xy=(1.0, -2.0),
        orientation_xyzw=(0.1, 0.2, 0.3, 0.9),
    )
    assert profile.peak_speed_mps <= max_speed + 1e-12
    assert profile.peak_accel_mps2 <= max_accel + 1e-12
    if expected_active_limit == "speed":
        assert profile.peak_speed_mps == pytest.approx(max_speed)
    else:
        assert profile.peak_accel_mps2 == pytest.approx(max_accel)
    assert profile.sample(0.0).velocity == (0.0, 0.0, 0.0)
    assert profile.sample(profile.duration_s).velocity == (0.0, 0.0, 0.0)
    assert profile.sample(profile.duration_s / 2.0).velocity[2] < 0.0


def test_quintic_position_velocity_acceleration_are_self_consistent():
    report = check_profile_consistency(
        _profile(max_speed_mps=0.30, max_accel_mps2=0.80),
        sample_count=4001,
        position_velocity_tolerance_mps=2e-6,
        velocity_acceleration_tolerance_mps2=2e-5,
    )
    assert report.finite
    assert report.limits_satisfied
    assert report.passed


@pytest.mark.parametrize(
    "profile,ground,match",
    [
        (_profile(target_z=0.11), GROUND_Z, "small, bounded amount below"),
        (_profile(target_z=0.05), GROUND_Z, "small, bounded amount below"),
        (_profile(start_z=0.09, target_z=0.08), GROUND_Z, "start_z must be above"),
        (_profile(start_z=6.0, target_z=0.08), GROUND_Z, "outside"),
    ],
)
def test_ground_reference_contract_fails_closed(profile, ground, match):
    with pytest.raises(ValueError, match=match):
        LowLevelLandingController(
            profile,
            ground_z_m=ground,
            start_time_s=0.0,
            safety=_safety(),
        )


def test_landing_safety_rejects_non_audited_supervisor_mask():
    with pytest.raises(ValueError, match="exact audited firmware contract 0x07ff"):
        _safety(audited_supervisor_known_mask=0xFFFF)


def test_nominal_order_requires_stop_ack_status_clear_then_notify_ack():
    profile = _profile()
    controller = _controller(profile)
    _advance_to_touchdown(controller, profile)

    first_clear = _step(
        controller,
        profile,
        12,
        1.20,
        armed=False,
        stop_result=_accepted_stop(1, 1.20),
    )
    assert first_clear.phase is LandingPhase.GROUND_VERIFY
    assert not first_clear.request_notify
    assert not first_clear.finished

    second_clear = _step(controller, profile, 13, 1.30, armed=False)
    assert second_clear.phase is LandingPhase.PRIORITY_CLEANUP
    assert not second_clear.request_notify
    assert not second_clear.finished

    notify = _step(controller, profile, 14, 1.40, armed=False)
    assert notify.phase is LandingPhase.PRIORITY_CLEANUP
    assert notify.request_notify
    assert not notify.finished

    finished = _step(
        controller,
        profile,
        15,
        1.50,
        armed=False,
        notify_result=NotifyResult("n1", 1.50, True, True, "exact ACK"),
    )
    assert finished.phase is LandingPhase.FINISHED
    assert finished.finished
    assert not finished.request_notify
    assert not finished.continue_stream


def test_actual_ground_and_below_ground_reference_are_independent():
    profile = _profile(target_z=0.08)
    controller = _controller(profile)
    decisions = _advance_to_touchdown(controller, profile)
    assert decisions[-1].command.position[2] == pytest.approx(0.08)
    assert _mocap(profile, 99, 1.10).position[2] == pytest.approx(GROUND_Z)


def test_near_reference_target_but_below_actual_ground_never_confirms_touchdown():
    profile = _profile()
    controller = _controller(profile)
    for sequence in range(16):
        now = sequence / 10.0
        decision = _step(controller, profile, sequence, now, z=profile.target_z)
        assert not decision.request_stop_disarm
    assert decision.phase is LandingPhase.AIRBORNE_FAULT_HOLD
    assert decision.continue_stream


def test_replayed_mocap_frames_do_not_build_touchdown_dwell():
    profile = _profile()
    controller = _controller(profile)
    for sequence in range(10):
        now = sequence / 10.0
        _step(controller, profile, sequence, now)
    repeated = _mocap(profile, 9, 0.90)
    for sequence, now in enumerate((1.00, 1.10, 1.20), start=10):
        decision = controller.step(
            now_s=now,
            mocap=repeated,
            status=_status(sequence, now),
        )
        assert not decision.request_stop_disarm
        assert decision.continue_stream


def test_airborne_stale_mocap_latches_hold_without_disarm_or_notify():
    profile = _profile()
    controller = _controller(
        profile, safety=_safety(max_mocap_age_s=0.10, max_status_age_s=0.10)
    )
    first = _step(controller, profile, 0, 0.0)
    fault = controller.step(now_s=0.20)
    assert fault.phase is LandingPhase.AIRBORNE_FAULT_HOLD
    assert fault.continue_stream
    assert fault.command == first.command
    assert fault.operator_intervention
    assert not fault.request_stop_disarm
    assert not fault.request_notify


def test_post_touchdown_stale_or_timeout_never_restarts_fullstate():
    profile = _profile()
    controller = _controller(
        profile, safety=_safety(stop_disarm_timeout_s=0.50)
    )
    _advance_to_touchdown(controller, profile)
    for now in (1.20, 1.40, 1.60):
        decision = controller.step(now_s=now)
        assert not decision.continue_stream
        assert not decision.request_notify
    assert decision.phase is LandingPhase.GROUND_STOP_UNCONFIRMED
    assert decision.operator_intervention


def test_rejected_service_result_retries_only_on_ground():
    profile = _profile()
    controller = _controller(profile)
    _advance_to_touchdown(controller, profile)
    rejected = StopDisarmResult(
        "d1",
        1.20,
        accepted=False,
        firmware_response_received=True,
        low_level_quiesced=True,
        stop_link_acked=False,
    )
    waiting = _step(
        controller, profile, 12, 1.20, stop_result=rejected
    )
    assert waiting.phase is LandingPhase.STOP_DISARM
    assert not waiting.request_stop_disarm
    retry = _step(controller, profile, 13, 1.40)
    assert retry.request_stop_disarm
    assert not retry.continue_stream
    assert not retry.request_notify


def test_invalid_zero_placeholder_status_cannot_confirm_disarm():
    profile = _profile()
    controller = _controller(
        profile, safety=_safety(stop_disarm_timeout_s=0.40)
    )
    _advance_to_touchdown(controller, profile)
    for sequence, now in ((12, 1.20), (13, 1.30), (14, 1.50)):
        decision = _step(
            controller,
            profile,
            sequence,
            now,
            status=_status(sequence, now, armed=False, valid=False),
            stop_result=_accepted_stop(1, 1.20) if sequence == 12 else None,
        )
        assert not decision.continue_stream
        assert not decision.request_notify
    assert decision.phase is LandingPhase.GROUND_STOP_UNCONFIRMED


def test_unknown_supervisor_bit_fails_closed_during_ground_verify():
    profile = _profile()
    controller = _controller(profile)
    _advance_to_touchdown(controller, profile)
    unknown = StatusSample("unknown", 1.20, 0x0800, True)
    decision = _step(
        controller,
        profile,
        12,
        1.20,
        status=unknown,
        stop_result=_accepted_stop(1, 1.20),
    )
    assert decision.phase is LandingPhase.GROUND_STOP_UNCONFIRMED
    assert decision.operator_intervention
    assert not decision.continue_stream
    assert not decision.request_stop_disarm
    assert not decision.request_notify
    assert "outside the audited 0x07ff mask" in decision.reason


def test_known_firmware_extension_bits_can_confirm_armed_clear():
    profile = _profile()
    controller = _controller(profile)
    _advance_to_touchdown(controller, profile)
    first = StatusSample("known-1", 1.20, 0x0200, True)
    second = StatusSample("known-2", 1.30, 0x0200, True)
    decision = _step(
        controller,
        profile,
        12,
        1.20,
        status=first,
        stop_result=_accepted_stop(1, 1.20),
    )
    assert decision.phase is LandingPhase.GROUND_VERIFY
    decision = _step(controller, profile, 13, 1.30, status=second)
    assert decision.phase is LandingPhase.PRIORITY_CLEANUP


def test_stop_disarm_confirmation_requires_firmware_response_received():
    profile = _profile()
    controller = _controller(profile)
    _advance_to_touchdown(controller, profile)
    missing_response = StopDisarmResult(
        request_id="d-no-response",
        timestamp_s=1.20,
        accepted=True,
        firmware_response_received=False,
        low_level_quiesced=True,
        stop_link_acked=True,
    )
    first = _step(
        controller,
        profile,
        12,
        1.20,
        armed=False,
        stop_result=missing_response,
    )
    second = _step(controller, profile, 13, 1.30, armed=False)
    assert first.phase is LandingPhase.STOP_DISARM
    assert second.phase is LandingPhase.STOP_DISARM
    assert not second.request_notify
    assert not second.finished


def test_notify_failure_is_not_reported_finished_and_never_restarts_stream():
    profile = _profile()
    controller = _controller(profile)
    _advance_to_touchdown(controller, profile)
    _step(
        controller,
        profile,
        12,
        1.20,
        armed=False,
        stop_result=_accepted_stop(1, 1.20),
    )
    _step(controller, profile, 13, 1.30, armed=False)
    requested = _step(controller, profile, 14, 1.40, armed=False)
    assert requested.request_notify and not requested.finished
    failed = _step(
        controller,
        profile,
        15,
        1.50,
        armed=False,
        notify_result=NotifyResult("n1", 1.50, True, False, "ACK timeout"),
    )
    assert not failed.finished
    assert not failed.continue_stream


def test_future_notify_adapter_requires_both_acceptance_and_exact_link_ack():
    class ExactResponse:
        accepted = True
        link_acked = True
        message = "exact packet ACK"

    exact = notify_result_from_service_response("n1", 1.0, ExactResponse())
    assert exact.completed is True

    class BroadcastResponse:
        accepted = False
        link_acked = False
        message = "broadcast has no exact ACK"

    broadcast = notify_result_from_service_response(
        "n2", 1.1, BroadcastResponse()
    )
    assert broadcast.completed is False

    # An old empty service response cannot be mistaken for completion.
    legacy_empty = notify_result_from_service_response("n3", 1.2, object())
    assert legacy_empty.accepted is False
    assert legacy_empty.link_acked is False
    assert legacy_empty.completed is False

    class TruthyStrings:
        accepted = "False"
        link_acked = "True"

    malformed = notify_result_from_service_response(
        "n4", 1.3, TruthyStrings()
    )
    assert malformed.completed is False
    assert malformed.accepted is False
    assert malformed.link_acked is False


def test_future_stop_disarm_adapter_requires_every_independent_confirmation():
    class ExactResponse:
        accepted = True
        firmware_response_received = True
        low_level_quiesced = True
        stop_link_acked = True

    exact = stop_disarm_result_from_service_response(
        "stop-1", 1.0, ExactResponse()
    )
    assert exact == StopDisarmResult("stop-1", 1.0, True, True, True, True)

    legacy_empty = stop_disarm_result_from_service_response(
        "stop-2", 1.1, object()
    )
    assert legacy_empty == StopDisarmResult(
        "stop-2", 1.1, False, False, False, False
    )

    class TruthyStrings:
        accepted = "False"
        firmware_response_received = "True"
        low_level_quiesced = 1
        stop_link_acked = "yes"

    malformed = stop_disarm_result_from_service_response(
        "stop-3", 1.2, TruthyStrings()
    )
    assert malformed == StopDisarmResult(
        "stop-3", 1.2, False, False, False, False
    )


def test_large_monotonic_clock_offset_preserves_exact_phase_boundaries():
    start = 1_000_000_000.0
    profile = _profile()
    controller = _controller(profile, start=start)
    decisions = _advance_to_touchdown(controller, profile, start=start)
    assert decisions[-1].phase is LandingPhase.STOP_DISARM
    assert not decisions[-1].continue_stream
