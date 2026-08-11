import ast
import csv
import dataclasses
import json
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest


PACKAGE_ROOT = Path(__file__).resolve().parents[2]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))

from hover_tests.identification.low_level_landing import (
    NotifyResult,
    StatusSample,
    SUPERVISOR_INFO_IS_ARMED,
)
from hover_tests.identification.props_off_harness import (
    MAX_STREAM_COMMANDS,
    AtomicDisarmResult,
    ArmServiceResult,
    HoldReferenceEvidence,
    PropsOffHarnessConfig,
    PropsOffHarnessController,
    PropsOffPhase,
    QueueDrainObservation,
    StopRequestMarker,
    arm_result_from_service_response,
    atomic_disarm_result_from_service_response,
    simulate_nominal_props_off,
    write_dry_run_evidence,
)
from hover_tests.recording.motor_evidence import (
    MotorLogSample,
    MotorZeroEvidenceReport,
)


MODULE = (
    PACKAGE_ROOT
    / "hover_tests"
    / "identification"
    / "props_off_harness.py"
)
VALIDATION_CLI = PACKAGE_ROOT / "hover_tests" / "stage2b_props_off_validation.py"
STAGE2B_CONFIG = PACKAGE_ROOT / "config" / "cmd_full_state_identification.yaml"


def _config(**changes):
    values = {
        "robot_name": "nokov1",
        "stream_hz": 50.0,
        "stream_sample_count": 4,
        "preflight_timeout_s": 0.5,
        "arm_confirmation_timeout_s": 0.3,
        "stop_disarm_timeout_s": 1.0,
        "notify_timeout_s": 0.3,
        "max_status_age_s": 0.25,
        "max_motor_age_s": 0.25,
        "status_clear_samples": 2,
    }
    values.update(changes)
    return PropsOffHarnessConfig(**values)


def _status(sequence, now, *, armed=False, info=None, valid=True):
    return StatusSample(
        sample_id=f"status-{sequence}",
        timestamp_s=now,
        supervisor_info=(
            0x0001 | (SUPERVISOR_INFO_IS_ARMED if armed else 0)
        ) if info is None else info,
        valid=valid,
    )


def _motor(
    sequence,
    now,
    *,
    actual_zero=True,
    requested_zero=True,
    valid=True,
    robot="nokov1",
):
    actual = (0.0,) * 4 if actual_zero else (100.0,) * 4
    requested = (0.0,) * 4 if requested_zero else (321.0,) * 4
    return MotorLogSample(
        local_sequence=sequence,
        robot_name=robot,
        topic=f"/{robot}/motor_outputs",
        receive_ros_sec=now,
        receive_monotonic_sec=now,
        firmware_timestamp_ms=sequence * 100,
        values=actual + requested,
        valid=valid,
        actual_outputs_all_zero=actual_zero and valid,
        requested_outputs_all_zero=requested_zero and valid,
        error="" if valid else "malformed motor fixture",
    )


def _motor_report(request_time, *, passed=True, robot="nokov1", distinct=True):
    sequences = (11, 12, 13, 14, 15) if distinct else (11, 11, 13, 14, 15)
    return MotorZeroEvidenceReport(
        passed=passed,
        reason=(
            "fresh post-request motor-zero window confirmed"
            if passed else "insufficient consecutive distinct all-zero motor samples"
        ),
        robot_name=robot,
        topic=f"/{robot}/motor_outputs",
        marker_sequence=10,
        request_monotonic_sec=request_time,
        eligible_sample_count=5,
        consecutive_zero_sample_count=5 if passed else 4,
        required_zero_sample_count=5,
        confirmed_local_sequences=sequences if passed else (),
        confirmed_firmware_timestamps_ms=(1100, 1200, 1300, 1400, 1500) if passed else (),
        latest_sample_age_s=0.0,
        invalid_sample_count_after_marker=0,
        nonzero_actual_sample_count_after_marker=0,
        # m1req..m4req are explicitly diagnostic-only and may stay nonzero.
        nonzero_requested_diagnostic_count_after_marker=5,
    )


def _hold(now=0.0, *, robot="nokov1", report_id=None):
    return HoldReferenceEvidence(
        report_id=report_id or f"hold-{robot}",
        robot_name=robot,
        latest_timestamp_s=now,
        position=(0.25, -0.15, 0.08),
        orientation_xyzw=(0.0, 0.0, 0.0, 1.0),
        distinct_sample_count=3,
        max_position_deviation_m=0.001,
        max_yaw_deviation_rad=0.001,
        valid=True,
    )


def _queue(sequence, now, *, depth=0, outstanding=0, robot="nokov1"):
    return QueueDrainObservation(
        sample_id=f"queue-{sequence}",
        robot_name=robot,
        timestamp_s=now,
        queue_depth=depth,
        outstanding_count=outstanding,
        valid=True,
    )


def _marker(stop, stop_time, *, motor_sequence=10):
    return StopRequestMarker(
        request_id=stop.stop_disarm_request_id,
        request_monotonic_s=stop_time,
        motor_local_sequence_at_request=motor_sequence,
    )


def _request_arm(controller, *, requested_zero=False):
    first_preflight = controller.step(
        now_s=0.0,
        status=_status(0, 0.0, armed=False),
        motor=_motor(1, 0.0, actual_zero=True, requested_zero=requested_zero),
        hold_reference=_hold(0.0),
        queue=_queue(0, 0.0),
    )
    assert first_preflight.phase is PropsOffPhase.PRECHECK
    second_preflight = controller.step(
        now_s=0.01,
        status=_status(1, 0.01, armed=False),
        queue=_queue(1, 0.01),
    )
    assert second_preflight.phase is PropsOffPhase.PRECHECK
    arm = controller.step(
        now_s=0.02,
        status=_status(2, 0.02, armed=False),
        queue=_queue(2, 0.02),
    )
    assert arm.phase is PropsOffPhase.ARM_REQUEST
    assert arm.request_arm
    return arm


def _start_stream(controller, *, requested_zero=False):
    arm = _request_arm(controller, requested_zero=requested_zero)
    first = controller.step(
        now_s=0.04,
        status=_status(3, 0.04, armed=True),
        motor=_motor(2, 0.04, actual_zero=False, requested_zero=False),
        queue=_queue(3, 0.04),
        arm_result=ArmServiceResult(arm.arm_request_id, 0.04, True, True),
    )
    assert first.phase is PropsOffPhase.FINITE_FULLSTATE
    assert first.publish_full_state
    assert first.stream_sequence == 0
    return arm, first


def _advance_to_stop(controller, *, sample_count=4):
    arm, first = _start_stream(controller)
    commands = [first]
    for sequence in range(1, sample_count):
        now = 0.04 + sequence * 0.02
        decision = controller.step(
            now_s=now,
            status=_status(sequence + 1, now, armed=True),
            queue=_queue(sequence + 1, now),
        )
        assert decision.publish_full_state
        commands.append(decision)
    stop_time = 0.04 + sample_count * 0.02
    stop = controller.step(
        now_s=stop_time,
        status=_status(sample_count + 1, stop_time, armed=True),
        queue=_queue(sample_count + 1, stop_time),
    )
    assert stop.phase is PropsOffPhase.STOP_DISARM
    assert stop.request_stop_disarm
    return arm, commands, stop_time, stop


def _accepted_stop(stop, now):
    return AtomicDisarmResult(
        request_id=stop.stop_disarm_request_id,
        timestamp_s=now,
        accepted=True,
        firmware_response_received=True,
        low_level_quiesced=True,
        stop_link_acked=True,
        cancelled_queued_low_level_packets=3,
        outgoing_queue_depth=0,
        outgoing_outstanding_count=0,
        message="exact fresh stop ACK",
    )


def _advance_ground_to_priority(controller, stop_time, stop):
    first_time = stop_time + 0.02
    first = controller.step(
        now_s=first_time,
        status=_status(20, first_time, armed=False),
        motor=_motor(100, first_time, actual_zero=True, requested_zero=False),
        queue=_queue(100, first_time),
        stop_request_marker=_marker(stop, stop_time),
        stop_disarm_result=_accepted_stop(stop, first_time),
        motor_zero_report=_motor_report(stop_time),
    )
    assert first.phase is PropsOffPhase.GROUND_VERIFY
    second_time = first_time + 0.02
    second = controller.step(
        now_s=second_time,
        status=_status(21, second_time, armed=False),
        queue=_queue(101, second_time),
    )
    assert second.phase is PropsOffPhase.GROUND_VERIFY
    third_time = second_time + 0.02
    third = controller.step(
        now_s=third_time,
        status=_status(22, third_time, armed=False),
        queue=_queue(102, third_time),
    )
    assert third.phase is PropsOffPhase.PRIORITY_CLEANUP
    return third_time


def test_nominal_simulation_is_finite_and_requires_exact_notify_ack():
    config = _config(stream_sample_count=10)
    events, actions, report = simulate_nominal_props_off(config)
    assert report["passed"] is True
    assert report["action_counts"] == {
        "arm": 1,
        "full_state": 10,
        "stop_disarm": 1,
        "notify": 1,
    }
    assert report["phase_order"] == [
        "PRECHECK",
        "ARM_REQUEST",
        "FINITE_FULLSTATE",
        "STOP_DISARM",
        "GROUND_VERIFY",
        "PRIORITY_CLEANUP",
        "POST_NOTIFY_VERIFY",
        "FINISHED",
    ]
    assert len(actions) == 13
    assert [row["action"] for row in actions].count("PUBLISH_FULL_STATE") == 10
    assert [row["action"] for row in actions].count("ARM") == 1
    assert [row["action"] for row in actions].count("ATOMIC_STOP_DISARM") == 1
    assert [row["action"] for row in actions].count("NOTIFY_SETPOINTS_STOP") == 1
    stop_index = next(
        index for index, row in enumerate(events) if row["request_stop_disarm"]
    )
    assert not any(row["publish_full_state"] for row in events[stop_index + 1:])
    # The dry-run intentionally proves requested motor values do not gate actual zero.
    assert any(
        row["motor_zero_report_passed"] is True
        and "confirmed" in row["motor_zero_report_reason"]
        for row in events
    )


def test_current_stage2b_policy_cli_nominal_dry_run_is_strictly_complete(tmp_path):
    output = tmp_path / "policy_dry_run"
    result = subprocess.run(
        [
            sys.executable,
            str(VALIDATION_CLI),
            "--dry-run",
            "--config",
            str(STAGE2B_CONFIG),
            "--robot",
            "nokov1",
            "--experiment-id",
            "policy_regression",
            "--trial-id",
            "dryrun_001",
            "--output-dir",
            str(output),
        ],
        text=True,
        capture_output=True,
        check=False,
    )
    combined = result.stdout + result.stderr
    assert result.returncode == 0, combined
    assert "dry-run PASSED" in combined
    assert "dry-run FAILED" not in combined
    summary = json.loads(
        (output / "props_off_summary.json").read_text(encoding="utf-8")
    )
    simulation = summary["simulation"]
    assert simulation["passed"] is True
    assert simulation["final_phase"] == "FINISHED"
    assert simulation["action_counts"] == {
        "arm": 1,
        "full_state": 10,
        "stop_disarm": 1,
        "notify": 1,
    }
    assert summary["hardware_io_performed"] is False


def test_m1req_is_diagnostic_only_but_actual_motor_output_is_a_preflight_gate():
    controller = PropsOffHarnessController(_config(), run_id="mreq-diagnostic")
    arm = _request_arm(controller, requested_zero=False)
    assert arm.request_arm

    blocked = PropsOffHarnessController(_config(), run_id="actual-gate")
    decision = blocked.step(
        now_s=0.0,
        status=_status(0, 0.0),
        motor=_motor(1, 0.0, actual_zero=False, requested_zero=True),
        hold_reference=_hold(0.0),
        queue=_queue(0, 0.0),
    )
    assert decision.phase is PropsOffPhase.SAFE_ABORTED
    assert not decision.request_arm
    assert decision.operator_intervention


def test_hold_command_requires_explicit_fresh_selected_pose_and_is_frozen():
    controller = PropsOffHarnessController(_config(), run_id="explicit-hold")
    waiting = controller.step(
        now_s=0.0,
        status=_status(0, 0.0),
        motor=_motor(1, 0.0),
        queue=_queue(0, 0.0),
    )
    assert waiting.phase is PropsOffPhase.PRECHECK
    assert not waiting.request_arm

    second = controller.step(
        now_s=0.01,
        status=_status(1, 0.01),
        queue=_queue(1, 0.01),
    )
    assert second.phase is PropsOffPhase.PRECHECK
    reference = _hold(0.02)
    arm = controller.step(
        now_s=0.02,
        status=_status(2, 0.02),
        motor=_motor(2, 0.02),
        hold_reference=reference,
        queue=_queue(2, 0.02),
    )
    assert arm.request_arm
    command = controller.step(
        now_s=0.04,
        status=_status(3, 0.04, armed=True),
        motor=_motor(3, 0.04, actual_zero=False),
        queue=_queue(3, 0.04),
        arm_result=ArmServiceResult(arm.arm_request_id, 0.04, True, True),
    )
    assert command.publish_full_state
    assert command.command.position == reference.position
    assert command.command.orientation_xyzw == reference.orientation_xyzw
    assert command.command.position != (0.0, 0.0, 0.0)

    stale = PropsOffHarnessController(_config(), run_id="stale-hold")
    rejected = stale.step(
        now_s=0.30,
        status=_status(3, 0.30),
        motor=_motor(4, 0.30),
        hold_reference=_hold(0.0),
        queue=_queue(3, 0.30),
    )
    assert rejected.phase is PropsOffPhase.SAFE_ABORTED
    assert "stale" in rejected.reason


def test_preflight_requires_three_consecutive_queue_zeros_and_fresh_hold_at_arm():
    controller = PropsOffHarnessController(
        _config(max_hold_reference_age_s=0.02), run_id="preflight-queue"
    )
    controller.step(
        now_s=0.0,
        status=_status(0, 0.0),
        motor=_motor(1, 0.0),
        hold_reference=_hold(0.0, report_id="hold-old"),
        queue=_queue(0, 0.0),
    )
    controller.step(
        now_s=0.01,
        status=_status(1, 0.01),
        queue=_queue(1, 0.01, outstanding=1),
    )
    for sequence, now in ((2, 0.02), (3, 0.03)):
        waiting = controller.step(
            now_s=now,
            status=_status(sequence, now),
            queue=_queue(sequence, now),
        )
        assert waiting.phase is PropsOffPhase.PRECHECK
        assert not waiting.request_arm
    # This is the third zero after reset, but the old hold is now stale.
    stale_wait = controller.step(
        now_s=0.04,
        status=_status(4, 0.04),
        queue=_queue(4, 0.04),
    )
    assert stale_wait.phase is PropsOffPhase.PRECHECK
    assert "stale" in stale_wait.reason
    arm = controller.step(
        now_s=0.05,
        status=_status(5, 0.05),
        hold_reference=_hold(0.05, report_id="hold-fresh"),
        queue=_queue(5, 0.05),
    )
    assert arm.phase is PropsOffPhase.ARM_REQUEST
    assert arm.request_arm


@pytest.mark.parametrize("fatal_bit", [0x0020, 0x0040, 0x0080])
def test_fatal_known_supervisor_conditions_abort_before_arm(fatal_bit):
    controller = PropsOffHarnessController(_config(), run_id=f"fatal-{fatal_bit}")
    decision = controller.step(
        now_s=0.0,
        status=_status(0, 0.0, info=0x0001 | fatal_bit),
        motor=_motor(1, 0.0),
        hold_reference=_hold(0.0),
        queue=_queue(0, 0.0),
    )
    assert decision.phase is PropsOffPhase.SAFE_ABORTED
    assert "fatal supervisor" in decision.reason
    assert not decision.request_arm


def test_can_be_armed_must_be_set_before_arm_request():
    controller = PropsOffHarnessController(_config(), run_id="cannot-arm")
    decision = controller.step(
        now_s=0.0,
        status=_status(0, 0.0, info=0),
        motor=_motor(1, 0.0),
        hold_reference=_hold(0.0),
        queue=_queue(0, 0.0),
    )
    assert decision.phase is PropsOffPhase.SAFE_ABORTED
    assert "CAN_BE_ARMED" in decision.reason


def test_arm_adapter_and_controller_reject_truthy_non_boolean_response():
    controller = PropsOffHarnessController(_config(), run_id="strict-arm")
    arm = _request_arm(controller)
    adapted = arm_result_from_service_response(
        arm.arm_request_id,
        0.04,
        SimpleNamespace(accepted="true", firmware_response_received=1),
    )
    assert adapted.accepted is False
    assert adapted.firmware_response_received is False
    decision = controller.step(
        now_s=0.04,
        status=_status(3, 0.04, armed=False),
        arm_result=adapted,
    )
    assert decision.phase is PropsOffPhase.STOP_DISARM
    assert decision.request_stop_disarm
    assert not decision.publish_full_state
    assert controller.stop_request_count == 1


def test_any_fault_after_arm_permanently_closes_stream_and_requests_stop_once():
    controller = PropsOffHarnessController(_config(), run_id="fault-stop")
    _start_stream(controller)
    fault = controller.step(
        now_s=0.06,
        status=_status(4, 0.06, info=0x0800),
    )
    assert fault.request_stop_disarm
    assert fault.phase is PropsOffPhase.STOP_DISARM
    assert controller.stream_closed
    assert controller.stop_request_count == 1

    waiting = controller.step(
        now_s=0.08,
        status=_status(5, 0.08, armed=False),
    )
    assert not waiting.publish_full_state
    assert not waiting.request_stop_disarm
    assert controller.stop_request_count == 1


def test_stream_lateness_fails_closed_instead_of_catching_up_commands():
    controller = PropsOffHarnessController(
        _config(max_stream_lateness_periods=1.0), run_id="late"
    )
    _start_stream(controller)
    decision = controller.step(
        now_s=0.10,
        status=_status(2, 0.10, armed=True),
    )
    assert decision.request_stop_disarm
    assert not decision.publish_full_state
    assert "lateness" in decision.reason


def test_stop_requires_exact_service_counts_two_fresh_status_and_motor_report():
    controller = PropsOffHarnessController(_config(), run_id="ground-evidence")
    _, _, stop_time, stop = _advance_to_stop(controller)
    first_time = stop_time + 0.02
    first = controller.step(
        now_s=first_time,
        status=_status(20, first_time, armed=False),
        motor=_motor(100, first_time, actual_zero=True, requested_zero=False),
        queue=_queue(100, first_time),
        stop_request_marker=_marker(stop, stop_time),
        stop_disarm_result=_accepted_stop(stop, first_time),
        motor_zero_report=_motor_report(stop_time),
    )
    assert first.phase is PropsOffPhase.GROUND_VERIFY
    assert not first.request_notify

    second_time = first_time + 0.02
    second = controller.step(
        now_s=second_time,
        status=_status(21, second_time, armed=False),
        queue=_queue(101, second_time),
    )
    assert second.phase is PropsOffPhase.GROUND_VERIFY
    assert not second.request_notify

    third_time = second_time + 0.02
    third = controller.step(
        now_s=third_time,
        status=_status(22, third_time, armed=False),
        queue=_queue(102, third_time),
    )
    assert third.phase is PropsOffPhase.PRIORITY_CLEANUP

    notify_time = third_time + 0.02
    notify = controller.step(
        now_s=notify_time,
        status=_status(23, notify_time, armed=False),
        motor=_motor(101, notify_time, actual_zero=True, requested_zero=False),
        queue=_queue(103, notify_time),
    )
    assert notify.request_notify
    assert notify.phase is PropsOffPhase.PRIORITY_CLEANUP
    ack_time = notify_time + 0.02
    acked = controller.step(
        now_s=ack_time,
        status=_status(24, ack_time, armed=False),
        motor=_motor(102, ack_time, actual_zero=True, requested_zero=False),
        queue=_queue(104, ack_time),
        notify_result=NotifyResult(
            notify.notify_request_id,
            ack_time,
            True,
            True,
            "exact notify ACK",
        ),
    )
    assert acked.phase is PropsOffPhase.POST_NOTIFY_VERIFY
    verify_time = ack_time + 0.02
    finished = controller.step(
        now_s=verify_time,
        status=_status(25, verify_time, armed=False),
        motor=_motor(103, verify_time, actual_zero=True, requested_zero=False),
        queue=_queue(105, verify_time),
    )
    assert finished.phase is PropsOffPhase.FINISHED
    assert finished.finished


def test_pre_request_or_one_clear_status_cannot_unlock_notify():
    controller = PropsOffHarnessController(_config(), run_id="fresh-status")
    _, _, stop_time, stop = _advance_to_stop(controller)
    # The armed Status supplied with the stop action predates the request boundary.
    first_time = stop_time + 0.02
    decision = controller.step(
        now_s=first_time,
        status=_status(30, first_time, armed=False),
        motor=_motor(100, first_time, actual_zero=True),
        queue=_queue(100, first_time),
        stop_request_marker=_marker(stop, stop_time),
        stop_disarm_result=_accepted_stop(stop, first_time),
        motor_zero_report=_motor_report(stop_time),
    )
    assert decision.phase is PropsOffPhase.GROUND_VERIFY
    assert not decision.request_notify
    waiting = controller.step(now_s=first_time + 0.01)
    assert waiting.phase is PropsOffPhase.GROUND_VERIFY
    assert not waiting.request_notify


def test_incomplete_atomic_response_is_stop_unconfirmed():
    controller = PropsOffHarnessController(_config(), run_id="bad-stop")
    _, _, stop_time, stop = _advance_to_stop(controller)
    incomplete = AtomicDisarmResult(
        stop.stop_disarm_request_id,
        stop_time + 0.02,
        True,
        True,
        True,
        True,
        1,
        0,
        1,
        "outstanding remains",
    )
    decision = controller.step(
        now_s=stop_time + 0.02,
        status=_status(30, stop_time + 0.02, armed=False),
        stop_request_marker=_marker(stop, stop_time),
        stop_disarm_result=incomplete,
    )
    assert decision.phase is PropsOffPhase.STOP_UNCONFIRMED
    assert decision.operator_intervention
    assert not decision.finished


def test_atomic_result_without_actual_call_async_marker_is_rejected():
    controller = PropsOffHarnessController(_config(), run_id="missing-marker")
    _, _, stop_time, stop = _advance_to_stop(controller)
    decision = controller.step(
        now_s=stop_time + 0.02,
        status=_status(30, stop_time + 0.02, armed=False),
        stop_disarm_result=_accepted_stop(stop, stop_time + 0.02),
    )
    assert decision.phase is PropsOffPhase.STOP_UNCONFIRMED
    assert "call_async marker" in decision.reason


def test_three_distinct_queue_zeros_are_required_and_nonzero_resets_window():
    controller = PropsOffHarnessController(_config(), run_id="queue-window")
    _, _, stop_time, stop = _advance_to_stop(controller)
    first_time = stop_time + 0.02
    first = controller.step(
        now_s=first_time,
        status=_status(30, first_time, armed=False),
        motor=_motor(100, first_time, actual_zero=True),
        queue=_queue(100, first_time),
        stop_request_marker=_marker(stop, stop_time),
        stop_disarm_result=_accepted_stop(stop, first_time),
        motor_zero_report=_motor_report(stop_time),
    )
    assert first.phase is PropsOffPhase.GROUND_VERIFY
    controller.step(
        now_s=first_time + 0.02,
        status=_status(31, first_time + 0.02, armed=False),
        queue=_queue(101, first_time + 0.02),
    )
    reset = controller.step(
        now_s=first_time + 0.04,
        status=_status(32, first_time + 0.04, armed=False),
        queue=_queue(102, first_time + 0.04, outstanding=1),
    )
    assert reset.phase is PropsOffPhase.GROUND_VERIFY
    for offset, sequence in ((0.06, 103), (0.08, 104)):
        waiting = controller.step(
            now_s=first_time + offset,
            status=_status(sequence, first_time + offset, armed=False),
            queue=_queue(sequence, first_time + offset),
        )
        assert waiting.phase is PropsOffPhase.GROUND_VERIFY
    passed = controller.step(
        now_s=first_time + 0.10,
        status=_status(105, first_time + 0.10, armed=False),
        queue=_queue(105, first_time + 0.10),
    )
    assert passed.phase is PropsOffPhase.PRIORITY_CLEANUP


def test_ground_verify_rejects_actual_motor_reversal_after_zero_report():
    controller = PropsOffHarnessController(_config(), run_id="motor-reversal")
    _, _, stop_time, stop = _advance_to_stop(controller)
    first_time = stop_time + 0.02
    controller.step(
        now_s=first_time,
        status=_status(30, first_time, armed=False),
        motor=_motor(100, first_time, actual_zero=True),
        queue=_queue(100, first_time),
        stop_request_marker=_marker(stop, stop_time),
        stop_disarm_result=_accepted_stop(stop, first_time),
        motor_zero_report=_motor_report(stop_time),
    )
    reversed_motor = controller.step(
        now_s=first_time + 0.02,
        status=_status(31, first_time + 0.02, armed=False),
        motor=_motor(101, first_time + 0.02, actual_zero=False),
        queue=_queue(101, first_time + 0.02),
    )
    assert reversed_motor.phase is PropsOffPhase.STOP_UNCONFIRMED
    assert "became nonzero" in reversed_motor.reason


def test_old_arm_response_fields_and_missing_disarm_counters_fail_closed():
    old = SimpleNamespace(
        accepted=True,
        firmware_response_received=True,
        low_level_quiesced=True,
        stop_link_acked=True,
    )
    result = atomic_disarm_result_from_service_response("stop-1", 1.0, old)
    assert result.cancelled_queued_low_level_packets is None
    assert result.outgoing_queue_depth is None
    assert result.outgoing_outstanding_count is None
    assert result.completed is False


def test_motor_report_must_match_stop_marker_and_contain_distinct_window():
    controller = PropsOffHarnessController(_config(), run_id="motor-marker")
    _, _, stop_time, stop = _advance_to_stop(controller)
    malformed = _motor_report(stop_time, distinct=False)
    decision = controller.step(
        now_s=stop_time + 0.02,
        status=_status(30, stop_time + 0.02, armed=False),
        stop_request_marker=_marker(stop, stop_time),
        stop_disarm_result=_accepted_stop(stop, stop_time + 0.02),
        motor_zero_report=malformed,
    )
    assert decision.phase is PropsOffPhase.STOP_UNCONFIRMED
    assert "distinct" in decision.reason


def test_motor_report_cannot_weaken_the_five_sample_contract():
    controller = PropsOffHarnessController(_config(), run_id="motor-five")
    _, _, stop_time, stop = _advance_to_stop(controller)
    weakened = dataclasses.replace(
        _motor_report(stop_time),
        required_zero_sample_count=4,
        consecutive_zero_sample_count=4,
        confirmed_local_sequences=(11, 12, 13, 14),
        confirmed_firmware_timestamps_ms=(1100, 1200, 1300, 1400),
    )
    decision = controller.step(
        now_s=stop_time + 0.02,
        status=_status(30, stop_time + 0.02, armed=False),
        queue=_queue(100, stop_time + 0.02),
        stop_request_marker=_marker(stop, stop_time),
        stop_disarm_result=_accepted_stop(stop, stop_time + 0.02),
        motor_zero_report=weakened,
    )
    assert decision.phase is PropsOffPhase.STOP_UNCONFIRMED
    assert "counts" in decision.reason


@pytest.mark.parametrize("reversal", ["status", "motor", "queue"])
def test_priority_cleanup_fails_closed_on_any_safety_reversal(reversal):
    controller = PropsOffHarnessController(_config(), run_id=f"reverse-{reversal}")
    _, _, stop_time, stop = _advance_to_stop(controller)
    priority_time = _advance_ground_to_priority(controller, stop_time, stop)
    now = priority_time + 0.02
    decision = controller.step(
        now_s=now,
        status=_status(40, now, armed=reversal == "status"),
        motor=_motor(110, now, actual_zero=reversal != "motor"),
        queue=_queue(
            110,
            now,
            outstanding=1 if reversal == "queue" else 0,
        ),
    )
    assert decision.phase is PropsOffPhase.STOP_UNCONFIRMED
    assert not decision.request_notify
    assert not decision.finished


def test_notify_acceptance_without_exact_link_ack_never_finishes():
    controller = PropsOffHarnessController(_config(), run_id="notify-no-ack")
    _, _, stop_time, stop = _advance_to_stop(controller)
    priority_time = _advance_ground_to_priority(controller, stop_time, stop)
    notify_time = priority_time + 0.02
    notify = controller.step(
        now_s=notify_time,
        status=_status(30, notify_time, armed=False),
        motor=_motor(101, notify_time, actual_zero=True),
        queue=_queue(103, notify_time),
    )
    decision = controller.step(
        now_s=notify_time + 0.02,
        status=_status(31, notify_time + 0.02, armed=False),
        motor=_motor(102, notify_time + 0.02, actual_zero=True),
        queue=_queue(104, notify_time + 0.02),
        notify_result=NotifyResult(
            notify.notify_request_id,
            notify_time + 0.02,
            True,
            False,
            "no ACK",
        ),
    )
    assert decision.phase is PropsOffPhase.STOP_UNCONFIRMED
    assert not decision.finished


def test_invalid_latest_motor_evidence_aborts_instead_of_reusing_cached_sample():
    controller = PropsOffHarnessController(_config(), run_id="invalid-motor")
    _request_arm(controller)
    decision = controller.step(
        now_s=0.04,
        status=_status(3, 0.04, armed=False),
        motor=_motor(2, 0.04, valid=False),
    )
    assert decision.request_stop_disarm
    assert "invalid" in decision.reason


def test_configuration_enforces_short_finite_stream():
    with pytest.raises(ValueError, match="must not exceed"):
        _config(stream_sample_count=MAX_STREAM_COMMANDS + 1)
    with pytest.raises(ValueError, match="duration"):
        _config(stream_hz=10.0, stream_sample_count=10)
    with pytest.raises(ValueError, match="too short"):
        _config(stop_disarm_timeout_s=0.5)


def test_dry_run_evidence_is_nonoverwriting_and_checksum_complete(tmp_path):
    output = tmp_path / "props_off_dryrun"
    destination, summary = write_dry_run_evidence(
        _config(stream_sample_count=10),
        experiment_id="stage2b_props_off",
        trial_id="dryrun_test",
        output_dir=output,
    )
    assert destination == output
    assert summary["mode"] == "dry_run"
    assert summary["hardware_io_performed"] is False
    assert summary["ready_for_props_off_hardware"] is False
    assert summary["simulation"]["passed"] is True
    assert set(path.name for path in output.iterdir()) == {
        "props_off_events.csv",
        "props_off_actions.csv",
        "props_off_summary.json",
        "SHA256SUMS",
    }
    persisted = json.loads(
        (output / "props_off_summary.json").read_text(encoding="utf-8")
    )
    assert persisted["ros_initialized"] is False
    assert persisted["radio_connected"] is False
    with (output / "props_off_actions.csv").open(
        newline="", encoding="utf-8"
    ) as stream:
        action_rows = list(csv.DictReader(stream))
        assert len(action_rows) == 13
        assert sum(
            row["action"] == "PUBLISH_FULL_STATE" for row in action_rows
        ) == 10
    subprocess.run(
        ["sha256sum", "--check", "SHA256SUMS"],
        cwd=output,
        check=True,
        capture_output=True,
        text=True,
    )
    with pytest.raises(FileExistsError):
        write_dry_run_evidence(
            _config(),
            experiment_id="stage2b_props_off",
            trial_id="must_not_overwrite",
            output_dir=output,
        )


def test_execute_cli_is_blocked_before_output_or_forbidden_imports(tmp_path):
    output = tmp_path / "must_not_exist"
    result = subprocess.run(
        [
            sys.executable,
            str(MODULE),
            "--execute",
            "--robot",
            "nokov1",
            "--output-dir",
            str(output),
        ],
        text=True,
        capture_output=True,
        check=False,
    )
    assert result.returncode != 0
    assert "REAL PROPS-OFF EXECUTION BLOCKED" in result.stdout + result.stderr
    assert not output.exists()

    tree = ast.parse(MODULE.read_text(encoding="utf-8"))
    imported = {
        alias.name
        for node in ast.walk(tree)
        if isinstance(node, ast.Import)
        for alias in node.names
    }
    imported.update(
        node.module or ""
        for node in ast.walk(tree)
        if isinstance(node, ast.ImportFrom)
    )
    assert not any(
        name.startswith(("rclpy", "crazyflie_py", "crazyflie_interfaces"))
        for name in imported
    )
