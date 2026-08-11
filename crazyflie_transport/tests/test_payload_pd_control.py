from math import cos, pi, sin
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from payload_transport.controller import PayloadPDController
from payload_transport.estimation import RigidBodyMotionEstimator
from payload_transport.math3d import quaternion_to_rotation_matrix
from payload_transport.mission import PayloadTransportMission
from payload_transport.mocap import NokovPoseMonitor
from payload_transport.recording import next_run_directory
from payload_transport.safety import check_statuses, payload_swing_metrics
from payload_transport.trajectory import Smoothstep7Trajectory
from crazyflie_interfaces.msg import Status
from motion_capture_tracking_interfaces.msg import NamedPoseArray


SUPPORTS = np.asarray(
    [
        [0.0, 1.0],
        [-np.sqrt(3.0) / 2.0, -0.5],
        [np.sqrt(3.0) / 2.0, -0.5],
    ]
)


def rotation_x(angle):
    return np.asarray(
        [
            [1.0, 0.0, 0.0],
            [0.0, cos(angle), -sin(angle)],
            [0.0, sin(angle), cos(angle)],
        ]
    )


def rotation_y(angle):
    return np.asarray(
        [
            [cos(angle), 0.0, sin(angle)],
            [0.0, 1.0, 0.0],
            [-sin(angle), 0.0, cos(angle)],
        ]
    )


def compute(controller, rotation=np.eye(3), **overrides):
    arguments = {
        "nominal_uav_positions_m": np.zeros((3, 3)),
        "desired_payload_position_m": np.zeros(3),
        "desired_payload_velocity_mps": np.zeros(3),
        "actual_payload_position_m": np.zeros(3),
        "payload_rotation_body_to_world": rotation,
        "payload_linear_velocity_world_mps": np.zeros(3),
        "payload_angular_velocity_world_rad_s": np.zeros(3),
        "dt_s": 0.05,
    }
    arguments.update(overrides)
    return controller.compute(**arguments)


def test_smoothstep7_reference_has_zero_endpoint_velocity():
    trajectory = Smoothstep7Trajectory([1.0, 2.0, 3.0], [1.5, 0.0, 0.0], 15.0)
    start = trajectory.sample(0.0)
    end = trajectory.sample(15.0)
    assert start.position_m == pytest.approx([1.0, 2.0, 3.0])
    assert start.velocity_mps == pytest.approx([0.0, 0.0, 0.0])
    assert end.position_m == pytest.approx([2.5, 2.0, 3.0])
    assert end.velocity_mps == pytest.approx([0.0, 0.0, 0.0])
    assert trajectory.sample(7.5).progress == pytest.approx(0.5)


def test_estimator_handles_quaternion_sign_and_real_timestamp():
    estimator = RigidBodyMotionEstimator(
        velocity_cutoff_hz=0.0, angular_velocity_cutoff_hz=0.0
    )
    first = estimator.update(1.0, [0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0])
    second = estimator.update(1.1, [0.01, 0.0, 0.0], [0.0, 0.0, 0.0, -1.0])
    assert not first.derivative_valid
    assert second.derivative_valid
    assert second.linear_velocity_world_mps == pytest.approx([0.1, 0.0, 0.0])
    assert second.angular_velocity_world_rad_s == pytest.approx([0.0, 0.0, 0.0])


def test_ground_capture_removes_marker_mounting_bias():
    marker_bias = rotation_x(0.25) @ rotation_y(-0.11)
    payload_up_body = marker_bias.T @ np.asarray([0.0, 0.0, 1.0])
    controller = PayloadPDController(SUPPORTS, payload_up_body)
    output = compute(controller, marker_bias)
    assert output.tilt_angle_rad == pytest.approx(0.0, abs=1.0e-8)
    assert output.differential_height_m == pytest.approx([0.0, 0.0, 0.0])


def test_positive_roll_lowers_positive_y_support_with_zero_mean_allocation():
    controller = PayloadPDController(
        SUPPORTS,
        [0.0, 0.0, 1.0],
        maximum_differential_z_rate_mps=10.0,
    )
    output = compute(controller, rotation_x(0.20))
    assert output.differential_height_m[0] < 0.0
    assert np.mean(output.differential_height_m) == pytest.approx(0.0, abs=1.0e-12)
    assert np.max(np.abs(output.differential_height_m)) <= 0.015


def test_position_feedback_and_rate_limits_are_bounded():
    controller = PayloadPDController(SUPPORTS, [0.0, 0.0, 1.0])
    output = compute(
        controller,
        desired_payload_position_m=[1.0, 1.0, 1.0],
        desired_payload_velocity_mps=[1.0, 0.0, 0.0],
    )
    # First 50 ms sample is additionally protected by correction rate limits.
    assert np.linalg.norm(output.common_correction_m[:2]) <= 0.006000001
    assert abs(output.common_correction_m[2]) <= 0.002000001
    assert np.max(np.linalg.norm(output.target_positions_m, axis=1)) <= 0.045000001
    tilted = compute(controller, rotation_x(0.50))
    assert np.max(np.abs(tilted.differential_height_m)) <= 0.001500001


def test_default_yaml_loads_without_ros_initialization():
    root = Path(__file__).resolve().parents[1]
    mission = PayloadTransportMission(root / "config" / "payload_pd_transport.yaml")
    assert mission.robot_names == ("nokov1", "nokov2", "nokov3")
    assert mission.payload_name == "payload"
    assert mission.config["mission"]["control_rate_hz"] == 20.0
    assert mission.config["mission"]["distance_m"] == 0.0
    controller = mission.config["controller"]
    assert controller["center_kp"] == [0.030, 0.030, 0.10]
    assert controller["center_kd_s"] == [0.015, 0.015, 0.04]
    assert controller["tilt_kp_m_per_rad"] == pytest.approx(0.01125)
    assert controller["tilt_kd_m_s_per_rad"] == pytest.approx(0.002)
    assert controller["maximum_common_xy_rate_mps"] == pytest.approx(0.12)
    assert controller["maximum_differential_z_rate_mps"] == pytest.approx(0.03)
    assert mission.config["safety"][
        "payload_relative_swing_abort_dwell_s"
    ] == pytest.approx(0.10)
    assert mission.config["safety"]["payload_tilt_abort_dwell_s"] == pytest.approx(
        0.10
    )


def test_swing_gate_accepts_quiet_window_and_rejects_trial002_mode():
    root = Path(__file__).resolve().parents[1]
    mission = PayloadTransportMission(root / "config" / "payload_pd_transport.yaml")
    timestamps = np.linspace(0.0, 3.0, 301)

    quiet = payload_swing_metrics(
        timestamps,
        np.column_stack(
            [0.005 * np.sin(2.0 * pi * timestamps), np.zeros_like(timestamps)]
        ),
        np.full_like(timestamps, 6.0),
    )
    assert mission._swing_gate_failures(quiet) == []

    trial002_like = payload_swing_metrics(
        timestamps,
        np.column_stack(
            [
                np.zeros_like(timestamps),
                0.050 * np.sin(2.0 * pi * 0.962 * timestamps),
            ]
        ),
        6.0 + 6.0 * np.sin(2.0 * pi * 0.962 * timestamps),
    )
    failures = mission._swing_gate_failures(trial002_like)
    assert any("相对XY RMS" in failure for failure in failures)
    assert any("单轴峰峰值" in failure for failure in failures)
    assert any("相对水平速度RMS" in failure for failure in failures)

    timestamps_with_gap = np.concatenate(
        [np.linspace(0.0, 0.5, 101), np.linspace(2.5, 3.0, 101)]
    )
    quiet_with_gap = payload_swing_metrics(
        timestamps_with_gap,
        np.zeros((timestamps_with_gap.size, 2)),
        np.full_like(timestamps_with_gap, 6.0),
    )
    assert any(
        "最大采样间隔" in failure
        for failure in mission._swing_gate_failures(quiet_with_gap)
    )


def test_start_geometry_requires_near_equilateral_triangle():
    root = Path(__file__).resolve().parents[1]
    mission = PayloadTransportMission(root / "config" / "payload_pd_transport.yaml")
    equilateral = {
        "nokov1": np.asarray([0.0, 0.0, 0.0]),
        "nokov2": np.asarray([0.50, 0.0, 0.0]),
        "nokov3": np.asarray([0.25, np.sqrt(3.0) * 0.25, 0.0]),
    }
    minimum, spread = mission._validate_start_geometry(equilateral)
    assert minimum == pytest.approx(0.50)
    assert spread == pytest.approx(0.0, abs=1.0e-12)

    uneven = dict(equilateral)
    uneven["nokov3"] = np.asarray([0.25, 0.70, 0.0])
    with pytest.raises(RuntimeError, match="接近等边"):
        mission._validate_start_geometry(uneven)


def test_run_directory_selects_next_free_trial(tmp_path):
    first, experiment, trial = next_run_directory(tmp_path, "payload_pd_001", None)
    second, _, second_trial = next_run_directory(tmp_path, "payload_pd_001", None)
    assert first.is_dir() and second.is_dir()
    assert experiment == "payload_pd_001"
    assert trial == "trial_001"
    assert second_trial == "trial_002"


def test_low_power_is_a_warning_not_an_abort():
    class FakeCrazyflie:
        def get_status(self):
            return {
                "timestamp_sec": 10,
                "timestamp_nsec": 0,
                "supervisor": Status.SUPERVISOR_INFO_CAN_BE_ARMED,
                "battery": 3.15,
                "pm_state": Status.PM_STATE_LOW_POWER,
            }

    snapshots, warnings = check_statuses(
        {"nokov1": FakeCrazyflie()},
        now_s=10.1,
        maximum_age_s=4.0,
        require_armed=False,
    )
    assert snapshots["nokov1"]["battery"] == pytest.approx(3.15)
    assert len(warnings) == 1
    assert "只记录" in warnings[0]


def test_armed_status_must_also_report_can_fly():
    class FakeCrazyflie:
        def __init__(self, supervisor):
            self.supervisor = supervisor

        def get_status(self):
            return {
                "timestamp_sec": 10,
                "timestamp_nsec": 0,
                "supervisor": self.supervisor,
                "pm_state": 0,
            }

    with pytest.raises(RuntimeError, match="不允许飞行"):
        check_statuses(
            {"nokov1": FakeCrazyflie(Status.SUPERVISOR_INFO_IS_ARMED)},
            now_s=10.1,
            maximum_age_s=4.0,
            require_armed=True,
        )
    snapshots, _ = check_statuses(
        {
            "nokov1": FakeCrazyflie(
                Status.SUPERVISOR_INFO_IS_ARMED
                | Status.SUPERVISOR_INFO_CAN_FLY
            )
        },
        now_s=10.1,
        maximum_age_s=4.0,
        require_armed=True,
    )
    assert "nokov1" in snapshots


def test_preflight_sets_and_verifies_pid_per_vehicle():
    root = Path(__file__).resolve().parents[1]
    mission = PayloadTransportMission(root / "config" / "payload_pd_transport.yaml")

    class FakeCrazyflie:
        def __init__(self):
            self.value = 0
            self.set_calls = []

        def setParam(self, name, value):
            self.set_calls.append((name, value))
            self.value = value

        def getParam(self, name):
            assert name == "stabilizer.controller"
            return self.value

    class FakeTimeHelper:
        def time(self):
            return 0.0

        def sleep(self, _duration):
            raise AssertionError("immediate parameter updates should not need a retry")

    events = []
    mission.crazyflies = {
        name: FakeCrazyflie() for name in mission.robot_names
    }
    mission.time_helper = FakeTimeHelper()
    mission.recorder = SimpleNamespace(
        event=lambda event, details: events.append((event, details))
    )

    values = mission._ensure_pid_controllers()

    assert values == {name: 1 for name in mission.robot_names}
    assert all(
        crazyflie.set_calls == [("stabilizer.controller", 1)]
        for crazyflie in mission.crazyflies.values()
    )
    assert events[0][0] == "ONBOARD_PID_ENSURED"


def test_preflight_rejects_pid_parameter_that_cannot_be_set():
    root = Path(__file__).resolve().parents[1]
    mission = PayloadTransportMission(root / "config" / "payload_pd_transport.yaml")

    class FakeCrazyflie:
        def setParam(self, _name, _value):
            pass

        def getParam(self, _name):
            return 0

    class FakeTimeHelper:
        def __init__(self):
            self.now = 0.0

        def time(self):
            return self.now

        def sleep(self, duration):
            self.now += duration

    mission.crazyflies = {
        name: FakeCrazyflie() for name in mission.robot_names
    }
    mission.time_helper = FakeTimeHelper()
    mission.recorder = SimpleNamespace(event=lambda *_args: None)

    with pytest.raises(RuntimeError, match="未能确认三机 PID"):
        mission._ensure_pid_controllers()


def test_frozen_mocap_header_is_not_treated_as_fresh():
    monitor = NokovPoseMonitor.__new__(NokovPoseMonitor)
    monitor.required_names = ("payload",)
    monitor.required_set = {"payload"}
    monitor.latest = {"payload": object()}
    monitor.invalid_reason = {}
    monitor.last_seen = {"payload": 9.95}
    monitor.last_header_progress_receive_s = 9.0

    with pytest.raises(RuntimeError, match="header 已冻结"):
        monitor.require_fresh(0.5, now_s=10.0)


def test_mocap_header_rollback_clears_motion_history():
    monitor = NokovPoseMonitor.__new__(NokovPoseMonitor)
    reset_calls = []
    monitor.now = lambda: 10.0
    monitor.required_set = {"payload"}
    monitor.estimators = {
        "payload": SimpleNamespace(reset=lambda: reset_calls.append("payload"))
    }
    monitor.history = {"payload": [SimpleNamespace(receive_time_s=9.0)]}
    monitor.latest = {}
    monitor.estimates = {}
    monitor.last_seen = {}
    monitor.invalid_reason = {}
    monitor.last_header_time_s = 2.0
    monitor.last_header_progress_receive_s = 9.0
    monitor.history_seconds = 8.0
    monitor.frame_callback = None

    message = NamedPoseArray()
    message.header.stamp.sec = 1
    monitor._callback(message)

    assert reset_calls == ["payload"]
    assert monitor.history["payload"] == []
    assert monitor.last_header_time_s == pytest.approx(1.0)


def test_landing_gate_uses_uav_poses_and_rejects_invalid_derivative():
    root = Path(__file__).resolve().parents[1]
    mission = PayloadTransportMission(root / "config" / "payload_pd_transport.yaml")
    required_calls = []

    class FakeMonitor:
        def __init__(self):
            self.latest = {
                name: SimpleNamespace(
                    position_m=np.asarray([0.0, 0.0, 0.08]),
                    timestamp_s=12.0,
                )
                for name in mission.robot_names
            }
            self.estimates = {
                name: SimpleNamespace(
                    linear_velocity_world_mps=np.zeros(3),
                    derivative_valid=name != "nokov2",
                )
                for name in mission.robot_names
            }

        def require_fresh(self, maximum_age_s, now_s, names=None):
            required_calls.append(tuple(names))

    class FakeCrazyflie:
        def get_status(self):
            return None

    mission.monitor = FakeMonitor()
    mission.crazyflies = {
        name: FakeCrazyflie() for name in mission.robot_names
    }
    mission.recorder = SimpleNamespace(record_status=lambda *_args: None)
    mission._ground_uav_z = {name: 0.0 for name in mission.robot_names}

    low, _, _ = mission._landing_observation(12.0)
    assert not low
    mission.monitor.estimates["nokov2"].derivative_valid = True
    low, _, _ = mission._landing_observation(12.0)
    assert low
    assert required_calls == [mission.robot_names, mission.robot_names]


def test_ground_priority_cleanup_awaits_broadcast_notify_without_gap():
    root = Path(__file__).resolve().parents[1]
    mission = PayloadTransportMission(root / "config" / "payload_pd_transport.yaml")
    calls = []

    class FakeFuture:
        def done(self):
            return True

        def result(self):
            return SimpleNamespace(accepted=True, link_acked=True, message="")

    class FakeClient:
        def call_async(self, request):
            calls.append(
                (
                    "notify_all",
                    request.group_mask,
                    request.remain_valid_millisecs,
                )
            )
            return FakeFuture()

    class FakeTimeHelper:
        def sleep(self, duration):
            calls.append(("sleep", duration))

    class FakeRecorder:
        def event(self, event, details):
            calls.append(("event", event, details["remain_valid_ms"]))

    mission._notify_all_client = FakeClient()
    mission.time_helper = FakeTimeHelper()
    mission.recorder = FakeRecorder()
    mission.streaming = True
    mission._stop_streaming()

    assert calls == [
        ("notify_all", 0, 150),
        ("event", "STREAM_PRIORITY_RELEASED", 150),
    ]
    assert not mission.streaming


def test_airborne_fallback_completes_land_before_notify():
    root = Path(__file__).resolve().parents[1]
    mission = PayloadTransportMission(root / "config" / "payload_pd_transport.yaml")
    calls = []

    class FakeTimeHelper:
        def sleep(self, duration):
            calls.append(("radio_drain", duration))

    mission.time_helper = FakeTimeHelper()
    mission.streaming = True
    mission._issue_high_level_land = lambda: calls.append(("land_complete",))
    mission._stop_streaming = lambda: calls.append(("notify",))

    mission._fallback_high_level_land()

    assert calls == [
        ("land_complete",),
        ("radio_drain", 0.05),
        ("notify",),
    ]
