from types import SimpleNamespace
import threading

import numpy as np
import pytest

from crazyflie_bi_apf_rrt.runtime import FlightController
from crazyflie_bi_apf_rrt.runtime import RuntimeSafetyError
from crazyflie_bi_apf_rrt.runtime import SafetyMonitor
from crazyflie_bi_apf_rrt.mission import _confirm


class _ArmService:
    def __init__(self, future, ready=True):
        self.future = future
        self.ready = ready
        self.requests = []

    def call_async(self, request):
        self.requests.append(request)
        return self.future

    def service_is_ready(self):
        return self.ready

    def wait_for_service(self, timeout_sec):
        del timeout_sec
        return self.ready


class _ImmediateFuture:
    def __init__(self, response=None, exception=None):
        self._response = (
            response if response is not None else SimpleNamespace())
        self._exception = exception

    def done(self):
        return True

    def exception(self):
        return self._exception

    def result(self):
        return self._response


class _Logger:
    def __init__(self):
        self.warnings = []

    def warning(self, message):
        self.warnings.append(message)


class _Node:
    def __init__(self):
        self.logger = _Logger()

    def get_logger(self):
        return self.logger


class _TimeHelper:
    def __init__(self, on_sleep=None):
        self.now = 0.0
        self.on_sleep = on_sleep

    def time(self):
        return self.now

    def sleep(self, duration):
        self.now += duration
        if self.on_sleep is not None:
            self.on_sleep(self.now)


def _sample(stamp, *, armed=False):
    from crazyflie_interfaces.msg import Status

    seconds = int(stamp)
    nanoseconds = int(round((stamp - seconds) * 1e9))
    supervisor = Status.SUPERVISOR_INFO_CAN_BE_ARMED
    if armed:
        supervisor |= Status.SUPERVISOR_INFO_IS_ARMED
    return {
        'timestamp_sec': seconds,
        'timestamp_nsec': nanoseconds,
        'supervisor': supervisor,
        'pm_state': Status.PM_STATE_BATTERY,
    }


def _config(*, require_status=True, require_live_pose=False):
    return SimpleNamespace(
        safety=SimpleNamespace(
            require_status=require_status,
            max_status_age_s=3.0,
            require_live_pose=require_live_pose,
            workspace_min_xyz=np.asarray([-5.0, -5.0, -1.0]),
            workspace_max_xyz=np.asarray([5.0, 5.0, 2.0]),
            vehicle_radius_m=0.07,
            emergency_obstacle_clearance_m=0.03,
            tracking_reserve_m=0.05,
            min_pair_distance_m=0.25,
            touchdown_tolerance_m=0.10,
        ),
        flight=SimpleNamespace(
            height_m=0.5,
            takeoff_duration_s=3.0,
            land_height_m=0.04,
            land_duration_s=3.0,
            min_segment_duration_s=1.0,
            cruise_speed_mps=0.25,
            settle_time_s=0.0,
        ),
        operation=SimpleNamespace(
            arm_before_takeoff=True,
            allow_missing_arm_service=False,
            monitor_obstacle_in_flight=False,
        ),
    )


def test_arm_request_uses_service_future_when_wrapper_returns_none():
    future = object()
    crazyflie = SimpleNamespace(armService=_ArmService(future))
    # The upstream arm() wrapper does not return its call_async future.
    crazyflie.arm = lambda value: None

    returned = FlightController._arm_future(crazyflie, True)

    assert returned is future
    assert len(crazyflie.armService.requests) == 1
    assert crazyflie.armService.requests[0].arm is True


def test_controller_arm_and_disarm_wait_for_post_command_status():
    service = _ArmService(_ImmediateFuture())
    crazyflie = SimpleNamespace(armService=service)
    transitions = []
    monitor = SimpleNamespace(
        node=_Node(),
        status_stamps=lambda: {'cf1': 1.0},
        wait_for_armed_state=(
            lambda state, stamps, timeout_s: transitions.append(
                (state, stamps, timeout_s))),
    )
    controller = FlightController(
        {'cf1': crazyflie}, monitor, _config(require_status=True))

    controller.arm()
    controller.disarm()

    assert [request.arm for request in service.requests] == [True, False]
    assert transitions == [
        (True, {'cf1': 1.0}, 3.0),
        (False, {'cf1': 1.0}, 3.0),
    ]
    assert controller.armed_names == set()


@pytest.mark.parametrize(
    ('target_armed', 'initial_armed'),
    [(True, False), (False, True)],
)
def test_status_transition_tolerates_old_state_samples(
        target_armed, initial_armed):
    crazyflie = SimpleNamespace(status=_sample(0.0, armed=initial_armed))
    crazyflie.get_status = lambda: crazyflie.status
    sleeps = []

    def advance_status(now):
        sleeps.append(now)
        transitioned = len(sleeps) >= 3
        crazyflie.status = _sample(
            now,
            armed=target_armed if transitioned else initial_armed,
        )

    clock = _TimeHelper(advance_status)
    monitor = SafetyMonitor(
        _Node(), clock, {'cf1': crazyflie},
        _config(require_status=True, require_live_pose=False),
    )
    baseline = monitor.status_stamps()

    monitor.wait_for_armed_state(
        target_armed, baseline, timeout_s=0.5)

    assert len(sleeps) == 3


def test_wait_for_fresh_status_refreshes_all_vehicles_after_planning():
    crazyflies = {
        name: SimpleNamespace(status=_sample(0.0, armed=False))
        for name in ('cf1', 'cf2')
    }
    for crazyflie in crazyflies.values():
        crazyflie.get_status = (
            lambda vehicle=crazyflie: vehicle.status)
    updates = 0

    def publish_status(now):
        nonlocal updates
        updates += 1
        name = 'cf1' if updates == 1 else 'cf2'
        crazyflies[name].status = _sample(now, armed=False)

    clock = _TimeHelper(publish_status)
    clock.now = 3.019
    monitor = SafetyMonitor(
        _Node(), clock, crazyflies,
        _config(require_status=True, require_live_pose=False),
    )

    monitor.wait_for_fresh_status(
        timeout_s=0.50, newer_than={'cf1': 0.0, 'cf2': 0.0})

    assert updates == 2


def test_wait_for_fresh_status_times_out_without_a_new_sample():
    crazyflie = SimpleNamespace(status=_sample(0.0, armed=False))
    crazyflie.get_status = lambda: crazyflie.status
    clock = _TimeHelper()
    clock.now = 0.10
    monitor = SafetyMonitor(
        _Node(), clock, {'cf1': crazyflie},
        _config(require_status=True, require_live_pose=False),
    )

    with pytest.raises(RuntimeSafetyError, match='fresh status'):
        monitor.wait_for_fresh_status(
            timeout_s=0.15, newer_than={'cf1': 0.0})


def test_broadcast_requires_and_uses_exact_enabled_set():
    individual_takeoffs = []
    crazyflies = {
        name: SimpleNamespace(
            takeoff=lambda **kwargs: individual_takeoffs.append(kwargs))
        for name in ('cf1', 'cf2')
    }
    broadcast_takeoffs = []
    broadcast = SimpleNamespace(
        crazyfliesByName=dict(crazyflies),
        takeoff=lambda **kwargs: broadcast_takeoffs.append(kwargs),
    )
    monitor = SimpleNamespace(
        sleep=lambda duration, require_armed: None)
    controller = FlightController(
        crazyflies, monitor, _config(), broadcast_allcfs=broadcast)

    controller.takeoff()

    assert len(broadcast_takeoffs) == 1
    assert broadcast_takeoffs[0] == {
        'targetHeight': 0.5,
        'duration': 3.0,
    }
    assert individual_takeoffs == []


def test_broadcast_rejects_selected_subset_of_enabled_robots():
    selected = {'cf1': object()}
    broadcast = SimpleNamespace(
        crazyfliesByName={'cf1': object(), 'cf2': object()})

    with pytest.raises(RuntimeSafetyError, match='exactly match enabled'):
        FlightController(
            selected, SimpleNamespace(), _config(),
            broadcast_allcfs=broadcast,
        )


def test_segment_duration_limits_seventh_order_peak_speed():
    calls = []
    crazyflie = SimpleNamespace(
        goTo=lambda goal, yaw, duration, relative: calls.append(
            (np.asarray(goal), yaw, duration, relative)))
    monitor = SimpleNamespace(sleep=lambda duration, require_armed: None)
    config = SimpleNamespace(
        flight=SimpleNamespace(
            min_segment_duration_s=1.0,
            cruise_speed_mps=0.25,
            settle_time_s=0.0,
        ))
    controller = FlightController({'cf1': crazyflie}, monitor, config)

    duration = controller.go_to_targets(
        {'cf1': np.asarray([0.0, 0.0, 0.5])},
        {'cf1': np.asarray([1.0, 0.0, 0.5])},
    )

    assert duration == pytest.approx(8.8)
    assert calls[0][2] == pytest.approx(8.8)


def test_live_obstacle_emergency_distance_is_a_hard_gate():
    position = np.asarray([0.3, 0.0, 0.5])
    crazyflie = SimpleNamespace(
        poseStamped=_sample(0.0),
        get_position=lambda: position,
    )
    obstacle = SimpleNamespace(
        name='box',
        vertical_intersects=lambda z, margin: True,
        signed_distance_xy=lambda point: 0.09,
    )
    monitor = SafetyMonitor(
        _Node(), _TimeHelper(), {'cf1': crazyflie},
        _config(require_status=False, require_live_pose=True),
        obstacles=(obstacle,),
    )

    with pytest.raises(RuntimeSafetyError, match='too close to box'):
        monitor.check_live_poses()


def test_live_obstacle_distance_outside_emergency_margin_is_allowed():
    position = np.asarray([0.3, 0.0, 0.5])
    crazyflie = SimpleNamespace(
        poseStamped=_sample(0.0),
        get_position=lambda: position,
    )
    obstacle = SimpleNamespace(
        name='box',
        vertical_intersects=lambda z, margin: True,
        signed_distance_xy=lambda point: 0.101,
    )
    monitor = SafetyMonitor(
        _Node(), _TimeHelper(), {'cf1': crazyflie},
        _config(require_status=False, require_live_pose=True),
        obstacles=(obstacle,),
    )

    monitor.check_live_poses()


def test_wait_for_fresh_live_poses_refreshes_all_vehicles_after_blocking():
    crazyflies = {
        name: SimpleNamespace(
            poseStamped=_sample(0.0),
            get_position=(
                lambda point=np.asarray([index * 0.5, 0.0, 0.5]): point),
        )
        for index, name in enumerate(('cf1', 'cf2'))
    }
    updates = 0

    def publish_frames(now):
        nonlocal updates
        updates += 1
        name = 'cf1' if updates == 1 else 'cf2'
        crazyflies[name].poseStamped = _sample(now)

    clock = _TimeHelper(publish_frames)
    clock.now = 0.60
    monitor = SafetyMonitor(
        _Node(), clock, crazyflies,
        _config(require_status=False, require_live_pose=True),
    )

    baseline = {name: 0.0 for name in crazyflies}
    monitor.wait_for_fresh_live_poses(
        timeout_s=0.50, newer_than=baseline)

    assert updates == 2


def test_wait_for_fresh_live_poses_keeps_age_gate_and_times_out():
    crazyflie = SimpleNamespace(
        poseStamped=_sample(0.0),
        get_position=lambda: np.asarray([0.0, 0.0, 0.5]),
    )
    clock = _TimeHelper()
    clock.now = 0.10
    monitor = SafetyMonitor(
        _Node(), clock, {'cf1': crazyflie},
        _config(require_status=False, require_live_pose=True),
    )

    with pytest.raises(RuntimeSafetyError, match='max age is 0.250s'):
        monitor.wait_for_fresh_live_poses(
            timeout_s=0.15, newer_than={'cf1': 0.0})


def test_trajectory_sample_hook_observes_only_new_safe_pose_frames():
    position = np.asarray([0.3, 0.1, 0.5])
    crazyflie = SimpleNamespace(
        poseStamped=_sample(0.0),
        get_position=lambda: position,
    )
    observed = []

    def observe(stamp, positions):
        observed.append((stamp, positions))

    clock = _TimeHelper()
    monitor = SafetyMonitor(
        _Node(), clock, {'cf1': crazyflie},
        _config(require_status=False, require_live_pose=True),
        trajectory_sample_hook=observe,
    )

    monitor.check_live_poses()
    monitor.check_live_poses()  # The same mocap frame is not duplicated.
    clock.now = 0.1
    position[:] = [0.4, 0.2, 0.5]
    crazyflie.poseStamped = _sample(0.1)
    monitor.check_live_poses()

    assert len(observed) == 2
    assert observed[0][0] == pytest.approx(0.0)
    assert observed[1][0] == pytest.approx(0.1)
    assert np.allclose(observed[0][1]['cf1'], [0.3, 0.1, 0.5])
    assert np.allclose(observed[1][1]['cf1'], [0.4, 0.2, 0.5])
    assert not observed[0][1]['cf1'].flags.writeable
    with pytest.raises(TypeError):
        observed[0][1]['extra'] = np.zeros(3)


def test_trajectory_sample_hook_failure_is_warned_once_and_disabled():
    position = np.asarray([0.3, 0.1, 0.5])
    crazyflie = SimpleNamespace(
        poseStamped=_sample(0.0),
        get_position=lambda: position,
    )
    calls = []

    def broken_observer(stamp, positions):
        calls.append((stamp, positions))
        raise RuntimeError('RViz publisher unavailable')

    node = _Node()
    clock = _TimeHelper()
    monitor = SafetyMonitor(
        node, clock, {'cf1': crazyflie},
        _config(require_status=False, require_live_pose=True),
        trajectory_sample_hook=broken_observer,
    )

    monitor.check_live_poses()
    clock.now = 0.1
    crazyflie.poseStamped = _sample(0.1)
    monitor.check_live_poses()

    assert len(calls) == 1
    assert len(node.logger.warnings) == 1
    assert 'observer failed and was disabled' in node.logger.warnings[0]


def test_touchdown_requires_three_distinct_low_pose_frames():
    position = np.asarray([0.0, 0.0, 0.20])
    crazyflie = SimpleNamespace(
        poseStamped=_sample(0.0),
        get_position=lambda: position,
    )
    frame_count = 0

    def publish_low_frame(now):
        nonlocal frame_count
        frame_count += 1
        crazyflie.poseStamped = _sample(now)
        position[2] = 0.12

    monitor = SafetyMonitor(
        _Node(), _TimeHelper(publish_low_frame), {'cf1': crazyflie},
        _config(require_status=False, require_live_pose=True),
    )

    monitor.confirm_touchdown(timeout_s=0.5)

    assert frame_count == 3


def test_touchdown_does_not_count_one_pose_frame_three_times():
    position = np.asarray([0.0, 0.0, 0.12])
    crazyflie = SimpleNamespace(
        poseStamped=_sample(0.0),
        get_position=lambda: position,
    )
    monitor = SafetyMonitor(
        _Node(), _TimeHelper(), {'cf1': crazyflie},
        _config(require_status=False, require_live_pose=True),
    )

    with pytest.raises(RuntimeSafetyError, match='touchdown not confirmed'):
        monitor.confirm_touchdown(timeout_s=0.20)


def test_recovery_orders_land_touchdown_disarm_and_fresh_unarmed_status():
    events = []
    state = {
        'disarm_requested': False,
        'unarmed_published': False,
    }
    position = np.asarray([0.03, 0.0, 0.40])

    class RecordingArmService(_ArmService):
        def call_async(self, request):
            events.append('disarm')
            state['disarm_requested'] = True
            return super().call_async(request)

    service = RecordingArmService(_ImmediateFuture())
    crazyflie = SimpleNamespace(
        poseStamped=_sample(0.0),
        status=_sample(0.0, armed=True),
        armService=service,
    )
    crazyflie.get_position = lambda: position
    crazyflie.get_status = lambda: crazyflie.status

    def land(**kwargs):
        assert kwargs == {'targetHeight': 0.04, 'duration': 3.0}
        events.append('land')

    crazyflie.land = land

    def publish_recovery_frames(now):
        if not state['disarm_requested']:
            crazyflie.poseStamped = _sample(now)
            position[2] = 0.12
            if now > 3.5:
                events.append('touchdown_frame')
            return
        if not state['unarmed_published']:
            crazyflie.status = _sample(now, armed=False)
            state['unarmed_published'] = True
            events.append('fresh_unarmed')

    clock = _TimeHelper(publish_recovery_frames)
    obstacle = SimpleNamespace(
        name='obstacle3',
        vertical_intersects=lambda z, margin: True,
        signed_distance_xy=lambda point: 0.092,
    )
    monitor = SafetyMonitor(
        _Node(), clock, {'cf1': crazyflie},
        _config(require_status=True, require_live_pose=True),
        obstacles=(obstacle,),
    )
    controller = FlightController(
        {'cf1': crazyflie}, monitor,
        _config(require_status=True, require_live_pose=True),
    )
    controller.airborne = True
    controller.armed_names.add('cf1')

    controller.recover()

    assert events == [
        'land',
        'touchdown_frame',
        'touchdown_frame',
        'touchdown_frame',
        'disarm',
        'fresh_unarmed',
    ]
    assert controller.airborne is False
    assert controller.armed_names == set()
    assert [request.arm for request in service.requests] == [False]


def test_recovery_touchdown_timeout_fails_closed_before_disarm():
    service = _ArmService(_ImmediateFuture())
    position = np.asarray([0.03, 0.0, 0.40])
    crazyflie = SimpleNamespace(
        poseStamped=_sample(0.0),
        status=_sample(0.0, armed=True),
        get_position=lambda: position,
        get_status=lambda: crazyflie.status,
        land=lambda **kwargs: None,
        armService=service,
    )
    monitor = SafetyMonitor(
        _Node(), _TimeHelper(), {'cf1': crazyflie},
        _config(require_status=True, require_live_pose=True),
    )
    controller = FlightController(
        {'cf1': crazyflie}, monitor,
        _config(require_status=True, require_live_pose=True),
    )
    controller.airborne = True
    controller.armed_names.add('cf1')

    with pytest.raises(RuntimeSafetyError, match='recovery touchdown'):
        controller.recover()

    assert service.requests == []
    assert controller.airborne is True
    assert controller.armed_names == {'cf1'}


def test_recovery_disarm_requires_fresh_unarmed_status():
    service = _ArmService(_ImmediateFuture())
    crazyflie = SimpleNamespace(
        status=_sample(0.0, armed=True),
        get_status=lambda: crazyflie.status,
        armService=service,
    )

    def keep_reporting_armed(now):
        crazyflie.status = _sample(now, armed=True)

    monitor = SafetyMonitor(
        _Node(), _TimeHelper(keep_reporting_armed), {'cf1': crazyflie},
        _config(require_status=True, require_live_pose=False),
    )
    controller = FlightController(
        {'cf1': crazyflie}, monitor,
        _config(require_status=True, require_live_pose=False),
    )
    controller.armed_names.add('cf1')

    with pytest.raises(
            RuntimeSafetyError, match='recovery Status=disarmed'):
        controller.recover()

    assert [request.arm for request in service.requests] == [False]
    assert controller.armed_names == {'cf1'}


def test_single_fly_confirmation_keeps_spinning(monkeypatch):
    spin_observed = threading.Event()
    prompts = []

    def fake_input(prompt):
        prompts.append(prompt)
        assert spin_observed.wait(timeout=1.0)
        return 'FLY'

    class TimeHelper:
        def sleep(self, duration):
            assert duration == pytest.approx(0.05)
            spin_observed.set()

    monkeypatch.setattr('builtins.input', fake_input)
    config = SimpleNamespace(
        operation=SimpleNamespace(require_confirmation=True))

    assert _confirm(config, 'avoid', 'multi', TimeHelper())
    assert len(prompts) == 1
    assert '一键执行' in prompts[0]
