"""Crazyswarm selection, health checks, and fail-safe mission execution."""

from itertools import combinations
import time
from types import MappingProxyType
from typing import Callable, Dict, Mapping, Optional, Sequence

from crazyflie_interfaces.msg import Status
from crazyflie_interfaces.srv import Arm
import numpy as np
import rclpy


class RuntimeSafetyError(RuntimeError):
    """Raised when a live precondition or health check fails."""


TrajectorySampleHook = Callable[
    [float, Mapping[str, np.ndarray]], None
]

MAX_LIVE_POSE_AGE_S = 0.25


def select_crazyflies(allcfs, requested_names: Sequence[str], mode: str):
    """Select only the intended vehicles; never broadcast flight commands."""
    available = allcfs.crazyfliesByName
    if requested_names:
        missing = set(requested_names).difference(available)
        if missing:
            raise RuntimeSafetyError(
                f'configured robots are not enabled: {sorted(missing)}; '
                f'available={sorted(available)}')
        names = list(requested_names)
    else:
        names = sorted(available)
        if mode == 'single':
            if not names:
                raise RuntimeSafetyError('no enabled Crazyflie was discovered')
            names = names[:1]
    if mode == 'single' and len(names) != 1:
        raise RuntimeSafetyError(
            f'single entry point requires exactly one robot, got {names}')
    if mode == 'multi' and len(names) < 2:
        raise RuntimeSafetyError(
            f'multi entry point requires at least two robots, got {names}')
    return {name: available[name] for name in names}


def verify_uris(
        crazyflies: Mapping[str, object],
        expected_uris: Mapping[str, str]):
    """Reject a stale name-to-radio mapping before any Arm request."""
    if not expected_uris:
        return
    missing = set(crazyflies).difference(expected_uris)
    if missing:
        raise RuntimeSafetyError(
            f'expected_uris is missing selected robots: {sorted(missing)}')
    for name, cf in crazyflies.items():
        if cf.uri != expected_uris[name]:
            raise RuntimeSafetyError(
                f'{name} URI mismatch: expected {expected_uris[name]}, '
                f'discovered {cf.uri}')


def measured_start_positions(crazyflies, time_helper, wait_s: float,
                             require_live_pose: bool) -> Dict[str, np.ndarray]:
    """Use live server poses on hardware, with explicit sim-only fallback."""
    time_helper.sleep(wait_s)
    result = {}
    missing = []
    for name, cf in crazyflies.items():
        if cf.poseStamped:
            result[name] = np.asarray(cf.get_position(), dtype=float)
        else:
            missing.append(name)
            result[name] = np.asarray(cf.initialPosition, dtype=float)
    if missing and require_live_pose:
        raise RuntimeSafetyError(
            'no live /<name>/pose received for: '
            f'{missing}; initial_position is not accepted on hardware')
    if any(not np.all(np.isfinite(position)) for position in result.values()):
        raise RuntimeSafetyError(
            'a Crazyflie start pose contains NaN or infinity')
    return result


def wait_for_future(node, future, timeout_s: float, description: str):
    """Spin a ROS service future with a wall-clock timeout."""
    if future is None:
        raise RuntimeSafetyError(
            f'{description} did not return a ROS service future')
    deadline = time.monotonic() + timeout_s
    while rclpy.ok() and not future.done() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
    if not future.done():
        raise RuntimeSafetyError(f'timed out waiting for {description}')
    exception = future.exception()
    if exception is not None:
        raise RuntimeSafetyError(f'{description} failed: {exception}')
    return future.result()


def _response_flag(response, name: str):
    return getattr(response, name, None)


def _sample_time(sample) -> float:
    """Return a floating-point timestamp from a Crazyswarm sample dict."""
    return sample['timestamp_sec'] + sample['timestamp_nsec'] * 1e-9


class SafetyMonitor:
    """
    Run live checks while asynchronous high-level commands execute.

    ``trajectory_sample_hook`` is an optional, non-blocking observer for
    visualization or recording.  It receives the local check time and an
    immutable mapping of vehicle names to copied XYZ arrays, once per new
    collective pose frame.  Observer failures are warned once and disable the
    observer; they never suppress a safety check or abort a flight.
    """

    def __init__(self, node, time_helper, crazyflies, config,
                 obstacle_tracker=None, obstacles=(),
                 trajectory_sample_hook: Optional[
                     TrajectorySampleHook] = None):
        if trajectory_sample_hook is not None and not callable(
                trajectory_sample_hook):
            raise TypeError('trajectory_sample_hook must be callable or None')
        self.node = node
        self.time_helper = time_helper
        self.crazyflies = crazyflies
        self.config = config
        self.obstacle_tracker = obstacle_tracker
        self.obstacles = tuple(obstacles)
        self._trajectory_sample_hook = trajectory_sample_hook
        self._last_observed_pose_stamps = {}
        self._low_power_warned = set()

    def _notify_trajectory_sample(self, now, positions, pose_stamps):
        """Notify a best-effort observer after all pose safety gates pass."""
        hook = self._trajectory_sample_hook
        if hook is None or not pose_stamps:
            return
        if not all(
                stamp > self._last_observed_pose_stamps.get(
                    name, float('-inf'))
                for name, stamp in pose_stamps.items()):
            return
        self._last_observed_pose_stamps = dict(pose_stamps)
        snapshot = {}
        for name, point in positions.items():
            copied = np.asarray(point, dtype=float).copy()
            copied.flags.writeable = False
            snapshot[name] = copied
        try:
            hook(float(now), MappingProxyType(snapshot))
        except Exception as exc:  # visualization must not affect flight safety
            self._trajectory_sample_hook = None
            try:
                self.node.get_logger().warning(
                    'trajectory sample observer failed and was disabled: '
                    f'{exc}')
            except Exception:
                pass

    def check_status(self, require_armed=None):
        if not self.config.safety.require_status:
            return
        now = self.time_helper.time()
        for name, cf in self.crazyflies.items():
            status = cf.get_status()
            if not status:
                raise RuntimeSafetyError(f'{name} has no /status sample')
            stamp = _sample_time(status)
            age = now - stamp
            if age < -0.1 or age > self.config.safety.max_status_age_s:
                raise RuntimeSafetyError(
                    f'{name} /status age is {age:.3f} s')
            supervisor = status['supervisor']
            if supervisor & Status.SUPERVISOR_INFO_IS_LOCKED:
                raise RuntimeSafetyError(f'{name} supervisor is locked')
            if supervisor & Status.SUPERVISOR_INFO_IS_TUMBLED:
                raise RuntimeSafetyError(f'{name} is reported tumbled')
            if status['pm_state'] == Status.PM_STATE_LOW_POWER and \
                    name not in self._low_power_warned:
                self.node.get_logger().warning(
                    f'{name} reports LOW_POWER; continuing per the existing '
                    'NOKOV flight policy, but the operator should land soon')
                self._low_power_warned.add(name)
            armed = bool(supervisor & Status.SUPERVISOR_INFO_IS_ARMED)
            if require_armed is True and not armed:
                raise RuntimeSafetyError(f'{name} is not armed')
            if require_armed is False:
                if armed:
                    raise RuntimeSafetyError(f'{name} is unexpectedly armed')
                if not supervisor & Status.SUPERVISOR_INFO_CAN_BE_ARMED:
                    raise RuntimeSafetyError(
                        f'{name} cannot currently be armed')

    def status_stamps(self):
        """Snapshot Status timestamps for transition-freshness checks."""
        if not self.config.safety.require_status:
            return {}
        stamps = {}
        for name, cf in self.crazyflies.items():
            status = cf.get_status()
            if not status:
                raise RuntimeSafetyError(f'{name} has no /status sample')
            stamps[name] = _sample_time(status)
        return stamps

    def pose_stamps(self):
        """Snapshot selected-vehicle pose timestamps for refresh barriers."""
        if not self.config.safety.require_live_pose:
            return {}
        stamps = {}
        for name, cf in self.crazyflies.items():
            pose = cf.poseStamped
            if not pose:
                raise RuntimeSafetyError(f'{name} has no live pose sample')
            stamps[name] = _sample_time(pose)
        return stamps

    def wait_for_fresh_status(
            self, timeout_s: float, newer_than=None):
        """Spin until every selected vehicle has a fresh Status sample."""
        if not self.config.safety.require_status:
            return
        try:
            timeout = float(timeout_s)
        except (TypeError, ValueError) as error:
            raise RuntimeSafetyError(
                'fresh-status timeout must be a finite positive number') \
                from error
        if not np.isfinite(timeout) or timeout <= 0.0:
            raise RuntimeSafetyError(
                'fresh-status timeout must be a finite positive number')
        baseline = dict(newer_than or {})

        deadline = self.time_helper.time() + timeout
        wall_deadline = time.monotonic() + timeout
        latest_ages = {}
        while (
                self.time_helper.time() < deadline
                and time.monotonic() < wall_deadline):
            now = self.time_helper.time()
            all_fresh = True
            latest_ages = {}
            for name, cf in self.crazyflies.items():
                status = cf.get_status()
                if not status:
                    latest_ages[name] = None
                    all_fresh = False
                    continue
                stamp = _sample_time(status)
                age = now - stamp
                latest_ages[name] = age
                if age < -0.1:
                    raise RuntimeSafetyError(
                        f'{name} /status timestamp is {abs(age):.3f} s '
                        'in the future')
                if age > self.config.safety.max_status_age_s:
                    all_fresh = False
                if stamp <= baseline.get(name, float('-inf')):
                    all_fresh = False
            if all_fresh:
                self.check_status(require_armed=None)
                return
            remaining = min(
                deadline - self.time_helper.time(),
                wall_deadline - time.monotonic(),
            )
            self.time_helper.sleep(min(0.05, max(remaining, 0.0)))

        formatted = ', '.join(
            f'{name}=missing' if age is None else f'{name}={age:.3f}s'
            for name, age in latest_ages.items()
        )
        raise RuntimeSafetyError(
            f'timed out waiting for fresh status ({formatted}); max age is '
            f'{self.config.safety.max_status_age_s:.3f}s')

    def _wait_for_armed_state(
            self, armed: bool, newer_than, timeout_s: float,
            recovery: bool):
        """Wait for a new collective Status frame in the requested state."""
        if not self.config.safety.require_status:
            return
        deadline = self.time_helper.time() + timeout_s
        wall_deadline = time.monotonic() + timeout_s
        states = {}
        while (
                self.time_helper.time() < deadline
                and time.monotonic() < wall_deadline):
            remaining = min(
                deadline - self.time_helper.time(),
                wall_deadline - time.monotonic(),
            )
            self.time_helper.sleep(min(0.05, max(remaining, 0.0)))
            if recovery:
                # A recovery may have been caused by obstacle proximity.  Keep
                # validating fresh Status data without re-running that known
                # pose failure while waiting for Disarm acknowledgement.
                self.check_status(require_armed=None)
            else:
                self.check(require_armed=None)
            transitioned = True
            states = {}
            for name, cf in self.crazyflies.items():
                status = cf.get_status()
                stamp = _sample_time(status)
                current = bool(
                    status['supervisor'] &
                    Status.SUPERVISOR_INFO_IS_ARMED)
                states[name] = current
                if stamp <= newer_than.get(name, float('-inf')) or \
                        current != bool(armed):
                    transitioned = False
            if transitioned:
                return
        target = 'armed' if armed else 'disarmed'
        phase = 'recovery ' if recovery else ''
        raise RuntimeSafetyError(
            f'timed out waiting for post-command {phase}Status={target}; '
            f'current armed states={states}')

    def wait_for_armed_state(self, armed: bool, newer_than, timeout_s: float):
        """
        Wait for a post-command Status frame with the requested Arm state.

        Status is asynchronous with respect to the Arm service.  During the
        transition, stale-but-fresh samples in the old state are not failures;
        all other live safety gates remain active.  Success requires every
        vehicle to publish a sample newer than its pre-command sample.
        """
        self._wait_for_armed_state(
            armed, newer_than, timeout_s, recovery=False)

    def wait_for_recovery_disarmed_state(
            self, newer_than, timeout_s: float):
        """Wait for fresh Disarmed Status without repeating a pose fault."""
        self._wait_for_armed_state(
            False, newer_than, timeout_s, recovery=True)

    def check_live_poses(self):
        if not self.config.safety.require_live_pose:
            return
        now = self.time_helper.time()
        positions = {}
        pose_stamps = {}
        for name, cf in self.crazyflies.items():
            pose = cf.poseStamped
            if not pose:
                raise RuntimeSafetyError(f'{name} live pose disappeared')
            stamp = _sample_time(pose)
            pose_stamps[name] = stamp
            age = now - stamp
            if age < -0.1 or age > MAX_LIVE_POSE_AGE_S:
                raise RuntimeSafetyError(
                    f'{name} pose age is {age:.3f} s')
            point = np.asarray(cf.get_position(), dtype=float)
            if point.shape != (3,) or not np.all(np.isfinite(point)):
                raise RuntimeSafetyError(
                    f'{name} live pose is not a finite XYZ vector')
            if np.any(point < self.config.safety.workspace_min_xyz) or \
                    np.any(point > self.config.safety.workspace_max_xyz):
                raise RuntimeSafetyError(
                    f'{name} left workspace at {point.tolist()}')
            emergency_margin = (
                self.config.safety.vehicle_radius_m +
                self.config.safety.emergency_obstacle_clearance_m
            )
            for obstacle in self.obstacles:
                if not obstacle.vertical_intersects(
                        point[2], self.config.safety.vehicle_radius_m):
                    continue
                distance = float(obstacle.signed_distance_xy(point[:2]))
                if not np.isfinite(distance):
                    raise RuntimeSafetyError(
                        f'{obstacle.name} returned a non-finite live distance')
                if distance <= emergency_margin:
                    raise RuntimeSafetyError(
                        f'{name} live pose is too close to {obstacle.name}: '
                        f'{distance:.3f} m <= emergency center clearance '
                        f'{emergency_margin:.3f} m')
            positions[name] = point
        for first, second in combinations(positions, 2):
            distance = float(np.linalg.norm(
                positions[first][:2] - positions[second][:2]))
            # A small measurement tolerance prevents a harmless millimetre of
            # mocap noise from triggering recovery at the configured limit.
            if distance < self.config.safety.min_pair_distance_m - 0.01:
                raise RuntimeSafetyError(
                    f'{first}/{second} live separation is {distance:.3f} m')
        self._notify_trajectory_sample(now, positions, pose_stamps)

    def wait_for_fresh_live_poses(
            self, timeout_s: float, newer_than=None):
        """Spin until every selected vehicle has a fresh pose, then check it.

        Planning plots are deliberately written before Arm and may briefly
        block the ROS executor.  This method waits for callbacks to catch up
        without weakening the normal 0.25-second pose-age gate.  Once all
        stamps are fresh (and, when ``newer_than`` is supplied, every stamp
        has advanced), :meth:`check_live_poses` still applies the complete
        workspace, obstacle-distance, and pair-separation checks.
        """
        if not self.config.safety.require_live_pose:
            return
        try:
            timeout = float(timeout_s)
        except (TypeError, ValueError) as error:
            raise RuntimeSafetyError(
                'fresh-pose timeout must be a finite positive number') \
                from error
        if not np.isfinite(timeout) or timeout <= 0.0:
            raise RuntimeSafetyError(
                'fresh-pose timeout must be a finite positive number')
        baseline = dict(newer_than or {})

        deadline = self.time_helper.time() + timeout
        wall_deadline = time.monotonic() + timeout
        latest_ages = {}
        while (
                self.time_helper.time() < deadline
                and time.monotonic() < wall_deadline):
            now = self.time_helper.time()
            all_fresh = True
            latest_ages = {}
            for name, cf in self.crazyflies.items():
                pose = cf.poseStamped
                if not pose:
                    latest_ages[name] = None
                    all_fresh = False
                    continue
                stamp = _sample_time(pose)
                age = now - stamp
                latest_ages[name] = age
                if age < -0.1:
                    raise RuntimeSafetyError(
                        f'{name} pose timestamp is {abs(age):.3f} s '
                        'in the future')
                if age > MAX_LIVE_POSE_AGE_S:
                    all_fresh = False
                if stamp <= baseline.get(name, float('-inf')):
                    all_fresh = False
            if all_fresh:
                self.check_live_poses()
                return
            remaining = min(
                deadline - self.time_helper.time(),
                wall_deadline - time.monotonic(),
            )
            self.time_helper.sleep(min(0.05, max(remaining, 0.0)))

        formatted = ', '.join(
            f'{name}=missing' if age is None else f'{name}={age:.3f}s'
            for name, age in latest_ages.items()
        )
        raise RuntimeSafetyError(
            f'timed out waiting for fresh live poses ({formatted}); '
            f'max age is {MAX_LIVE_POSE_AGE_S:.3f}s')

    def confirm_touchdown(self, timeout_s: float = 1.0):
        """Require three distinct low-height mocap frames before Disarm."""
        if not self.config.safety.require_live_pose:
            return
        self.check(require_armed=None)
        deadline = self.time_helper.time() + timeout_s
        consecutive = 0
        last_frame = {
            name: _sample_time(cf.poseStamped)
            for name, cf in self.crazyflies.items()
        }
        limit = (
            self.config.flight.land_height_m +
            self.config.safety.touchdown_tolerance_m
        )
        while self.time_helper.time() < deadline:
            self.time_helper.sleep(0.05)
            self.check(require_armed=None)
            frame = {
                name: _sample_time(cf.poseStamped)
                for name, cf in self.crazyflies.items()
            }
            # A polling loop can observe the same mocap message repeatedly.
            # Count only a collective frame in which every vehicle advanced.
            if not all(frame[name] > last_frame[name] for name in frame):
                continue
            last_frame = frame
            heights = [
                float(cf.get_position()[2])
                for cf in self.crazyflies.values()
            ]
            if all(height <= limit for height in heights):
                consecutive += 1
                if consecutive >= 3:
                    return
            else:
                consecutive = 0
        raise RuntimeSafetyError(
            f'touchdown not confirmed below {limit:.3f} m before Disarm')

    def confirm_recovery_touchdown(self, timeout_s: float = 1.0):
        """Confirm touchdown from fresh poses without repeating a pose fault.

        Recovery is commonly entered because the complete live-pose gate found
        an obstacle or formation violation.  Re-running that gate would abort
        the landing wait at the same condition.  This deliberately narrower
        check still fails closed on missing, stale, future-dated, malformed, or
        non-finite poses and requires three distinct collective low frames.
        """
        if not self.config.safety.require_live_pose:
            return
        try:
            timeout = float(timeout_s)
        except (TypeError, ValueError) as error:
            raise RuntimeSafetyError(
                'recovery touchdown timeout must be a finite positive number'
            ) from error
        if not np.isfinite(timeout) or timeout <= 0.0:
            raise RuntimeSafetyError(
                'recovery touchdown timeout must be a finite positive number')

        last_frame = {}
        for name, cf in self.crazyflies.items():
            pose = cf.poseStamped
            if pose:
                stamp = _sample_time(pose)
                if np.isfinite(stamp):
                    last_frame[name] = stamp
        deadline = self.time_helper.time() + timeout
        wall_deadline = time.monotonic() + timeout
        limit = (
            self.config.flight.land_height_m +
            self.config.safety.touchdown_tolerance_m
        )
        consecutive = 0
        latest = {}
        while (
                self.time_helper.time() < deadline
                and time.monotonic() < wall_deadline):
            remaining = min(
                deadline - self.time_helper.time(),
                wall_deadline - time.monotonic(),
            )
            self.time_helper.sleep(min(0.05, max(remaining, 0.0)))
            now = self.time_helper.time()
            frame = {}
            heights = {}
            all_fresh = True
            for name, cf in self.crazyflies.items():
                pose = cf.poseStamped
                if not pose:
                    latest[name] = 'missing'
                    all_fresh = False
                    continue
                stamp = _sample_time(pose)
                if not np.isfinite(stamp):
                    raise RuntimeSafetyError(
                        f'{name} recovery pose timestamp is not finite')
                age = now - stamp
                if age < -0.1:
                    raise RuntimeSafetyError(
                        f'{name} recovery pose timestamp is '
                        f'{abs(age):.3f} s in the future')
                if age > MAX_LIVE_POSE_AGE_S:
                    latest[name] = f'stale({age:.3f}s)'
                    all_fresh = False
                    continue
                point = np.asarray(cf.get_position(), dtype=float)
                if point.shape != (3,) or not np.all(np.isfinite(point)):
                    raise RuntimeSafetyError(
                        f'{name} recovery pose is not a finite XYZ vector')
                frame[name] = stamp
                heights[name] = float(point[2])
                latest[name] = f'z={point[2]:.3f}m, age={age:.3f}s'
                if stamp <= last_frame.get(name, float('-inf')):
                    all_fresh = False
            if not all_fresh:
                continue
            last_frame = frame
            if all(height <= limit for height in heights.values()):
                consecutive += 1
                if consecutive >= 3:
                    return
            else:
                consecutive = 0

        detail = ', '.join(
            f'{name}={latest.get(name, "missing")}'
            for name in self.crazyflies
        )
        raise RuntimeSafetyError(
            'recovery touchdown not confirmed from three fresh collective '
            f'pose frames below {limit:.3f} m ({detail})')

    def check(self, require_armed=None):
        self.check_status(require_armed=require_armed)
        self.check_live_poses()
        if self.obstacle_tracker is not None and \
                self.config.operation.monitor_obstacle_in_flight:
            self.obstacle_tracker.assert_healthy()

    def sleep(self, duration_s: float, require_armed=None):
        end = self.time_helper.time() + duration_s
        while self.time_helper.time() < end:
            remaining = end - self.time_helper.time()
            self.time_helper.sleep(min(0.05, remaining))
            self.check(require_armed=require_armed)


class FlightController:
    """Execute checked per-vehicle commands and exact-set broadcasts."""

    def __init__(self, crazyflies, monitor: SafetyMonitor, config,
                 broadcast_allcfs=None):
        self.crazyflies = crazyflies
        self.monitor = monitor
        self.config = config
        self.broadcast_allcfs = broadcast_allcfs
        if broadcast_allcfs is not None:
            enabled = getattr(broadcast_allcfs, 'crazyfliesByName', None)
            if enabled is None:
                raise RuntimeSafetyError(
                    'broadcast interface has no crazyfliesByName inventory')
            selected_names = set(crazyflies)
            enabled_names = set(enabled)
            if selected_names != enabled_names:
                raise RuntimeSafetyError(
                    'broadcast commands require selected robots to exactly '
                    'match enabled robots; '
                    f'selected={sorted(selected_names)}, '
                    f'enabled={sorted(enabled_names)}')
        self.armed_names = set()
        self.airborne = False

    @staticmethod
    def _arm_future(cf, arm_value):
        """Call the service directly; upstream ``cf.arm`` returns None."""
        request = Arm.Request()
        request.arm = bool(arm_value)
        return cf.armService.call_async(request)

    def _wait_for_arm_service(self, name, cf, allow_missing=False):
        ready = cf.armService.service_is_ready()
        if not ready:
            ready = cf.armService.wait_for_service(timeout_sec=2.0)
        if ready:
            return True
        if allow_missing:
            self.monitor.node.get_logger().warning(
                f'{name} Arm service is absent; skipping as configured')
            return False
        raise RuntimeSafetyError(f'{name} Arm service is not ready')

    def arm(self):
        if not self.config.operation.arm_before_takeoff:
            return
        futures = {}
        for name, cf in self.crazyflies.items():
            if not self._wait_for_arm_service(
                    name, cf,
                    self.config.operation.allow_missing_arm_service):
                continue
            futures[name] = self._arm_future(cf, True)
            # A request may reach firmware even if its ROS future later errors.
            # Include it in best-effort recovery as soon as it is dispatched.
            self.armed_names.add(name)
        for name, future in futures.items():
            response = wait_for_future(
                self.monitor.node, future, 3.0, f'{name} Arm')
            accepted = _response_flag(response, 'accepted')
            firmware_response = _response_flag(
                response, 'firmware_response_received')
            if accepted is False or firmware_response is False:
                raise RuntimeSafetyError(
                    f'{name} Arm was not confirmed: '
                    f'{getattr(response, "message", response)}')
        if futures:
            # The empty Arm service response confirms only that the server
            # handled the request.  Require a newer firmware Status frame.
            status_baseline = self.monitor.status_stamps()
            self.monitor.wait_for_armed_state(
                True, status_baseline, timeout_s=3.0)

    def takeoff(self):
        if self.broadcast_allcfs is not None:
            self.broadcast_allcfs.takeoff(
                targetHeight=self.config.flight.height_m,
                duration=self.config.flight.takeoff_duration_s,
            )
        else:
            for cf in self.crazyflies.values():
                cf.takeoff(
                    targetHeight=self.config.flight.height_m,
                    duration=self.config.flight.takeoff_duration_s,
                )
        self.airborne = True
        self.monitor.sleep(
            self.config.flight.takeoff_duration_s +
            self.config.flight.settle_time_s,
            require_armed=True if self.armed_names else None,
        )

    def go_to_targets(self, start_targets, end_targets) -> float:
        distances = [
            float(np.linalg.norm(end_targets[name] - start_targets[name]))
            for name in self.crazyflies
        ]
        duration = max(
            self.config.flight.min_segment_duration_s,
            2.2 * max(distances, default=0.0) /
            self.config.flight.cruise_speed_mps,
        )
        for name, cf in self.crazyflies.items():
            cf.goTo(end_targets[name], 0.0, duration, relative=False)
        self.monitor.sleep(
            duration + self.config.flight.settle_time_s,
            require_armed=True if self.armed_names else None,
        )
        return duration

    def land(self):
        if not self.airborne:
            return
        if self.broadcast_allcfs is not None:
            self.broadcast_allcfs.land(
                targetHeight=self.config.flight.land_height_m,
                duration=self.config.flight.land_duration_s,
            )
        else:
            for cf in self.crazyflies.values():
                cf.land(
                    targetHeight=self.config.flight.land_height_m,
                    duration=self.config.flight.land_duration_s,
                )
        self.monitor.sleep(
            self.config.flight.land_duration_s +
            self.config.flight.settle_time_s,
            require_armed=True if self.armed_names else None,
        )
        self.monitor.confirm_touchdown()
        self.airborne = False

    def _confirmed_disarm(self, recovery: bool):
        if not self.armed_names:
            return
        futures = {}
        for name in tuple(self.armed_names):
            cf = self.crazyflies[name]
            self._wait_for_arm_service(name, cf)
            futures[name] = self._arm_future(cf, False)
        for name, future in futures.items():
            phase = 'recovery Disarm' if recovery else 'Disarm'
            response = wait_for_future(
                self.monitor.node, future, 3.0, f'{name} {phase}')
            accepted = _response_flag(response, 'accepted')
            firmware_response = _response_flag(
                response, 'firmware_response_received')
            stop_acked = _response_flag(response, 'stop_link_acked')
            if (
                    accepted is False
                    or firmware_response is False
                    or stop_acked is False):
                raise RuntimeSafetyError(
                    f'{name} Disarm was not fully confirmed: '
                    f'{getattr(response, "message", response)}')
        status_baseline = self.monitor.status_stamps()
        if recovery:
            self.monitor.wait_for_recovery_disarmed_state(
                status_baseline, timeout_s=3.0)
        else:
            self.monitor.wait_for_armed_state(
                False, status_baseline, timeout_s=3.0)
        self.armed_names.clear()

    def disarm(self):
        """Strictly confirm the normal mission Disarm transition."""
        self._confirmed_disarm(recovery=False)

    def recover(self):
        """Land, confirm touchdown, then strictly confirm every Disarm."""
        if self.airborne:
            for cf in self.crazyflies.values():
                cf.land(
                    targetHeight=self.config.flight.land_height_m,
                    duration=self.config.flight.land_duration_s,
                )
            # The complete monitor may keep reporting the condition that caused
            # recovery.  Let the vertical landing command finish, then confirm
            # three new low mocap frames with the recovery-specific pose gate.
            self.monitor.time_helper.sleep(
                self.config.flight.land_duration_s + 0.5)
            self.monitor.confirm_recovery_touchdown()
            self.airborne = False
        if self.armed_names:
            self._confirmed_disarm(recovery=True)
