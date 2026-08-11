from pathlib import Path

import yaml


REPO = Path(__file__).resolve().parents[3]
SERVER = REPO / "crazyflie" / "src" / "crazyflie_server.cpp"
SERVER_CONFIG = REPO / "crazyflie" / "config" / "server.yaml"
STAGE2B_SERVER_CONFIG = (
    REPO / "crazyflie_transport" / "config" / "stage2b_server_safety.yaml"
)
ARM_SERVICE = REPO / "crazyflie_interfaces" / "srv" / "Arm.srv"
NOTIFY_SERVICE = (
    REPO / "crazyflie_interfaces" / "srv" / "NotifySetpointsStop.srv"
)
SEND_FULL_STATE_SERVICE = (
    REPO / "crazyflie_interfaces" / "srv" / "SendFullState.srv"
)
CPP = REPO / "crazyflie" / "deps" / "crazyflie_tools" / "crazyflie_cpp"
LINK = CPP / "crazyflie-link-cpp"
CRAZYFLIE_CMAKE = REPO / "crazyflie" / "CMakeLists.txt"


def _between(source: str, start: str, end: str) -> str:
    begin = source.index(start)
    finish = source.index(end, begin)
    return source[begin:finish]


def test_arm_response_exposes_each_independent_confirmation():
    fields = [
        line.strip()
        for line in ARM_SERVICE.read_text(encoding="utf-8").splitlines()
        if line.strip() and not line.lstrip().startswith("#")
    ]
    assert fields == [
        "bool arm",
        "---",
        "bool accepted",
        "bool firmware_response_received",
        "bool low_level_quiesced",
        "bool stop_link_acked",
        "uint64 cancelled_queued_low_level_packets",
        "uint64 outgoing_queue_depth",
        "uint64 outgoing_outstanding_count",
        "string message",
    ]


def test_generic_server_defaults_preserve_stage2a_behavior_and_load():
    config = yaml.safe_load(SERVER_CONFIG.read_text(encoding="utf-8"))
    params = config["/crazyflie_server"]["ros__parameters"]
    communication = params["warnings"]["communication"]
    safety = params["safety"]
    firmware_params = params["firmware_params"]
    assert communication["publish_stats"] is False
    assert communication["publish_queue_depth"] is False
    assert firmware_params == {
        "query_all_values_on_connect": False,
        "lock_runtime_updates_on_connect": False,
    }
    assert safety["enable_broadcast_control"] is True
    assert safety["latch_low_level_stop_until_restart"] is False
    assert safety["require_stop_latch_before_notify"] is False
    assert safety["require_confirmed_arm_before_control"] is False
    assert safety["require_exact_full_state_ack"] is False
    assert safety["full_state_ack_timeout_ms"] > 0
    assert safety["stop_ack_timeout_ms"] > 0
    assert "stop_queue_drain_timeout_ms" not in safety


def test_stage2b_overlay_is_explicit_and_fail_closed():
    config = yaml.safe_load(STAGE2B_SERVER_CONFIG.read_text(encoding="utf-8"))
    params = config["/crazyflie_server"]["ros__parameters"]
    communication = params["warnings"]["communication"]
    safety = params["safety"]
    firmware_params = params["firmware_params"]
    assert firmware_params == {
        "query_all_values_on_connect": True,
        "lock_runtime_updates_on_connect": True,
    }
    assert communication == {
        "min_unicast_ack_rate": 0.8,
        "publish_stats": True,
        "publish_queue_depth": True,
        "queue_depth_frequency": 20.0,
    }
    assert safety["enable_broadcast_control"] is False
    assert safety["use_unicast_external_pose"] is False
    assert safety["latch_low_level_stop_until_restart"] is True
    assert safety["require_stop_latch_before_notify"] is True
    assert safety["require_confirmed_arm_before_control"] is True
    assert safety["require_exact_full_state_ack"] is True
    assert safety["full_state_ack_timeout_ms"] == 20
    assert safety["stop_ack_timeout_ms"] > 0


def test_stage2b_firmware_readback_is_fresh_and_immutable():
    source = SERVER.read_text(encoding="utf-8")
    server_preflight = _between(
        source,
        "    // These values are consumed once while the server is constructed.",
        "    broadcast_control_enabled_.store(",
    )
    assert (
        '"firmware_params.lock_runtime_updates_on_connect", false'
        in server_preflight
    )
    assert (
        'get_parameter("firmware_params.lock_runtime_updates_on_connect").as_bool()'
        in server_preflight
    )
    assert (
        '!this->get_parameter("firmware_params.query_all_values_on_connect").as_bool()'
        in server_preflight
    )
    assert source.index(
        "lock_runtime_updates_on_connect requires",
        source.index(
            '"firmware_params.lock_runtime_updates_on_connect", false'
        ),
    ) < source.index("    // load crazyflies from params")
    parameter_block = _between(
        source,
        "    if (enable_parameters) {",
        "    // Reference Frame",
    )
    assert "lock_runtime_updates_on_connect && !query_all_values_on_connect" in parameter_block
    assert '"firmware_params.query_all_values_on_connect=true"' in parameter_block
    assert "/*forceNoCache=*/lock_runtime_updates_on_connect" in parameter_block
    assert "/*requestValues=*/query_all_values_on_connect" in parameter_block
    assert "onboard_value_descriptor.read_only = lock_runtime_updates_on_connect" in parameter_block
    assert "/*ignore_override=*/lock_runtime_updates_on_connect" in parameter_block
    assert "declare_onboard_value(paramName" in parameter_block
    assert (
        "!lock_runtime_updates_on_connect && !node->has_parameter(allParamName)"
        in parameter_block
    )


def test_stage2b_graph_audited_startup_parameters_are_always_read_only():
    source = SERVER.read_text(encoding="utf-8")
    startup = _between(
        source,
        "    // These values are consumed once while the server is constructed.",
        "    publish_stats_ = this->get_parameter(",
    )
    assert "stage2b_startup_descriptor.read_only = true" in startup
    assert "declare_stage2b_startup_parameter" in startup
    assert "/*ignore_override=*/false" in startup

    config = yaml.safe_load(SERVER_CONFIG.read_text(encoding="utf-8"))
    params = config["/crazyflie_server"]["ros__parameters"]
    expected = {
        "firmware_params.query_all_values_on_connect",
        "firmware_params.lock_runtime_updates_on_connect",
        *(f"safety.{name}" for name in params["safety"]),
        "warnings.communication.publish_stats",
        "warnings.communication.min_unicast_ack_rate",
        "warnings.communication.publish_queue_depth",
        "warnings.communication.queue_depth_frequency",
    }
    for name in expected:
        assert f'"{name}"' in startup


def test_connection_identity_uses_launch_value_then_is_always_read_only():
    source = SERVER.read_text(encoding="utf-8")
    identity = _between(
        source,
        "    // Re-declare connection identity for graph inspection.",
        "    // declares a lambda, to be used as local function",
    )
    assert "connection_identity_descriptor.read_only = true" in identity
    assert "parameter_overrides.at(param)" in identity
    assert "/*ignore_override=*/false" in identity
    assert 'declare_param("robots." + name + ".uri")' in identity
    assert 'declare_param("robots." + name + ".initial_position")' in identity


def test_notify_response_separates_acceptance_from_exact_link_ack():
    fields = [
        line.strip()
        for line in NOTIFY_SERVICE.read_text(encoding="utf-8").splitlines()
        if line.strip() and not line.lstrip().startswith("#")
    ]
    assert fields == [
        "uint8 group_mask",
        "uint32 remain_valid_millisecs",
        "---",
        "bool accepted",
        "bool link_acked",
        "string message",
    ]


def test_full_state_service_binds_host_sequence_to_exact_link_ack():
    fields = [
        line.strip()
        for line in SEND_FULL_STATE_SERVICE.read_text(encoding="utf-8").splitlines()
        if line.strip() and not line.lstrip().startswith("#")
    ]
    assert fields == [
        "crazyflie_interfaces/FullState command",
        "uint64 stream_sequence",
        "---",
        "bool accepted",
        "bool link_acked",
        "uint64 stream_sequence",
        "uint64 outgoing_queue_depth",
        "uint64 outgoing_outstanding_count",
        "string message",
    ]
    source = SERVER.read_text(encoding="utf-8")
    callback = _between(
        source,
        "  void send_full_state(",
        "  void cmd_position_changed(",
    )
    assert "response->stream_sequence = request->stream_sequence" in callback
    assert "cf_.sendFullStateSetpointAndWaitForAck(" in callback
    assert "response->accepted = true" in callback
    assert "ack_timed_out = !response->link_acked" in callback
    assert "latchHostControlFailure(" in callback
    topic_callback = _between(
        source,
        "  void cmd_full_state_changed(",
        "  void send_full_state(",
    )
    assert topic_callback.index("if (require_exact_full_state_ack_)") < (
        topic_callback.index("cf_.sendFullStateSetpoint(")
    )


def test_single_vehicle_disarm_has_atomic_gate_cancel_ack_response_order():
    source = SERVER.read_text(encoding="utf-8")
    arm = _between(source, "  void arm(const std::shared_ptr<Arm::Request>",
                   "  void on_logging_pose")
    ordered_tokens = [
        "broadcast_control_enabled_->store(false)",
        "low_level_setpoints_enabled_ = false",
        "cancelQueuedLowLevelSetpoints()",
        "cancelQueuedControlPackets()",
        "waitForControlPacketsIdle(stop_ack_timeout_ms_)",
        "sendStopAndWaitForAck(stop_ack_timeout_ms_)",
        "sendArmingRequest(false, arming_response_timeout_ms_)",
        "outstanding_count.load()",
    ]
    positions = [arm.index(token) for token in ordered_tokens]
    assert positions == sorted(positions)
    assert "waitForOutgoingQueueEmpty" not in arm
    assert "catch (const std::exception& error)" in arm
    assert "low_level_stop_latched_ = true" in arm


def test_generic_disarm_uses_a_temporary_broadcast_barrier_not_a_permanent_latch():
    source = SERVER.read_text(encoding="utf-8")
    arm = _between(
        source,
        "  void arm(const std::shared_ptr<Arm::Request>",
        "  void on_logging_pose",
    )
    lock_pos = arm.index(
        "broadcast_lock = std::unique_lock<std::mutex>(*broadcast_control_mutex_)"
    )
    latch_condition_pos = arm.index("if (latch_low_level_stop_until_restart_)")
    disable_pos = arm.index("broadcast_control_enabled_->store(false)")
    single_lock_pos = arm.index("lock(low_level_command_mutex_)")
    assert lock_pos < latch_condition_pos < disable_pos < single_lock_pos
    assert "broadcast_control_enabled_->store(true)" not in arm
    # Generic false keeps the configured broadcast gate unchanged after the
    # operation-scoped mutex barrier; Stage 2B true permanently disables it.


def test_single_vehicle_notify_requires_stop_disarm_latch():
    source = SERVER.read_text(encoding="utf-8")
    notify = _between(
        source,
        "  void notify_setpoints_stop(const std::shared_ptr<NotifySetpointsStop::Request>",
        "  void arm(const std::shared_ptr<Arm::Request>",
    )
    assert "lock(low_level_command_mutex_)" in notify
    assert "require_stop_latch_before_notify_ && !low_level_stop_latched_" in notify
    assert notify.index("notify rejected before the stop/disarm safety latch") < notify.index(
        "cf_.notifySetpointsStopAndWaitForAck"
    )
    assert "response->link_acked = cf_.notifySetpointsStopAndWaitForAck" in notify
    assert "response->accepted = true" in notify


def test_every_single_vehicle_low_level_callback_checks_the_same_gate():
    source = SERVER.read_text(encoding="utf-8")
    callbacks = [
        "cmd_full_state_changed",
        "cmd_position_changed",
        "cmd_velocity_world_changed",
        "cmd_hover_changed",
        "cmd_vel_legacy_changed",
    ]
    for index, name in enumerate(callbacks):
        start = source.index(f"  void {name}")
        remaining_starts = [
            source.find(f"  void {other}", start + 1)
            for other in callbacks[index + 1 :]
        ]
        candidates = [position for position in remaining_starts if position >= 0]
        end = min(candidates) if candidates else source.index("  void emergency", start)
        body = source[start:end]
        assert "lock(low_level_command_mutex_)" in body
        assert "if (link_failure_latched_.load())" in body
        assert "if (!low_level_setpoints_enabled_)" in body
        assert "require_confirmed_arm_before_control_" in body
        assert "!confirmed_arm_for_this_run_" in body
        assert "catch (const std::exception& error)" in body
        assert "latchHostControlFailure" in body


def test_broadcast_control_callbacks_share_global_rejecting_latch():
    source = SERVER.read_text(encoding="utf-8")
    helper = _between(
        source,
        "  bool runBroadcastControlOperation(",
        "  void latchAllHostControlFailure(",
    )
    assert "lock(broadcast_control_mutex_)" in helper
    assert "if (!broadcast_control_enabled_.load())" in helper
    assert "catch (const std::exception& error)" in helper
    assert "latchAllHostControlFailure" in helper
    for callback in (
        "start_trajectory",
        "takeoff",
        "land",
        "go_to",
        "notify_setpoints_stop",
        "cmd_full_state",
    ):
        assert f'runBroadcastControlOperation("{callback}"' in source
    assert "broadcast_control_enabled_->store(false)" in source


def test_executor_link_exceptions_latch_both_control_domains():
    source = SERVER.read_text(encoding="utf-8")
    helper = _between(
        source,
        "  void latchHostControlFailure(",
        "  void markHostControlFailure()",
    )
    for token in (
        "link_failure_latched_.exchange(true)",
        "broadcast_control_enabled_->store(false)",
        "low_level_setpoints_enabled_ = false",
        "low_level_stop_latched_ = true",
    ):
        assert token in helper
    for context in (
        "receive processing",
        "link statistics",
        "queue diagnostics",
        "external pose broadcast",
        "broadcast link statistics",
    ):
        assert f'"{context}"' in source
    notify = _between(
        source,
        "  void notify_setpoints_stop(const std::shared_ptr<NotifySetpointsStop::Request>",
        "  void arm(const std::shared_ptr<Arm::Request>",
    )
    assert "catch (const std::exception& error)" in notify
    assert "latchHostControlFailure(\"notify_setpoints_stop\"" in notify
    for unsafe_partial_latch in (
        "link_failure_latched_.store(true)",
        "broadcast_control_enabled_->store(false)",
        "low_level_setpoints_enabled_ = false",
    ):
        assert unsafe_partial_latch not in notify
    arm = _between(
        source,
        "  void arm(const std::shared_ptr<Arm::Request>",
        "  void on_logging_pose",
    )
    assert "latchHostControlFailure(\"stop/arm\"" in arm
    assert "global -> single" in arm


def test_exact_packet_ticket_not_queue_depth_drives_stop_ack():
    connection_h = (LINK / "include" / "crazyflieLinkCpp" / "Connection.h").read_text(
        encoding="utf-8"
    )
    connection_cpp = (LINK / "src" / "Connection.cpp").read_text(encoding="utf-8")
    radio = (LINK / "src" / "CrazyradioThread.cpp").read_text(encoding="utf-8")
    cf_cpp = (CPP / "src" / "Crazyflie.cpp").read_text(encoding="utf-8")
    assert "sendAndWaitForAcknowledgement" in connection_h
    ticket_body = _between(
        connection_cpp,
        "bool Connection::sendAndWaitForAcknowledgement",
        "size_t Connection::cancelQueuedPackets",
    )
    assert ticket_body.index("acknowledgement_waiters_.emplace") < ticket_body.index(
        "queue_send_.push"
    )
    assert "acknowledgement_cv_.wait_for" in ticket_body
    assert "completeOutgoingPacket(p.seq_, true)" in radio
    stop_body = _between(
        cf_cpp,
        "bool Crazyflie::sendStopAndWaitForAck",
        "size_t Crazyflie::cancelQueuedLowLevelSetpoints",
    )
    assert "sendAndWaitForAcknowledgement" in stop_body
    assert "waitForOutgoingQueueEmpty" not in stop_body


def test_backlog_cancellation_covers_every_single_vehicle_control_port():
    source = (CPP / "src" / "Crazyflie.cpp").read_text(encoding="utf-8")
    body = _between(
        source,
        "size_t Crazyflie::cancelQueuedLowLevelSetpoints",
        "bool Crazyflie::waitForOutgoingQueueEmpty",
    )
    assert "<< 3" in body
    assert "<< 7" in body
    assert "<< 8" in body
    assert "<< 13" in body
    assert "crtpStopRequest replacement" in body
    assert "cancelQueuedPacketsAndSupersedeRetry" in body


def test_single_vehicle_high_level_callbacks_share_stop_latch_and_catch():
    source = SERVER.read_text(encoding="utf-8")
    helper = _between(
        source,
        "  void runSingleVehicleControlOperation(",
        "  void start_trajectory(",
    )
    assert "lock(low_level_command_mutex_)" in helper
    assert "if (link_failure_latched_.load())" in helper
    assert "low_level_stop_latched_ && latch_low_level_stop_until_restart_" in helper
    assert "require_confirmed_arm_before_control_" in helper
    assert "!confirmed_arm_for_this_run_" in helper
    assert "catch (const std::exception& error)" in helper
    assert "latchHostControlFailure" in helper
    for callback in ("start_trajectory", "takeoff", "land", "go_to"):
        assert f'runSingleVehicleControlOperation("{callback}"' in source


def test_safelink_retry_is_replaced_by_stop_before_fresh_ticket():
    connection_h = (LINK / "include" / "crazyflieLinkCpp" / "Connection.h").read_text(
        encoding="utf-8"
    )
    connection_impl = (LINK / "src" / "ConnectionImpl.h").read_text(
        encoding="utf-8"
    )
    radio = (LINK / "src" / "CrazyradioThread.cpp").read_text(encoding="utf-8")
    cf_cpp = (CPP / "src" / "Crazyflie.cpp").read_text(encoding="utf-8")
    assert "cancelQueuedPacketsAndSupersedeRetry" in connection_h
    assert "Packet retry_replacement_" in connection_impl
    assert "finishOutgoingPacketNotAcknowledged" in connection_impl
    assert "retry_ = retry_replacement_" in connection_impl
    assert "completeOutgoingPacket(superseded.seq_, false)" in radio
    cancel_pos = cf_cpp.index("cancelQueuedPacketsAndSupersedeRetry")
    fresh_ticket_pos = cf_cpp.index("sendAndWaitForAcknowledgement")
    assert cancel_pos > fresh_ticket_pos


def test_python_backend_never_claims_cpp_safety_confirmations():
    source = (
        REPO
        / "crazyflie_server_py"
        / "crazyflie_server_py"
        / "crazyflie_server.py"
    ).read_text(encoding="utf-8")
    body = _between(source, "    def _arm_callback", "    def _takeoff_callback")
    for field in (
        "accepted",
        "firmware_response_received",
        "low_level_quiesced",
        "stop_link_acked",
    ):
        assert f"response.{field} = False" in body

    notify = _between(
        source,
        "    def _notify_setpoints_stop_callback",
        "    def _upload_trajectory_callback",
    )
    assert "response.accepted = False" in notify
    assert "response.link_acked = False" in notify
    assert "provides no " in notify
    assert "exact per-vehicle link ACK" in notify


def test_confirmed_arm_is_current_run_evidence_and_cleared_fail_closed():
    source = SERVER.read_text(encoding="utf-8")
    arm = _between(
        source,
        "  void arm(const std::shared_ptr<Arm::Request>",
        "  void on_logging_pose",
    )
    assert arm.index("confirmed_arm_for_this_run_ = false") < arm.index(
        "sendArmingRequest(true"
    )
    assert (
        "confirmed_arm_for_this_run_ = response->accepted" in arm
    )
    assert "result.responseReceived && result.accepted" in arm
    assert (
        "response->accepted = result.responseReceived && result.accepted;"
        in arm
    )
    assert (
        "low_level_setpoints_enabled_ = shouldEnableControlAfterArm(" in arm
    )
    assert "response->accepted, require_confirmed_arm_before_control_" in arm
    assert "confirmed_arm_for_this_run_ = response->accepted" in arm
    assert "legacy fire-and-forget host control gate enabled" in arm
    assert "static_assert(shouldEnableControlAfterArm(false, false));" in source
    assert "static_assert(!shouldEnableControlAfterArm(false, true));" in source
    latch = _between(
        source,
        "  void latchHostControlFailure(",
        "  void markHostControlFailure()",
    )
    assert "confirmed_arm_for_this_run_ = false" in latch


def test_generic_and_stage2b_arm_gate_truth_table():
    def gate_enabled(accepted, require_confirmed):
        return accepted or not require_confirmed

    assert gate_enabled(True, False) is True
    assert gate_enabled(False, False) is True
    assert gate_enabled(True, True) is True
    assert gate_enabled(False, True) is False


def test_worker_shutdown_and_connection_update_handshake_are_synchronized():
    radio_h = (LINK / "src" / "CrazyradioThread.h").read_text(encoding="utf-8")
    usb_h = (LINK / "src" / "CrazyflieUSBThread.h").read_text(encoding="utf-8")
    radio_cpp = (LINK / "src" / "CrazyradioThread.cpp").read_text(encoding="utf-8")
    usb_cpp = (LINK / "src" / "CrazyflieUSBThread.cpp").read_text(encoding="utf-8")
    assert "std::atomic<bool> thread_ending_" in radio_h
    assert "std::atomic<bool> thread_ending_" in usb_h
    assert "thread_ending_.load()" in radio_cpp
    assert "thread_ending_.load()" in usb_cpp
    remove = _between(
        radio_cpp,
        "void CrazyradioThread::removeConnection",
        "void CrazyradioThread::runWithErrorHandler",
    )
    assert "connections_updated_ = false" in remove
    assert "connections_updated_ || hasError()" in remove
    error_handler = _between(
        radio_cpp,
        "void CrazyradioThread::runWithErrorHandler",
        "void CrazyradioThread::run()",
    )
    assert error_handler.count("connections_updated_cv_.notify_all()") == 2

    shutdown_contract = (
        LINK / "tests" / "thread_shutdown_contract.cmake"
    ).read_text(encoding="utf-8")
    assert "cmake_policy(SET CMP0007 NEW)" in shutdown_contract


def test_nested_notify_native_test_binary_is_built_by_outer_colcon_target():
    source = CRAZYFLIE_CMAKE.read_text(encoding="utf-8")
    assert "if(BUILD_TESTING AND TARGET crtp_notify_stop_test)" in source
    assert "add_dependencies(crazyflie_server crtp_notify_stop_test)" in source


def test_memory_discovery_finishes_before_periodic_log_blocks_start():
    source = SERVER.read_text(encoding="utf-8")
    memory = source.index("cf_.requestMemoryToc();")
    stabilization = source.index("Stabilizing radio before logging")
    log_toc = source.index("cf_.requestLogToc(")
    first_log_start = source.index("->start(", log_toc)
    assert memory < stabilization < log_toc < first_log_start
    assert "healthy_stabilization_windows < 2" in source
    assert "sent_count >= 50 && ack_rate >= min_ack_rate_" in source


def test_log_blocks_are_destroyed_before_publishers_and_connection():
    source = SERVER.read_text(encoding="utf-8")
    shutdown = _between(
        source,
        "  ~CrazyflieROS() noexcept",
        "  void spin_once()",
    )
    for timer in (
        "spin_timer_.reset()",
        "link_statistics_timer_.reset()",
        "queue_depth_timer_.reset()",
    ):
        assert timer in shutdown
    assert shutdown.index(
        "shutting_down_.store(true, std::memory_order_release)"
    ) < shutdown.index("spin_timer_.reset()")
    assert shutdown.index("spin_timer_.reset()") < shutdown.index(
        "log_blocks_generic_.clear()"
    )
    for block in (
        "log_blocks_generic_.clear()",
        "log_block_status_.reset()",
        "log_block_odom_.reset()",
        "log_block_scan_.reset()",
        "log_block_pose_.reset()",
    ):
        assert block in shutdown

    construction = _between(
        source,
        "auto publisher =",
        "log_blocks_generic_.back()->start",
    )
    assert "[this, publisher]" in construction
    assert "shutting_down_.load(std::memory_order_acquire)" in construction
    assert "publisher->publish(msg)" in construction
    assert "(void*)&publishers_generic_.back()" not in source
    assert "on_logging_custom" not in source

    crazyflie_cpp = (
        CPP / "src" / "Crazyflie.cpp"
    ).read_text(encoding="utf-8")
    unregister = _between(
        crazyflie_cpp,
        "bool Crazyflie::unregisterLogBlock",
        "void Crazyflie::setGroupMask",
    )
    assert "if (entry == m_logBlockCb.end())" in unregister
    assert "return false" in unregister


def test_server_destroys_vehicle_log_callbacks_before_broadcaster_connections():
    source = SERVER.read_text(encoding="utf-8")
    shutdown = _between(
        source,
        "  ~CrazyflieServer() noexcept",
        "\n\nprivate:",
    )
    assert shutdown.index("watchdog_timer_.reset()") < shutdown.index(
        "crazyflies_.clear()"
    )
    assert shutdown.index("crazyflies_.clear()") < shutdown.index(
        "broadcaster_.clear()"
    )
    for callback in (
        "on_logging_pose",
        "on_logging_scan",
        "on_logging_odom",
        "on_logging_status",
    ):
        body = _between(
            source,
            f"  void {callback}",
            "\n  void ",
        )
        assert "shutting_down_.load(std::memory_order_acquire)" in body


def test_ros_receive_timer_drains_without_a_second_blocking_poll_loop():
    source = SERVER.read_text(encoding="utf-8")
    spin = _between(source, "  void spin_once()", "  std::string broadcastUri()")
    assert "cf_.processAllPackets();" in spin
    assert "cf_.sendPing();" not in spin


def test_stage2b_single_aircraft_mocap_uses_the_ack_enabled_unicast_link():
    source = SERVER.read_text(encoding="utf-8")
    assert '"safety.use_unicast_external_pose", false' in source
    assert "use_unicast_external_pose_ && crazyflies_.size() != 1" in source
    poses = _between(source, "  void posesChanged", "  void on_parameter_event")
    assert "if (use_unicast_external_pose_)" in poses
    assert "sendExternalPositionUpdate" in poses
    assert "sendExternalPoseUpdate" in poses
    assert poses.index("if (use_unicast_external_pose_)") < poses.index(
        "cfbc->sendExternalPositions"
    )


def test_unicast_activity_defers_redundant_idle_pings():
    radio = (LINK / "src" / "CrazyradioThread.cpp").read_text(encoding="utf-8")
    assert "noteUnicastTransmission(" in radio
    assert "con->last_idle_ping_" in radio


def test_broadcast_notify_never_claims_an_exact_ack():
    source = SERVER.read_text(encoding="utf-8")
    first = source.index(
        "  void notify_setpoints_stop(const std::shared_ptr<NotifySetpointsStop::Request>"
    )
    second = source.index(
        "  void notify_setpoints_stop(const std::shared_ptr<NotifySetpointsStop::Request>",
        first + 1,
    )
    end = source.index("  void arm(const std::shared_ptr<Arm::Request>", second)
    broadcast_notify = source[second:end]
    assert "response->accepted = sent" in broadcast_notify
    assert "response->link_acked = false" in broadcast_notify
    assert "has no exact per-vehicle link ACK" in broadcast_notify
