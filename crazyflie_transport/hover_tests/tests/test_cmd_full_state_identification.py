import ast
import copy
import csv
import hashlib
import json
import os
import subprocess
import sys
import types
from pathlib import Path

import pytest
import yaml


HOVER_TESTS = Path(__file__).resolve().parents[1]
PACKAGE_ROOT = HOVER_TESTS.parent
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))

from hover_tests.identification.cmd_full_state_identification import (
    EXPECTED_FIRMWARE_REVISION_PARTS,
    EXPECTED_STAGE2B_CPU_UIDS,
    EXPECTED_STAGE2B_SERVER_PARAMETERS,
    _exact_config_value,
    inspect_ros_graph,
    ros_graph_ready,
    run_dry_run,
    selected_full_state_topics,
    validate_stage2b_props_off_configs,
    validate_config,
    validate_recording_manifest,
)
from hover_tests.recording.transport_experiment_recorder import (
    load_experiment_config,
)


CONFIG = PACKAGE_ROOT / "config" / "cmd_full_state_identification.yaml"


class _FakeParameterType:
    PARAMETER_NOT_SET = 0
    PARAMETER_BOOL = 1
    PARAMETER_INTEGER = 2
    PARAMETER_DOUBLE = 3
    PARAMETER_STRING = 4


class _FakeParameterValue:
    def __init__(
        self, parameter_type, *, bool_value=False, integer_value=0,
        double_value=0.0, string_value=""
    ):
        self.type = parameter_type
        self.bool_value = bool_value
        self.integer_value = integer_value
        self.double_value = double_value
        self.string_value = string_value


class _FakeParameterDescriptor:
    def __init__(self, read_only=True):
        self.read_only = read_only


def _fake_parameter_value(value):
    if value is None:
        return _FakeParameterValue(_FakeParameterType.PARAMETER_NOT_SET)
    if type(value) is bool:
        return _FakeParameterValue(
            _FakeParameterType.PARAMETER_BOOL, bool_value=value
        )
    if type(value) is int:
        return _FakeParameterValue(
            _FakeParameterType.PARAMETER_INTEGER, integer_value=value
        )
    if type(value) is float:
        return _FakeParameterValue(
            _FakeParameterType.PARAMETER_DOUBLE, double_value=value
        )
    if type(value) is str:
        return _FakeParameterValue(
            _FakeParameterType.PARAMETER_STRING, string_value=value
        )
    raise TypeError(f"unsupported fake parameter value: {value!r}")


def _expected_graph_parameter_names(selected_robot):
    return (
        list(EXPECTED_STAGE2B_SERVER_PARAMETERS)
        + [f"robots.{selected_robot}.uri"]
        + [
            f"{selected_robot}.params.stabilizer.controller",
            f"{selected_robot}.params.firmware.revision0",
            f"{selected_robot}.params.firmware.revision1",
            f"{selected_robot}.params.firmware.modified",
            f"{selected_robot}.params.cpu.id0",
            f"{selected_robot}.params.cpu.id1",
            f"{selected_robot}.params.cpu.id2",
        ]
    )


def _valid_graph_parameter_values(selected_robot):
    expected_uris = {
        "nokov1": "radio://0/80/2M/E7E7E7E701",
        "nokov2": "radio://0/80/2M/E7E7E7E702",
        "nokov3": "radio://0/80/2M/E7E7E7E703",
    }
    values = [
        _fake_parameter_value(value)
        for value in EXPECTED_STAGE2B_SERVER_PARAMETERS.values()
    ]
    values.append(_fake_parameter_value(expected_uris[selected_robot]))
    values.extend(
        _fake_parameter_value(value)
        for value in (
            1,
            EXPECTED_FIRMWARE_REVISION_PARTS[0],
            EXPECTED_FIRMWARE_REVISION_PARTS[1],
            0,
            *EXPECTED_STAGE2B_CPU_UIDS[selected_robot],
        )
    )
    return values


def _valid_graph_parameter_descriptors(selected_robot):
    return [
        _FakeParameterDescriptor(read_only=True)
        for _ in _expected_graph_parameter_names(selected_robot)
    ]


def _install_fake_rclpy(
    monkeypatch, *, values, descriptors=None, service_available=True,
    descriptor_service_available=True, list_service_available=True,
    future_done=True, descriptor_future_done=True, list_future_done=True,
    future_result_exception=None, descriptor_future_result_exception=None,
    list_future_result_exception=None, listed_names=None,
):
    state = {
        "init_calls": 0,
        "shutdown_calls": 0,
        "destroy_calls": 0,
        "requests": [],
        "descriptor_requests": [],
        "list_requests": [],
    }

    class FakeGetRequest:
        def __init__(self):
            self.names = []

    class FakeDescribeRequest:
        def __init__(self):
            self.names = []

    class FakeListRequest:
        DEPTH_RECURSIVE = 0

        def __init__(self):
            self.prefixes = []
            self.depth = 0

    class FakeGetParameters:
        Request = FakeGetRequest

    class FakeDescribeParameters:
        Request = FakeDescribeRequest

    class FakeListParameters:
        Request = FakeListRequest

    class FakeFuture:
        def __init__(self, kind, request):
            self._kind = kind
            self._request = request

        def done(self):
            if self._kind == "get":
                return future_done
            if self._kind == "describe":
                return descriptor_future_done
            return list_future_done

        def result(self):
            if self._kind == "get":
                if future_result_exception is not None:
                    raise future_result_exception
                return types.SimpleNamespace(values=values)
            if self._kind == "describe":
                if descriptor_future_result_exception is not None:
                    raise descriptor_future_result_exception
                returned_descriptors = descriptors
                if returned_descriptors is None:
                    returned_descriptors = [
                        _FakeParameterDescriptor(read_only=True)
                        for _ in self._request.names
                    ]
                return types.SimpleNamespace(descriptors=returned_descriptors)
            if list_future_result_exception is not None:
                raise list_future_result_exception
            returned_names = (
                ["robots.nokov2.uri", "robots.nokov2.initial_position"]
                if listed_names is None else list(listed_names)
            )
            return types.SimpleNamespace(
                result=types.SimpleNamespace(names=returned_names, prefixes=[])
            )

    class FakeClient:
        def __init__(self, kind):
            self._kind = kind

        def wait_for_service(self, timeout_sec):
            assert timeout_sec == 0.5
            if self._kind == "get":
                return service_available
            if self._kind == "describe":
                return descriptor_service_available
            return list_service_available

        def call_async(self, request):
            if self._kind == "get":
                state["requests"].append(list(request.names))
            elif self._kind == "describe":
                state["descriptor_requests"].append(list(request.names))
            else:
                state["list_requests"].append(
                    {"prefixes": list(request.prefixes), "depth": request.depth}
                )
            return FakeFuture(self._kind, request)

    class FakeNode:
        def get_topic_names_and_types(self):
            return [("/nokov2/cmd_full_state", [
                "crazyflie_interfaces/msg/FullState"
            ])]

        def create_client(self, service_type, service_name):
            if service_type is FakeGetParameters:
                assert service_name == "/crazyflie_server/get_parameters"
                return FakeClient("get")
            if service_type is FakeDescribeParameters:
                assert service_name == "/crazyflie_server/describe_parameters"
                return FakeClient("describe")
            assert service_type is FakeListParameters
            assert service_name == "/crazyflie_server/list_parameters"
            return FakeClient("list")

        def destroy_node(self):
            state["destroy_calls"] += 1

    rclpy = types.ModuleType("rclpy")
    rclpy.init = lambda args=None: state.__setitem__(
        "init_calls", state["init_calls"] + 1
    )
    rclpy.create_node = lambda name: FakeNode()
    rclpy.spin_once = lambda node, timeout_sec: None
    rclpy.spin_until_future_complete = lambda node, future, timeout_sec: None
    rclpy.ok = lambda: True
    rclpy.shutdown = lambda: state.__setitem__(
        "shutdown_calls", state["shutdown_calls"] + 1
    )

    interfaces = types.ModuleType("rcl_interfaces")
    messages = types.ModuleType("rcl_interfaces.msg")
    services = types.ModuleType("rcl_interfaces.srv")
    messages.ParameterType = _FakeParameterType
    services.DescribeParameters = FakeDescribeParameters
    services.GetParameters = FakeGetParameters
    services.ListParameters = FakeListParameters
    interfaces.msg = messages
    interfaces.srv = services
    monkeypatch.setitem(sys.modules, "rclpy", rclpy)
    monkeypatch.setitem(sys.modules, "rcl_interfaces", interfaces)
    monkeypatch.setitem(sys.modules, "rcl_interfaces.msg", messages)
    monkeypatch.setitem(sys.modules, "rcl_interfaces.srv", services)
    return state


def _ready_graph(selected_robot="nokov2"):
    props_off = (
        PACKAGE_ROOT / "config" / f"stage2b_{selected_robot}_crazyflies.yaml"
    )
    expected_uris = {
        "nokov1": "radio://0/80/2M/E7E7E7E701",
        "nokov2": "radio://0/80/2M/E7E7E7E702",
        "nokov3": "radio://0/80/2M/E7E7E7E703",
    }
    expected_live_values = {
        "stabilizer.controller": 1,
        "firmware.revision0": EXPECTED_FIRMWARE_REVISION_PARTS[0],
        "firmware.revision1": EXPECTED_FIRMWARE_REVISION_PARTS[1],
        "firmware.modified": 0,
        "cpu.id0": EXPECTED_STAGE2B_CPU_UIDS[selected_robot][0],
        "cpu.id1": EXPECTED_STAGE2B_CPU_UIDS[selected_robot][1],
        "cpu.id2": EXPECTED_STAGE2B_CPU_UIDS[selected_robot][2],
    }
    return {
        "attempted": True,
        "selected_robot": selected_robot,
        "topics": {
            selected_robot: {
                "topic": f"/{selected_robot}/cmd_full_state",
                "types": ["crazyflie_interfaces/msg/FullState"],
                "present": True,
                "type_matches": True,
            }
        },
        "server_parameters": {
            name: {
                "parameter": name,
                "present": True,
                "matches": True,
                "expected": expected,
                "value": expected,
                "read_only": True,
            }
            for name, expected in EXPECTED_STAGE2B_SERVER_PARAMETERS.items()
        },
        "robot_inventory": {
            name: {
                "parameter": f"robots.{name}.uri",
                "expected_present": name == selected_robot,
                "present": name == selected_robot,
                "expected_uri": (
                    expected_uris[name] if name == selected_robot else None
                ),
                "uri": expected_uris[name] if name == selected_robot else None,
                "isolation_matches": True,
                "read_only": name == selected_robot,
            }
            for name in ("nokov1", "nokov2", "nokov3")
        },
        "declared_robot_uri_parameters": [f"robots.{selected_robot}.uri"],
        "live_firmware_readback": {
            name: {
                "parameter": f"{selected_robot}.params.{name}",
                "expected": expected,
                "value": expected,
                "present": True,
                "type_matches": True,
                "matches": True,
                "read_only": True,
            }
            for name, expected in expected_live_values.items()
        },
        "props_off_crazyflies_config": {
            "source_path": str(props_off),
            "sha256": hashlib.sha256(props_off.read_bytes()).hexdigest(),
            "only_robot": selected_robot,
        },
    }


def test_dry_run_generates_reference_and_drains_recorder_without_publish(tmp_path):
    config = load_experiment_config(CONFIG)
    output, summary = run_dry_run(
        CONFIG,
        config,
        "nokov1",
        "stage2b_test",
        "dryrun_001",
        tmp_path / "output",
        graph_check=False,
    )
    assert summary["mode"] == "dry_run"
    assert summary["sample_count"] == 451
    assert summary["reference_consistency"]["passed"] is True
    assert summary["firmware_contract"]["release"] == "2025.09.1"
    assert summary["firmware_contract"]["revision"] == "6532d3876741"
    assert summary["flight_actions_performed"] is False
    assert summary["full_state_published"] is False
    assert summary["recorder_self_test"]["drop_count_total"] == 0
    assert summary["recorder_self_test"]["written_total"] == 451
    assert summary["offline_checks_passed"] is True
    assert summary["runtime_graph_ready"] is None
    assert summary["robot_inventory"] == {}
    assert summary["overall_passed"] is True
    assert summary["ready_for_b001"] is False
    assert summary["landing_contract"]["phases"] == [
        "DESCENDING",
        "TOUCHDOWN_CONFIRM",
        "STOP_DISARM",
        "GROUND_VERIFY",
        "PRIORITY_CLEANUP",
        "FINISHED",
    ]
    assert summary["landing_contract"]["stop_disarm_request_count"] == 1
    assert summary["landing_contract"]["notify_request_count"] == 1
    assert summary["landing_contract"]["mapped_command_count"] > 0
    assert summary["runtime_executor"]["implemented"] is False
    assert any("offline-only" in item for item in summary["blocked_reasons"])
    with (output / "full_state_commands.csv").open(newline="", encoding="utf-8") as stream:
        generated = list(csv.DictReader(stream))
    with (output / "cmd_full_state_topic.csv").open(newline="", encoding="utf-8") as stream:
        observed = list(csv.DictReader(stream))
    assert len(generated) == 451
    assert not observed
    persisted = json.loads((output / "dry_run_summary.json").read_text(encoding="utf-8"))
    assert persisted["execute_gate"]["enabled"] is False
    assert (output / "stage2b_server_safety.yaml").is_file()
    assert (output / "stage2b_nokov1_crazyflies.yaml").is_file()
    assert persisted["server_safety_overlay"]["expected_parameters"][
        "safety.require_confirmed_arm_before_control"
    ] is True
    assert persisted["props_off_crazyflies_config"] == {
        "source_path": str(
            PACKAGE_ROOT / "config" / "stage2b_nokov1_crazyflies.yaml"
        ),
        "copied_path": str(output / "stage2b_nokov1_crazyflies.yaml"),
        "sha256": hashlib.sha256(
            (output / "stage2b_nokov1_crazyflies.yaml").read_bytes()
        ).hexdigest(),
        "only_robot": "nokov1",
        "expected_uri": "radio://0/80/2M/E7E7E7E701",
        "estimator": 2,
        "controller": 1,
    }


def test_execute_flag_is_hard_blocked_before_crazyswarm_initialization():
    command = [
        sys.executable,
        str(HOVER_TESTS / "cmd_full_state_identification.py"),
        "--execute",
        "--config", str(CONFIG),
        "--experiment-id", "must_not_fly",
        "--trial-id", "B001",
    ]
    result = subprocess.run(command, text=True, capture_output=True, check=False)
    assert result.returncode != 0
    assert "REAL FLIGHT BLOCKED" in result.stderr + result.stdout

    source = (
        HOVER_TESTS / "identification" / "cmd_full_state_identification.py"
    ).read_text(encoding="utf-8")
    tree = ast.parse(source)
    imported_modules = {
        alias.name
        for node in ast.walk(tree)
        if isinstance(node, ast.Import)
        for alias in node.names
    }
    imported_modules.update(
        node.module or ""
        for node in ast.walk(tree)
        if isinstance(node, ast.ImportFrom)
    )
    assert not any(name.startswith("crazyflie_py") for name in imported_modules)


def test_config_keeps_execute_and_three_vehicle_modes_disabled():
    config = load_experiment_config(CONFIG)
    validate_config(config)
    assert config["experiment"]["execute_enabled"] is False
    assert config["safety"]["three_vehicle_execution_enabled"] is False
    assert config["firmware_reference_logging"]["enabled"] is False
    assert config["landing"]["runtime_executor_implemented"] is False
    assert config["landing"]["unimplemented_runtime_gates"] == [
        "preflight_ground_z_distinct_median_std",
        "notify_setpoints_stop_request_mapping",
    ]
    assert config["safety"]["require_confirmed_arm_before_control"] is True
    assert config["safety"]["server_safety_yaml_file"] == (
        "crazyflie_transport/config/stage2b_server_safety.yaml"
    )
    assert set(config["safety"]["props_off_crazyflies_yaml_files"]) == {
        "nokov1", "nokov2", "nokov3"
    }


def test_config_contract_rejects_python_bool_integer_coercion():
    assert _exact_config_value(True, True) is True
    assert _exact_config_value(1, 1) is True
    assert _exact_config_value(20.0, 20.0) is True
    assert _exact_config_value(1, True) is False
    assert _exact_config_value(True, 1) is False
    assert _exact_config_value(20, 20.0) is False


def test_props_off_configs_list_only_one_expected_pid_aircraft_each():
    config = load_experiment_config(CONFIG)
    paths = validate_stage2b_props_off_configs(config)
    expected_uris = {
        "nokov1": "radio://0/80/2M/E7E7E7E701",
        "nokov2": "radio://0/80/2M/E7E7E7E702",
        "nokov3": "radio://0/80/2M/E7E7E7E703",
    }
    assert set(paths) == set(expected_uris)
    for robot_name, path in paths.items():
        content = yaml.safe_load(path.read_text(encoding="utf-8"))
        assert set(content["robots"]) == {robot_name}
        assert content["robots"][robot_name]["enabled"] is True
        assert content["robots"][robot_name]["uri"] == expected_uris[robot_name]
        assert content["robots"][robot_name]["type"] == "cf21_mocap_deck"
        assert content["robots"][robot_name]["initial_position"] == [0.0, 0.0, 0.0]
        logging = content["all"]["firmware_logging"]
        assert logging["enabled"] is True
        assert logging["default_topics"] == {
            "pose": {"frequency": 10},
            "status": {"frequency": 1},
        }
        assert logging["custom_topics"] == {
            "motor_outputs": {
                "frequency": 10,
                "vars": [
                    "motor.m1", "motor.m2", "motor.m3", "motor.m4",
                    "motor.m1req", "motor.m2req", "motor.m3req",
                    "motor.m4req",
                ],
            }
        }
        params = content["all"]["firmware_params"]["stabilizer"]
        assert params == {"estimator": 2, "controller": 1}
        loc_srv = content["all"]["firmware_params"]["locSrv"]
        assert type(loc_srv["extPosStdDev"]) is float
        assert loc_srv == {"extPosStdDev": 0.001, "extQuatStdDev": 0.05}
        assert content["all"]["broadcasts"] == {
            "num_repeats": 15,
            "delay_between_repeats_ms": 1,
        }


def test_props_off_config_mapping_rejects_a_missing_aircraft():
    config = copy.deepcopy(load_experiment_config(CONFIG))
    del config["safety"]["props_off_crazyflies_yaml_files"]["nokov2"]
    with pytest.raises(ValueError, match="exactly nokov1, nokov2, and nokov3"):
        validate_config(config)


def test_config_rejects_generic_server_defaults_or_an_unreviewed_overlay():
    config = copy.deepcopy(load_experiment_config(CONFIG))
    config["safety"]["require_confirmed_arm_before_control"] = False
    with pytest.raises(ValueError, match="confirmed arm"):
        validate_config(config)

    config = copy.deepcopy(load_experiment_config(CONFIG))
    config["safety"]["server_safety_yaml_file"] = "crazyflie/config/server.yaml"
    with pytest.raises(ValueError, match="audited.*stage2b_server_safety.yaml"):
        validate_config(config)


@pytest.mark.parametrize(
    "field,value,match",
    [
        ("release", "2099.99.9", "release must be exactly 2025.09.1"),
        ("revision", "000000000000", "revision must be exactly 6532d3876741"),
    ],
)
def test_config_rejects_any_non_audited_firmware_identity(field, value, match):
    config = copy.deepcopy(load_experiment_config(CONFIG))
    config["firmware_contract"][field] = value
    with pytest.raises(ValueError, match=match):
        validate_config(config)


@pytest.mark.parametrize(
    "field,value,match",
    [
        ("status_msg_documented_mask", 0x00FF, "documented mask must be exactly 0x007f"),
        ("audited_firmware_known_mask", 0xFFFF, "known mask must be exactly 0x07ff"),
    ],
)
def test_config_rejects_any_non_audited_supervisor_mask(field, value, match):
    config = copy.deepcopy(load_experiment_config(CONFIG))
    config["firmware_contract"]["supervisor_info"][field] = value
    with pytest.raises(ValueError, match=match):
        validate_config(config)


def test_config_rejects_changed_audited_extension_bit_mapping():
    config = copy.deepcopy(load_experiment_config(CONFIG))
    config["firmware_contract"]["supervisor_info"]["audited_extension_bits"][
        "crashed"
    ] = 0x0800
    with pytest.raises(ValueError, match="extension bits"):
        validate_config(config)


def test_ros_graph_readiness_requires_selected_topic_and_exact_server_overlay():
    graph = _ready_graph("nokov2")
    assert ros_graph_ready(graph) is True
    graph["topics"]["nokov2"]["type_matches"] = False
    assert ros_graph_ready(graph) is False
    graph["topics"]["nokov2"]["type_matches"] = True
    graph["server_parameters"][
        "safety.require_confirmed_arm_before_control"
    ]["matches"] = False
    assert ros_graph_ready(graph) is False
    graph = _ready_graph("nokov2")
    graph["live_firmware_readback"]["firmware.revision1"]["matches"] = False
    assert ros_graph_ready(graph) is False
    graph["error"] = "graph unavailable"
    assert ros_graph_ready(graph) is False


def test_inspect_ros_graph_requests_complete_ordered_parameter_set(monkeypatch):
    selected_robot = "nokov2"
    state = _install_fake_rclpy(
        monkeypatch,
        values=_valid_graph_parameter_values(selected_robot),
    )

    graph = inspect_ros_graph(load_experiment_config(CONFIG), selected_robot)

    assert "error" not in graph
    assert state["requests"] == [
        _expected_graph_parameter_names(selected_robot)
    ]
    assert state["descriptor_requests"] == state["requests"]
    assert len(state["requests"][0]) == (
        len(EXPECTED_STAGE2B_SERVER_PARAMETERS) + 1 + 7
    )
    assert state["list_requests"] == [
        {"prefixes": ["robots"], "depth": 0}
    ]
    assert all(
        entry["read_only"] is True
        for entry in graph["server_parameters"].values()
    )
    assert graph["robot_inventory"][selected_robot]["read_only"] is True
    assert all(
        entry["read_only"] is True
        for entry in graph["live_firmware_readback"].values()
    )
    assert ros_graph_ready(graph) is True
    assert state["init_calls"] == 1
    assert state["destroy_calls"] == 1
    assert state["shutdown_calls"] == 1


@pytest.mark.parametrize(
    ("value_index", "section", "entry"),
    [
        (0, "server_parameters", "firmware_params.query_all_values_on_connect"),
        (
            lambda: len(EXPECTED_STAGE2B_SERVER_PARAMETERS),
            "robot_inventory",
            "nokov2",
        ),
        (
            lambda: len(EXPECTED_STAGE2B_SERVER_PARAMETERS) + 1,
            "live_firmware_readback",
            "stabilizer.controller",
        ),
    ],
)
def test_inspect_ros_graph_not_set_values_fail_closed(
    monkeypatch, value_index, section, entry
):
    values = _valid_graph_parameter_values("nokov2")
    index = value_index() if callable(value_index) else value_index
    values[index] = _fake_parameter_value(None)
    state = _install_fake_rclpy(monkeypatch, values=values)

    graph = inspect_ros_graph(load_experiment_config(CONFIG), "nokov2")

    if section == "robot_inventory":
        assert graph[section][entry]["isolation_matches"] is False
    else:
        assert graph[section][entry]["present"] is False
    assert ros_graph_ready(graph) is False
    assert state["destroy_calls"] == 1
    assert state["shutdown_calls"] == 1


@pytest.mark.parametrize(
    ("value_index", "replacement", "section", "entry"),
    [
        (
            0,
            _fake_parameter_value(1),
            "server_parameters",
            "firmware_params.query_all_values_on_connect",
        ),
        (
            lambda: len(EXPECTED_STAGE2B_SERVER_PARAMETERS),
            _fake_parameter_value(123),
            "robot_inventory",
            "nokov2",
        ),
        (
            lambda: len(EXPECTED_STAGE2B_SERVER_PARAMETERS) + 1,
            _fake_parameter_value("1"),
            "live_firmware_readback",
            "stabilizer.controller",
        ),
    ],
)
def test_inspect_ros_graph_wrong_parameter_types_fail_closed(
    monkeypatch, value_index, replacement, section, entry
):
    values = _valid_graph_parameter_values("nokov2")
    index = value_index() if callable(value_index) else value_index
    values[index] = replacement
    state = _install_fake_rclpy(monkeypatch, values=values)

    graph = inspect_ros_graph(load_experiment_config(CONFIG), "nokov2")

    assert graph[section][entry].get("matches", False) is False or graph[
        section
    ][entry].get("isolation_matches", False) is False
    assert ros_graph_ready(graph) is False
    assert state["destroy_calls"] == 1
    assert state["shutdown_calls"] == 1


def test_inspect_ros_graph_short_parameter_response_fails_closed(monkeypatch):
    values = _valid_graph_parameter_values("nokov2")[:-1]
    state = _install_fake_rclpy(monkeypatch, values=values)

    graph = inspect_ros_graph(load_experiment_config(CONFIG), "nokov2")

    assert "incomplete parameter response" in graph["error"]
    assert ros_graph_ready(graph) is False
    assert state["destroy_calls"] == 1
    assert state["shutdown_calls"] == 1


def test_inspect_ros_graph_unavailable_parameter_service_fails_closed(monkeypatch):
    state = _install_fake_rclpy(
        monkeypatch,
        values=_valid_graph_parameter_values("nokov2"),
        service_available=False,
    )

    graph = inspect_ros_graph(load_experiment_config(CONFIG), "nokov2")

    assert "get_parameters is unavailable" in graph["error"]
    assert state["requests"] == []
    assert ros_graph_ready(graph) is False
    assert state["destroy_calls"] == 1
    assert state["shutdown_calls"] == 1


def test_inspect_ros_graph_unavailable_descriptor_service_fails_closed(monkeypatch):
    state = _install_fake_rclpy(
        monkeypatch,
        values=_valid_graph_parameter_values("nokov2"),
        descriptor_service_available=False,
    )

    graph = inspect_ros_graph(load_experiment_config(CONFIG), "nokov2")

    assert "describe_parameters is unavailable" in graph["error"]
    assert state["requests"] == []
    assert state["descriptor_requests"] == []
    assert ros_graph_ready(graph) is False
    assert state["destroy_calls"] == 1
    assert state["shutdown_calls"] == 1


def test_inspect_ros_graph_unavailable_list_service_fails_closed(monkeypatch):
    state = _install_fake_rclpy(
        monkeypatch,
        values=_valid_graph_parameter_values("nokov2"),
        list_service_available=False,
    )

    graph = inspect_ros_graph(load_experiment_config(CONFIG), "nokov2")

    assert "list_parameters is unavailable" in graph["error"]
    assert state["requests"] == []
    assert state["list_requests"] == []
    assert ros_graph_ready(graph) is False


def test_inspect_ros_graph_list_future_timeout_fails_closed(monkeypatch):
    state = _install_fake_rclpy(
        monkeypatch,
        values=_valid_graph_parameter_values("nokov2"),
        list_future_done=False,
    )

    graph = inspect_ros_graph(load_experiment_config(CONFIG), "nokov2")

    assert "timed out listing" in graph["error"]
    assert ros_graph_ready(graph) is False
    assert state["list_requests"]


@pytest.mark.parametrize(
    "listed_names",
    (
        ["robots.nokov2.initial_position"],
        [
            "robots.nokov2.uri",
            "robots.nokov2.initial_position",
            "robots.nokov1.uri",
        ],
    ),
)
def test_inspect_ros_graph_declared_uri_inventory_must_be_selected_only(
    monkeypatch, listed_names
):
    _install_fake_rclpy(
        monkeypatch,
        values=_valid_graph_parameter_values("nokov2"),
        listed_names=listed_names,
    )

    graph = inspect_ros_graph(load_experiment_config(CONFIG), "nokov2")

    assert "error" not in graph
    assert ros_graph_ready(graph) is False


def test_inspect_ros_graph_parameter_future_timeout_fails_closed(monkeypatch):
    state = _install_fake_rclpy(
        monkeypatch,
        values=_valid_graph_parameter_values("nokov2"),
        future_done=False,
    )

    graph = inspect_ros_graph(load_experiment_config(CONFIG), "nokov2")

    assert "timed out reading" in graph["error"]
    assert ros_graph_ready(graph) is False
    assert state["destroy_calls"] == 1
    assert state["shutdown_calls"] == 1


def test_inspect_ros_graph_descriptor_future_timeout_fails_closed(monkeypatch):
    state = _install_fake_rclpy(
        monkeypatch,
        values=_valid_graph_parameter_values("nokov2"),
        descriptor_future_done=False,
    )

    graph = inspect_ros_graph(load_experiment_config(CONFIG), "nokov2")

    assert "timed out reading /crazyflie_server parameter descriptors" in graph[
        "error"
    ]
    assert ros_graph_ready(graph) is False
    assert state["destroy_calls"] == 1
    assert state["shutdown_calls"] == 1


def test_inspect_ros_graph_parameter_future_exception_fails_closed(monkeypatch):
    state = _install_fake_rclpy(
        monkeypatch,
        values=_valid_graph_parameter_values("nokov2"),
        future_result_exception=RuntimeError("fake get_parameters failure"),
    )

    graph = inspect_ros_graph(load_experiment_config(CONFIG), "nokov2")

    assert "fake get_parameters failure" in graph["error"]
    assert ros_graph_ready(graph) is False
    assert state["destroy_calls"] == 1
    assert state["shutdown_calls"] == 1


def test_inspect_ros_graph_descriptor_future_exception_fails_closed(monkeypatch):
    state = _install_fake_rclpy(
        monkeypatch,
        values=_valid_graph_parameter_values("nokov2"),
        descriptor_future_result_exception=RuntimeError(
            "fake describe_parameters failure"
        ),
    )

    graph = inspect_ros_graph(load_experiment_config(CONFIG), "nokov2")

    assert "fake describe_parameters failure" in graph["error"]
    assert ros_graph_ready(graph) is False
    assert state["destroy_calls"] == 1
    assert state["shutdown_calls"] == 1


def test_inspect_ros_graph_short_descriptor_response_fails_closed(monkeypatch):
    descriptors = _valid_graph_parameter_descriptors("nokov2")[:-1]
    state = _install_fake_rclpy(
        monkeypatch,
        values=_valid_graph_parameter_values("nokov2"),
        descriptors=descriptors,
    )

    graph = inspect_ros_graph(load_experiment_config(CONFIG), "nokov2")

    assert "incomplete parameter descriptor response" in graph["error"]
    assert ros_graph_ready(graph) is False
    assert state["destroy_calls"] == 1
    assert state["shutdown_calls"] == 1


@pytest.mark.parametrize(
    ("descriptor_index", "section", "entry"),
    [
        (0, "server_parameters", "firmware_params.query_all_values_on_connect"),
        (
            lambda: len(EXPECTED_STAGE2B_SERVER_PARAMETERS),
            "robot_inventory",
            "nokov2",
        ),
        (
            lambda: len(EXPECTED_STAGE2B_SERVER_PARAMETERS) + 1,
            "live_firmware_readback",
            "stabilizer.controller",
        ),
    ],
)
def test_inspect_ros_graph_required_mutable_descriptor_fails_closed(
    monkeypatch, descriptor_index, section, entry
):
    descriptors = _valid_graph_parameter_descriptors("nokov2")
    index = descriptor_index() if callable(descriptor_index) else descriptor_index
    descriptors[index] = _FakeParameterDescriptor(read_only=False)
    state = _install_fake_rclpy(
        monkeypatch,
        values=_valid_graph_parameter_values("nokov2"),
        descriptors=descriptors,
    )

    graph = inspect_ros_graph(load_experiment_config(CONFIG), "nokov2")

    assert "error" not in graph
    assert graph[section][entry]["read_only"] is False
    assert ros_graph_ready(graph) is False
    assert state["descriptor_requests"] == state["requests"]


@pytest.mark.parametrize(
    ("section", "entry", "field", "replacement"),
    [
        ("topics", "nokov2", "types", ["std_msgs/msg/String"]),
        (
            "server_parameters",
            "safety.stop_ack_timeout_ms",
            "parameter",
            "safety.arming_response_timeout_ms",
        ),
        (
            "server_parameters",
            "safety.stop_ack_timeout_ms",
            "expected",
            999,
        ),
        (
            "server_parameters",
            "safety.stop_ack_timeout_ms",
            "value",
            999,
        ),
        (
            "server_parameters",
            "safety.stop_ack_timeout_ms",
            "read_only",
            False,
        ),
        (
            "robot_inventory",
            "nokov2",
            "read_only",
            False,
        ),
        (
            "live_firmware_readback",
            "firmware.revision1",
            "parameter",
            "nokov2.params.firmware.revision0",
        ),
        (
            "live_firmware_readback",
            "firmware.revision1",
            "expected",
            0,
        ),
        (
            "live_firmware_readback",
            "firmware.revision1",
            "value",
            0,
        ),
        (
            "live_firmware_readback",
            "firmware.revision1",
            "read_only",
            False,
        ),
    ],
)
def test_ros_graph_readiness_recomputes_evidence_instead_of_trusting_flags(
    section, entry, field, replacement
):
    graph = _ready_graph("nokov2")
    graph[section][entry][field] = replacement
    assert ros_graph_ready(graph) is False


def test_ros_graph_readiness_rejects_extra_missing_or_wrong_uri_connection():
    graph = _ready_graph("nokov2")
    graph["robot_inventory"]["nokov1"].update({
        "present": True,
        "uri": "radio://0/80/2M/E7E7E7E701",
        "isolation_matches": False,
    })
    assert ros_graph_ready(graph) is False

    graph = _ready_graph("nokov2")
    graph["robot_inventory"]["nokov2"]["uri"] = (
        "radio://0/80/2M/E7E7E7E799"
    )
    assert ros_graph_ready(graph) is False

    graph = _ready_graph("nokov2")
    graph["robot_inventory"]["nokov2"].update({
        "present": False,
        "uri": None,
        "isolation_matches": False,
    })
    assert ros_graph_ready(graph) is False


def test_graph_topic_selection_is_single_robot_and_missing_selected_fails():
    config = load_experiment_config(CONFIG)
    assert selected_full_state_topics(config, "nokov2") == {
        "nokov2": "/nokov2/cmd_full_state"
    }
    broken = copy.deepcopy(config)
    del broken["topics"]["cmd_full_state"]["nokov2"]
    with pytest.raises(ValueError, match="no cmd_full_state topic.*nokov2"):
        selected_full_state_topics(broken, "nokov2")

    graph = {
        "attempted": True,
        "topics": {},
        "server_parameters": {
            name: {"present": True, "matches": True}
            for name in EXPECTED_STAGE2B_SERVER_PARAMETERS
        },
    }
    assert ros_graph_ready(graph) is False


def test_live_rosbag_manifest_contract_checks_ids_topics_pid_and_directory(tmp_path):
    bag_path = tmp_path / "rosbag2"
    bag_path.mkdir()
    manifest = {
        "experiment_id": "stage2b_001",
        "trial_id": "B001",
        "state": "recording",
        "ready_for_flight": True,
        "topics": ["/poses", "/nokov1/cmd_full_state"],
        "process_pid": os.getpid(),
        "bag_path": str(bag_path),
    }
    report = validate_recording_manifest(
        manifest,
        experiment_id="stage2b_001",
        trial_id="B001",
        required_topics=["/poses", "/nokov1/cmd_full_state"],
    )
    assert report["passed"] is True

    manifest["trial_id"] = "B002"
    manifest["ready_for_flight"] = False
    report = validate_recording_manifest(
        manifest,
        experiment_id="stage2b_001",
        trial_id="B001",
        required_topics=["/poses", "/nokov1/cmd_full_state", "/nokov1/status"],
    )
    assert report["passed"] is False
    assert any("trial_id mismatch" in item for item in report["failures"])
    assert any("required topics" in item for item in report["failures"])
