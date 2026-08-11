import importlib.util
from pathlib import Path


REPO = Path(__file__).resolve().parents[3]
LAUNCH_FILE = REPO / "crazyflie" / "launch" / "launch.py"
STAGE2B_OVERLAY = (
    REPO / "crazyflie_transport" / "config" / "stage2b_server_safety.yaml"
)


def _load_launch_module():
    spec = importlib.util.spec_from_file_location(
        "stage2b_tested_crazyflie_launch", LAUNCH_FILE
    )
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_launch_loads_stage2b_overlay_as_an_explicit_final_parameter_dict():
    module = _load_launch_module()
    params = module.load_server_safety_params(str(STAGE2B_OVERLAY))
    assert params["firmware_params"] == {
        "query_all_values_on_connect": True,
        "lock_runtime_updates_on_connect": True,
    }
    assert params["safety"] == {
            "stop_ack_timeout_ms": 250,
            "arming_response_timeout_ms": 250,
            "full_state_ack_timeout_ms": 20,
            "stop_disarm_max_attempts": 3,
        "enable_broadcast_control": False,
        "latch_low_level_stop_until_restart": True,
        "require_stop_latch_before_notify": True,
            "require_confirmed_arm_before_control": True,
            "require_exact_full_state_ack": True,
        "use_unicast_external_pose": False,
    }
    source = LAUNCH_FILE.read_text(encoding="utf-8")
    assert "DeclareLaunchArgument('server_safety_yaml_file', default_value='')" in source
    assert "server_params.append(load_server_safety_params(server_safety_yaml))" in source
    assert source.index("server_params = [crazyflies") < source.index(
        "server_params.append(load_server_safety_params(server_safety_yaml))"
    )
    assert "server_safety_yaml_file is supported only with backend:=cpp" in source


def test_launch_rejects_an_overlay_without_the_server_parameter_root(tmp_path):
    module = _load_launch_module()
    invalid = tmp_path / "invalid.yaml"
    invalid.write_text("safety: {}\n", encoding="utf-8")
    try:
        module.load_server_safety_params(str(invalid))
    except RuntimeError as error:
        assert "/crazyflie_server/ros__parameters" in str(error)
    else:
        raise AssertionError("invalid launch overlay schema was accepted")
