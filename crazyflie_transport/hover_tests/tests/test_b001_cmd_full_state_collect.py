from pathlib import Path

from hover_tests.identification.b001_cmd_full_state_collect import (
    DEFAULT_CONFIG,
    dry_run,
    build_landing_descent_profile,
    load_config,
    next_available_output_dir,
    profile_from_config,
    reference_at_monotonic_elapsed,
    _status_age_s,
)
from hover_tests.identification.full_state_reference import generate_reference


def test_b004_profile_is_single_axis_positive_nominal_displacement():
    config = load_config(DEFAULT_CONFIG)
    trajectory = generate_reference(profile_from_config(config))
    assert len(trajectory) == 451
    assert trajectory.duration_s == 9.0
    assert trajectory[-1].position == (0.25, 0.0, 0.0)
    assert max(abs(sample.velocity[1]) + abs(sample.velocity[2]) for sample in trajectory) == 0.0


def test_b001_dry_run_writes_reference_without_ros(tmp_path: Path):
    config = load_config(DEFAULT_CONFIG)
    output = tmp_path / "B004"
    dry_run(config, output, "nokov1")
    assert (output / "reference.csv").is_file()
    assert '"sample_count": 451' in (output / "dry_run_summary.json").read_text()


def test_existing_default_trial_directory_gets_a_new_timestamped_sibling(tmp_path: Path):
    base = tmp_path / "B004"
    base.mkdir()
    candidate = next_available_output_dir(base)
    assert candidate.parent == base.parent
    assert candidate.name.startswith("B004_")
    assert not candidate.exists()


def test_live_reference_uses_actual_monotonic_elapsed_time():
    config = load_config(DEFAULT_CONFIG)
    trajectory = generate_reference(profile_from_config(config))
    elapsed = 3.517  # deliberately off the scheduled 50 Hz grid
    sample = reference_at_monotonic_elapsed(
        trajectory, elapsed, stream_sequence=123, previous_elapsed_s=3.496
    )
    analytic = trajectory.sample_at(elapsed)
    assert sample.stream_sequence == 123
    assert sample.time_s == elapsed
    assert abs(sample.reference_dt_s - 0.021) < 1.0e-12
    assert sample.position == analytic.position
    assert sample.velocity == analytic.velocity
    assert sample.acceleration == analytic.acceleration


def test_b001_config_has_the_recorder_firmware_metadata_contract():
    logging = load_config(DEFAULT_CONFIG)["firmware_reference_logging"]
    assert logging["enabled"] is False
    assert logging["verified_fields"] == []
    assert logging["verified_toc_file"].endswith("log2152754141.csv")


def test_status_age_uses_the_crazyswarm_status_header_fields():
    status = {"timestamp_sec": 10, "timestamp_nsec": 250_000_000}
    assert _status_age_s(status, 11.0) == 0.75


def test_low_level_landing_descent_reaches_handoff_height_with_configured_limits():
    config = load_config(DEFAULT_CONFIG)
    profile = build_landing_descent_profile(
        config,
        (0.1, -0.1, 0.50),
        (0.0, 0.0, 0.0, 1.0),
        config["vehicle"]["full_state_handoff_height_m"],
    )
    assert profile is not None
    assert profile.sample(profile.duration_s).position == (0.1, -0.1, 0.15)
    assert config["vehicle"]["land_height_m"] == 0.05
    assert profile.peak_speed_mps <= config["landing_descent"]["max_speed_mps"]
    assert profile.peak_accel_mps2 <= config["landing_descent"]["max_accel_mps2"]
