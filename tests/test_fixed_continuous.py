from pathlib import Path

import numpy as np
import pytest
import yaml

from sins_feas.fixed_continuous import (
    DURATIONS,
    _actual_inputs,
    error_variants,
    load_fixed_config,
    resolved_matrix,
)
from sins_feas.study_model import fixed_continuous_truth
from sins_feas.trajectory import G0


def _config():
    return load_fixed_config("configs/fixed_continuous.yaml")[0]


def _velocity(mode):
    return _config()["navigation"]["alignment_initial_velocity_enu_mps"][mode]


def test_fixed_config_rejects_every_stochastic_field(tmp_path):
    base = yaml.safe_load(Path("configs/fixed_continuous.yaml").read_text())
    for field in ("seed", "random_noise", "markov_tau", "random_delay", "flexure_sigma",
                  "monte_carlo_runs"):
        cfg = yaml.safe_load(yaml.safe_dump(base))
        cfg[field] = 1
        path = tmp_path / f"{field}.yaml"
        path.write_text(yaml.safe_dump(cfg))
        with pytest.raises(ValueError, match="stochastic"):
            load_fixed_config(path)


def test_matrix_has_exactly_zero_and_all_max_without_axis_case_names():
    cfg = _config()
    matrix = resolved_matrix(cfg)
    assert len(matrix) == 24
    assert {case["alignment_mode"] for case in matrix} == set(cfg["alignment_modes"])
    assert {case["navigation_mode"] for case in matrix} == {"sins", "integrated"}
    for mode in cfg["alignment_modes"]:
        variants = error_variants(cfg, mode)
        assert [variant["id"] for variant in variants] == ["zero", "all_max"]
    assert all(
        token not in case["case_id"]
        for case in matrix
        for token in ("_x_", "_y_", "_z_", "_pos", "_neg")
    )


@pytest.mark.parametrize(
    "mode,duration",
    [
        ("all_external", 0.005),
        ("yaw_external", 180),
        ("coarse", 60),
        ("coarse_fine", 180),
        ("external_fine", 120),
    ],
)
def test_stationary_alignment_modes_have_zero_velocity_and_no_position_drift(mode, duration):
    _, truth, stages = fixed_continuous_truth(
        hz=200,
        alignment_mode=mode,
        alignment_duration_s=duration,
        latitude_deg=30,
        longitude_deg=120,
        altitude_m=9000,
        initial_velocity_enu_mps=_velocity(mode),
    )
    alignment = truth[: round(duration * 200)]
    assert np.array_equal(alignment[:, 3:6], np.zeros_like(alignment[:, 3:6]))
    assert np.all(alignment[:, 6:9] == alignment[0, 6:9])
    assert stages["alignment_motion_assumption"] == "stationary_base"
    assert stages["alignment_boundary_velocity_enu_mps"] == [0.0, 0.0, 0.0]
    assert truth[-1, 3:6] == pytest.approx([0.0, 0.0, 0.0], abs=1e-10)


@pytest.mark.parametrize("bad", ([1, 0, 0], [0, 1, 0], [0, 0, 1]))
def test_fixed_config_rejects_nonzero_stationary_alignment_velocity(tmp_path, bad):
    base = yaml.safe_load(Path("configs/fixed_continuous.yaml").read_text())
    base["navigation"]["alignment_initial_velocity_enu_mps"]["coarse"] = bad
    path = tmp_path / "bad_velocity.yaml"
    path.write_text(yaml.safe_dump(base))
    with pytest.raises(ValueError, match="initial velocity for coarse must be"):
        load_fixed_config(path)


def test_fixed_config_requires_exact_velocity_keys_and_finite_three_vectors(tmp_path):
    base = yaml.safe_load(Path("configs/fixed_continuous.yaml").read_text())
    del base["navigation"]["alignment_initial_velocity_enu_mps"]["coarse"]
    path = tmp_path / "missing_mode.yaml"
    path.write_text(yaml.safe_dump(base))
    with pytest.raises(ValueError, match="must contain exactly"):
        load_fixed_config(path)

    base = yaml.safe_load(Path("configs/fixed_continuous.yaml").read_text())
    base["navigation"]["alignment_initial_velocity_enu_mps"]["coarse"] = [0, float("nan"), 0]
    path = tmp_path / "nonfinite.yaml"
    path.write_text(yaml.safe_dump(base))
    with pytest.raises(ValueError, match="finite ENU three-vector"):
        load_fixed_config(path)


def test_alignment_navigation_boundary_is_continuous_and_within_motion_limits():
    for mode in _config()["alignment_modes"]:
        duration = float(_config()["durations"][DURATIONS[mode]])
        _, truth, _ = fixed_continuous_truth(
            hz=200,
            alignment_mode=mode,
            alignment_duration_s=duration,
            latitude_deg=30,
            longitude_deg=120,
            altitude_m=9000,
            initial_velocity_enu_mps=_velocity(mode),
        )
        boundary = round(duration * 200)
        assert np.linalg.norm(truth[boundary, 3:6] - truth[boundary - 1, 3:6]) <= 15 * G0 / 200
        assert np.linalg.norm(truth[boundary, :3] - truth[boundary - 1, :3]) <= np.radians(180) / 200
        assert np.linalg.norm(truth[boundary, 6:9] - truth[boundary - 1, 6:9]) < 1.0


def test_long_truth_has_exact_transfer_and_navigation_boundaries():
    imu, truth, stages = fixed_continuous_truth(
        hz=200, alignment_mode="transfer", alignment_duration_s=180,
        latitude_deg=30, longitude_deg=120, altitude_m=9000,
        initial_velocity_enu_mps=_velocity("transfer"),
    )
    assert len(imu) == len(truth) == 480 * 200
    assert stages["transfer"] == [[0, 40, "uniform"], [40, 50, "+1g"],
                                  [50, 60, "-1g"], [60, 80, "uniform"],
                                  [80, 100, "wing_rock"], [100, 180, "uniform"]]
    index = lambda seconds: round(seconds * 200) - 1
    assert truth[index(40), 4] == pytest.approx(90.0)
    assert truth[index(50), 4] == pytest.approx(90 + 10 * G0)
    assert truth[index(60), 4] == pytest.approx(90.0)
    assert np.max(np.abs(np.degrees(truth[: 180 * 200, 1]))) == pytest.approx(10.0)
    nav0 = 180 * 200 - 1
    assert truth[nav0 + index(10) + 1, 4] == pytest.approx(90 + 100 * G0)
    assert truth[-1, 4] == pytest.approx(90.0)
    assert truth[nav0 + index(40) + 1, 8] - truth[nav0, 8] == pytest.approx(10_000)
    assert truth[nav0 + index(290) + 1, 8] == pytest.approx(truth[nav0, 8])
    assert truth[nav0 + 1, 8] == pytest.approx(truth[nav0, 8])


def test_fixed_injection_applies_all_three_axis_maxima_and_no_rng(monkeypatch):
    cfg = _config()
    cfg["sampling"]["imu_hz"] = 20
    ideal, truth, _ = fixed_continuous_truth(
        hz=20, alignment_mode="coarse", alignment_duration_s=1,
        latitude_deg=30, longitude_deg=120, altitude_m=9000,
        initial_velocity_enu_mps=_velocity("coarse"),
    )
    monkeypatch.setattr(np.random, "default_rng", lambda *args, **kwargs: pytest.fail("RNG created"))
    case = {"fixed_error": error_variants(cfg, "coarse")[1]}
    actual, _, _, metadata = _actual_inputs(ideal, truth, case, cfg)
    gyro = np.radians(np.array([0.1] * 3)) / 3600 / 20
    accel = np.array([30e-6 * G0 / 20] * 3)
    assert np.allclose(actual[:, :3] - ideal[:, :3], gyro, rtol=0, atol=1e-16)
    assert np.allclose(actual[:, 3:6] - ideal[:, 3:6], accel, rtol=0, atol=1e-15)
    assert metadata["rng_created"] is False


def test_navigation_acceleration_stays_inside_fifteen_g_range():
    _, truth, _ = fixed_continuous_truth(
        hz=200, alignment_mode="coarse", alignment_duration_s=60,
        latitude_deg=30, longitude_deg=120, altitude_m=9000,
        initial_velocity_enu_mps=_velocity("coarse"),
    )
    acceleration = np.diff(truth[:, 3:6], axis=0) * 200
    assert np.max(np.linalg.norm(acceleration, axis=1)) <= 15 * G0


def test_same_fixed_configuration_reproduces_identical_inputs():
    cfg = _config()
    ideal, truth, _ = fixed_continuous_truth(
        hz=20, alignment_mode="transfer", alignment_duration_s=180,
        latitude_deg=30, longitude_deg=120, altitude_m=9000,
        initial_velocity_enu_mps=_velocity("transfer"),
    )
    cfg["sampling"]["imu_hz"] = 20
    case = {"fixed_error": error_variants(cfg, "transfer")[1]}
    first = _actual_inputs(ideal, truth, case, cfg)
    second = _actual_inputs(ideal, truth, case, cfg)
    for left, right in zip(first[:3], second[:3]):
        assert np.array_equal(left, right)
    assert first[3] == second[3]
