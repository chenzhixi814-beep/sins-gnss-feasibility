from pathlib import Path

import numpy as np
import pytest
import yaml

from sins_feas.fixed_continuous import (
    _actual_inputs,
    error_variants,
    load_fixed_config,
    resolved_matrix,
)
from sins_feas.study_model import fixed_continuous_truth
from sins_feas.trajectory import G0


def _config():
    return load_fixed_config("configs/fixed_continuous.yaml")[0]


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


def test_matrix_has_zero_and_signed_single_axis_errors():
    cfg = _config()
    matrix = resolved_matrix(cfg)
    assert {case["alignment_mode"] for case in matrix} == set(cfg["alignment_modes"])
    assert {case["navigation_mode"] for case in matrix} == {"sins", "integrated"}
    for mode in cfg["alignment_modes"]:
        variants = error_variants(cfg, mode)
        assert variants[0]["source"] == "zero"
        for source in ("gyro_bias", "accelerometer_bias"):
            values = [v["value"] for v in variants if v["source"] == source]
            assert len(values) == 6
            assert sum(value > 0 for value in values) == 3
            assert sum(value < 0 for value in values) == 3


def test_long_truth_has_exact_transfer_and_navigation_boundaries():
    imu, truth, stages = fixed_continuous_truth(
        hz=200, alignment_mode="transfer", alignment_duration_s=180,
        latitude_deg=30, longitude_deg=120, altitude_m=9000,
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


def test_fixed_injection_uses_units_axis_sign_and_no_rng(monkeypatch):
    cfg = _config()
    cfg["sampling"]["imu_hz"] = 20
    ideal, truth, _ = fixed_continuous_truth(
        hz=20, alignment_mode="coarse", alignment_duration_s=1,
        latitude_deg=30, longitude_deg=120, altitude_m=9000,
    )
    monkeypatch.setattr(np.random, "default_rng", lambda *args, **kwargs: pytest.fail("RNG created"))
    for source, axis, value, expected in (
        ("gyro_bias", 1, -0.2, np.radians(-0.2) / 3600 / 20),
        ("accelerometer_bias", 2, 60.0, 60e-6 * G0 / 20),
    ):
        case = {"fixed_error": {"source": source, "axis": axis, "value": value,
                                 "unit": "deg/h" if source == "gyro_bias" else "ug"}}
        actual, _, _, metadata = _actual_inputs(ideal, truth, case, cfg)
        delta = actual[:, axis if source == "gyro_bias" else axis + 3] - ideal[:, axis if source == "gyro_bias" else axis + 3]
        assert np.allclose(delta, expected, rtol=0, atol=1e-16)
        untouched = [i for i in range(6) if i != (axis if source == "gyro_bias" else axis + 3)]
        assert np.array_equal(actual[:, untouched], ideal[:, untouched])
        assert metadata["rng_created"] is False


def test_navigation_acceleration_stays_inside_fifteen_g_range():
    _, truth, _ = fixed_continuous_truth(
        hz=200, alignment_mode="coarse", alignment_duration_s=60,
        latitude_deg=30, longitude_deg=120, altitude_m=9000,
    )
    acceleration = np.diff(truth[:, 3:6], axis=0) * 200
    assert np.max(np.linalg.norm(acceleration, axis=1)) <= 15 * G0


def test_same_fixed_configuration_reproduces_identical_inputs():
    cfg = _config()
    ideal, truth, _ = fixed_continuous_truth(
        hz=20, alignment_mode="transfer", alignment_duration_s=180,
        latitude_deg=30, longitude_deg=120, altitude_m=9000,
    )
    cfg["sampling"]["imu_hz"] = 20
    case = {"fixed_error": {"source": "master_delay", "axis": None,
                             "value": 35.0, "unit": "ms"}}
    first = _actual_inputs(ideal, truth, case, cfg)
    second = _actual_inputs(ideal, truth, case, cfg)
    for left, right in zip(first[:3], second[:3]):
        assert np.array_equal(left, right)
    assert first[3] == second[3]
