from __future__ import annotations

import copy
import json
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

from sins_feas.config import load_config, parse_config
from sins_feas.generation import (
    Truth,
    _model_values,
    derive_seed,
    generate_trajectories,
    generate_trial,
    interpolate_avp,
)
from sins_feas.geodesy import blh_to_ecef, enu_to_ecef_matrix
from sins_feas.slave_imu import generate_markov2

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def small():
    config = load_config(ROOT / "configs/simulation.yaml")
    config["trajectories"] = {"maneuver": copy.deepcopy(config["trajectories"]["maneuver"])}
    trajectory = config["trajectories"]["maneuver"]
    trajectory["sampling"]["imu_hz"] = 20
    trajectory["stages"] = [
        {"id": "first", "segments": [{"type": "uniform", "duration_s": 0.2}]},
        {"id": "second", "segments": [{"type": "accelerate", "duration_s": 0.2,
                                         "acceleration_mps2": 1}]},
    ]
    config["instances"] = {"combined": copy.deepcopy(config["instances"]["combined"])}
    instance = config["instances"]["combined"]
    for key in ("Freq_IMU", "Freq_timeupdate"):
        instance["init_params"][key] = 20
    instance["init_params"]["Freq_master_update"] = 10
    instance["init_params"]["Freq_meaupdate"] = 5
    instance["control"]["switches"] = []
    instance["errors"] = {}
    instance["experiments"]["monte_carlo"]["runs"] = 3
    return config


def source(target, unit, axis, typical, models=None):
    return {"enabled": True, "target": target, "unit": unit, "axis": axis,
            "typical": typical, "models": models or []}


def test_strict_loader_and_semantics(small):
    assert parse_config(yaml.safe_dump(small))["version"] == "simulation-config-v2"
    for text in ("a: 1\na: 2", "a: &x [1]\nb: *x", "a: True", "a: .nan"):
        with pytest.raises((ValueError, yaml.YAMLError)):
            parse_config(text)
    bad = copy.deepcopy(small)
    bad["instances"]["combined"]["trajectory"] = "missing"
    with pytest.raises(ValueError, match="unknown trajectory"):
        parse_config(yaml.safe_dump(bad))
    bad = copy.deepcopy(small)
    bad["instances"]["combined"]["errors"]["late"] = source(
        "master.delay", "s", "n", [0], [{"id": "u", "type": "uniform",
                                             "low": [2], "high": [1]}])
    with pytest.raises(ValueError, match="low>high"):
        parse_config(yaml.safe_dump(bad))


def test_stage_axis_and_shared_immutable_truth(small):
    truth = generate_trajectories(small)["maneuver"]
    assert truth.avp.shape == (9, 10)
    np.testing.assert_array_equal(truth.stage_id, [0, 1, 1, 1, 1, 2, 2, 2, 2])
    np.testing.assert_allclose(truth.imu[:, 6], np.arange(1, 9) / 20)
    assert truth.avp[0, 9] == 0
    assert not truth.avp.flags.writeable
    truths = {"maneuver": truth}
    before = truth.avp.copy()
    generate_trial(small, truths, "combined", "zero")
    np.testing.assert_array_equal(truth.avp, before)


def test_typical_target_sum_and_injection_order(small):
    errors = small["instances"]["combined"]["errors"]
    errors["a"] = source("imu.gyro_additive", "deg/h", "n", [3600, 0, 0])
    errors["b"] = source("imu.gyro_additive", "deg/h", "t", [3600, 0, 0])
    errors["mount"] = source("imu.mounting", "arcmin", "n", [60, 0, 0])
    errors["master_velocity"] = source("master.velocity", "m/s", "t", [1, 0, 0])
    errors["gnss_position"] = source("gnss.position", "m", "t", [1, 0, 0])
    truths = generate_trajectories(small)
    trial = generate_trial(small, truths, "combined", "typical")
    zero = generate_trial(small, truths, "combined", "zero")
    np.testing.assert_allclose(trial.target_values["imu.gyro_additive"],
                               np.tile([7200, 0, 0], (9, 1)))
    # Zero trial has no mounting; the additive term is applied after frame transfer.
    assert not np.allclose(trial.imu[0, :3] - zero.imu[0, :3], 0)
    k = np.flatnonzero(trial.master_valid)[0]
    np.testing.assert_allclose(trial.master[k, 3:6] - truths["maneuver"].avp[k + 1, 3:6],
                               [1, 0, 0], atol=1e-10)
    g = np.flatnonzero(trial.gnss_valid)[0]
    original = blh_to_ecef(truths["maneuver"].avp[g + 1, 6:9])
    perturbed = blh_to_ecef(trial.gnss[g, 3:6])
    np.testing.assert_allclose(perturbed - original,
                               enu_to_ecef_matrix(truths["maneuver"].avp[g + 1, 6:9]) @
                               [1, 0, 0], atol=1e-5)


def test_delay_boundary_and_interpolation(small):
    errors = small["instances"]["combined"]["errors"]
    errors["delay"] = source("master.delay", "s", "n", [0.05])
    truths = generate_trajectories(small)
    truth = truths["maneuver"]
    trial = generate_trial(small, truths, "combined", "typical")
    assert trial.master_valid[1]
    np.testing.assert_allclose(trial.master[1, :9], truth.avp[1, :9], atol=1e-9)
    errors["delay"]["typical"] = [0.06]
    trial = generate_trial(small, truths, "combined", "typical")
    assert trial.master_valid[1]
    np.testing.assert_allclose(trial.master[1, :9], interpolate_avp(truth, 0.04))
    errors["delay"]["typical"] = [0.2]
    trial = generate_trial(small, truths, "combined", "typical")
    assert not trial.master_valid[1]
    assert np.isnan(trial.master[1]).all()
    assert trial.gnss_valid[3]


def test_attitude_slerp_uses_short_arc():
    avp = np.array([[0, 0, np.radians(179), 0, 0, 0, 0.5, 1.0, 100, 0],
                    [0, 0, np.radians(-179), 0, 0, 0, 0.5, 1.0, 100, 1]])
    truth = Truth("wrap", 1, np.array([[0, 0, 0, 0, 0, 0, 1.0]]), avp,
                  np.array([0, 1]), np.array([0, 1]), ("one",))
    middle = interpolate_avp(truth, 0.5)
    assert middle is not None
    assert abs(abs(middle[2]) - np.pi) < 1e-10
    np.testing.assert_allclose(middle[6:9], avp[0, 6:9], atol=1e-8)


def test_markov2_process_matches_existing_psins_helper():
    model = {"type": "markov2", "mean": [0, 0, 0], "sigma": [2, 0, 0],
             "correlation_s": [0.5, 0.5, 0.5]}
    values, rates = _model_values(model, "imu.flexure", "t", 8, 0.1, [7, 8, 9])
    expected, expected_rate = generate_markov2(np.array([2, 0, 0]),
                                               np.array([0.5, 0.5, 0.5]), 0.1, 8, seed=7)
    np.testing.assert_allclose(values[:, 0], expected[:, 0])
    np.testing.assert_allclose(rates[:, 0], expected_rate[:, 0])


def test_mc_seed_independent_of_source_order_and_n_correlation(small):
    errors = small["instances"]["combined"]["errors"]
    errors["repeat"] = source("imu.gyro_additive", "deg/h", "n", [0, 0, 0], [
        {"id": "walk", "type": "markov1", "mean": [0, 0, 0], "sigma": [1, 1, 1],
         "correlation_trials": [2, 2, 2]}])
    errors["noise"] = source("imu.gyro_additive", "deg/h", "t", [0, 0, 0], [
        {"id": "white", "type": "white_psd", "psd": [1e-10] * 3,
         "psd_unit": "rad^2/s"}])
    truths = generate_trajectories(small)
    one = generate_trial(small, truths, "combined", "monte_carlo", 2)
    reordered = copy.deepcopy(small)
    reordered["instances"]["combined"]["errors"] = dict(reversed(list(errors.items())))
    two = generate_trial(reordered, truths, "combined", "monte_carlo", 2)
    np.testing.assert_array_equal(one.imu, two.imu)
    assert one.seeds == two.seeds
    first = generate_trial(small, truths, "combined", "monte_carlo", 1)
    assert first.n_models["repeat/walk"] != one.n_models["repeat/walk"]
    assert derive_seed(1, "a", "b", "c", 0, "t", 1) == derive_seed(
        1, "a", "b", "c", 0, "t", 1)


def test_mc_model_source_target_sum_and_psd_units(small):
    errors = small["instances"]["combined"]["errors"]
    errors["one"] = source("imu.gyro_additive", "deg/h", "n", [99, 0, 0], [
        {"id": "fixed", "type": "gaussian", "mean": [1, 0, 0], "sigma": [0, 0, 0]},
        {"id": "bounded", "type": "uniform", "low": [2, 0, 0], "high": [2, 0, 0]}])
    errors["two"] = source("imu.gyro_additive", "deg/h", "n", [99, 0, 0], [
        {"id": "fixed", "type": "gaussian", "mean": [4, 0, 0], "sigma": [0, 0, 0]}])
    trial = generate_trial(small, generate_trajectories(small), "combined", "monte_carlo")
    assert trial.n_models["one/fixed"] == [1, 0, 0]
    assert trial.n_sources["one"] == [3, 0, 0]
    assert trial.n_targets["imu.gyro_additive"] == [7, 0, 0]
    np.testing.assert_allclose(trial.target_values["imu.gyro_additive"],
                               np.tile([7, 0, 0], (9, 1)))
    ideal = trial.truth.imu
    np.testing.assert_allclose(trial.imu[:, 0] - ideal[:, 0],
                               np.full(8, 7 * np.pi / 180 / 3600 / 20))

    errors.clear()
    errors["white"] = source("imu.gyro_additive", "deg/h", "t", [0, 0, 0], [
        {"id": "psd", "type": "white_psd", "psd": [1e-10, 0, 0],
         "psd_unit": "rad^2/s"}])
    trial = generate_trial(small, generate_trajectories(small), "combined", "monte_carlo")
    seed = trial.seeds["white/psd/t/0/1"]
    z = np.random.default_rng(seed).standard_normal(9)
    expected = np.sqrt(1e-10 / 20) * z[1:]
    np.testing.assert_allclose(trial.imu[:, 0] - trial.truth.imu[:, 0], expected)


def test_cli_complete_artifact(small, tmp_path):
    path = tmp_path / "small.yaml"
    path.write_text(yaml.safe_dump(small), encoding="utf-8")
    result = subprocess.run([sys.executable, "-m", "sins_feas", "generate", str(path),
                             "--output-root", str(tmp_path / "runs"), "--experiment", "zero"],
                            check=True, capture_output=True, text=True)
    directory = Path(result.stdout.strip())
    metadata = json.loads((directory / "manifest.json").read_text())
    assert metadata["status"] == "complete"
    assert len(metadata["trials"]) == 1
    record = json.loads((directory / metadata["trials"][0]["manifest"]).read_text())
    assert record["imu_samples"] == 8
    assert record["gnss_valid"] == 2
    with np.load(directory / record["file"]) as arrays:
        assert arrays["imu"].shape == (8, 7)
        assert arrays["error_imu_gyro_additive"].shape == (9, 3)
        assert arrays["master_valid"].sum() == 4


def test_failure_record_and_cli_artifact(small, tmp_path):
    errors = small["instances"]["combined"]["errors"]
    errors["delay"] = source("master.delay", "s", "n", [0], [
        {"id": "negative", "type": "gaussian", "mean": [-1], "sigma": [0]}])
    config_path = tmp_path / "small.yaml"
    config_path.write_text(yaml.safe_dump(small), encoding="utf-8")
    result = subprocess.run([sys.executable, "-m", "sins_feas", "generate", str(config_path),
                             "--output-root", str(tmp_path / "runs"), "--instance", "combined",
                             "--experiment", "monte_carlo", "--mc-runs", "2",
                             "--run-name", "case"], check=True, capture_output=True, text=True)
    directory = Path(result.stdout.strip())
    manifest = json.loads((directory / "manifest.json").read_text())
    assert manifest["status"] == "complete_with_failures"
    assert len(manifest["trials"]) == 2
    record = json.loads((directory / "combined_monte_carlo_0001.json").read_text())
    assert record["status"] == "failed"
    assert "negative master.delay" in record["error"]
    assert record["seeds"]
    assert record["n_models"]["delay/negative"] == [-1]
    with np.load(directory / "truth_maneuver.npz") as data:
        assert len(data["avp"]) == 9
    repeat = subprocess.run([sys.executable, "-m", "sins_feas", "generate", str(config_path),
                             "--output-root", str(tmp_path / "runs"), "--run-name", "case"],
                            capture_output=True, text=True, check=False)
    assert repeat.returncode != 0
