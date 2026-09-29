from __future__ import annotations

import copy
import hashlib
import json
import re
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml
from jsonschema import ValidationError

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
from sins_feas.observation_plots import (
    PLOT_LABELS,
    observation_series,
    render_observation_browser,
)
from sins_feas.slave_imu import generate_markov2
from sins_feas.truth_plots import (
    _stage_boundaries,
    enu_displacement,
    imu_rates,
    render_truth_browser,
    render_truth_plot,
)

ROOT = Path(__file__).resolve().parents[1]


def source_yaml(config):
    source_config = copy.deepcopy(config)
    for trajectory in source_config["trajectories"].values():
        initial = trajectory["initial"]
        initial["speed_mps"] = float(np.linalg.norm(initial.pop("velocity_enu_mps")))
    for instance in source_config["instances"].values():
        avp = instance["initial_input"]["avp"]
        if avp["source"] == "explicit":
            initial = avp["value"]
            initial["speed_mps"] = float(np.linalg.norm(initial.pop("velocity_enu_mps")))
    return yaml.safe_dump(source_config)


def test_initial_speed_magnitude_resolves_to_enu_before_generation():
    config = yaml.safe_load((ROOT / "configs/simulation.yaml").read_text(encoding="utf-8"))
    initial = config["trajectories"]["maneuver"]["initial"]
    initial["attitude_deg"] = [20, 30, 100]
    initial["speed_mps"] = 90
    explicit = config["instances"]["combined"]["initial_input"]["avp"]
    explicit["source"] = "explicit"
    explicit["value"] = copy.deepcopy(initial)
    resolved = parse_config(yaml.safe_dump(config))["trajectories"]["maneuver"]["initial"]
    pitch, yaw = np.radians([20, 100])
    np.testing.assert_allclose(resolved["velocity_enu_mps"], [
        -90 * np.cos(pitch) * np.sin(yaw),
        90 * np.cos(pitch) * np.cos(yaw),
        90 * np.sin(pitch),
    ])
    assert "speed_mps" not in resolved
    normalized = parse_config(yaml.safe_dump(config))
    np.testing.assert_allclose(
        normalized["instances"]["combined"]["initial_input"]["avp"]["value"][
            "velocity_enu_mps"
        ], resolved["velocity_enu_mps"],
    )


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
            "typical": typical, "models": models or [], "activation": {"mode": "full"}}


def test_strict_loader_and_semantics(small):
    assert parse_config(source_yaml(small))["version"] == "simulation-config-v2"
    for text in ("a: 1\na: 2", "a: &x [1]\nb: *x", "a: True", "a: .nan"):
        with pytest.raises((ValueError, yaml.YAMLError)):
            parse_config(text)
    bad = copy.deepcopy(small)
    bad["instances"]["combined"]["trajectory"] = "missing"
    with pytest.raises(ValueError, match="unknown trajectory"):
        parse_config(source_yaml(bad))
    bad = copy.deepcopy(small)
    bad["instances"]["combined"]["errors"]["late"] = source(
        "master.delay", "s", "n", [0], [{"id": "u", "type": "uniform",
                                             "low": [2], "high": [1]}])
    with pytest.raises(ValueError, match="low>high"):
        parse_config(source_yaml(bad))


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


def test_activation_stage_interval_and_n_value_scope(small):
    small["instances"]["combined"]["init_params"]["AlignMode"] = "transfer"
    errors = small["instances"]["combined"]["errors"]
    errors["bias"] = source("imu.gyro_additive", "deg/h", "n", [3600, 0, 0])
    errors["bias"]["activation"] = {"mode": "stages", "stage_ids": ["first"]}
    errors["mount"] = source("imu.mounting", "arcmin", "n", [1, 0, 0])
    errors["mount"]["activation"] = {"mode": "stages", "stage_ids": ["first"]}
    errors["window"] = source("gnss.position", "m", "t", [1, 0, 0])
    errors["window"]["activation"] = {
        "mode": "intervals", "intervals": [
            {"start_s": 0.15, "end_s": 0.26}, {"start_s": 0.35, "end_s": 0.41},
        ],
    }
    truths = generate_trajectories(small)
    trial = generate_trial(small, truths, "combined", "typical")
    np.testing.assert_allclose(trial.target_values["imu.gyro_additive"][:, 0],
                               [0, 3600, 3600, 3600, 3600, 0, 0, 0, 0])
    np.testing.assert_allclose(trial.target_values["imu.mounting"][:, 0],
                               [0, 1, 1, 1, 1, 0, 0, 0, 0])
    np.testing.assert_allclose(trial.target_values["gnss.position"][:, 0],
                               [0, 0, 0, 1, 1, 1, 0, 1, 1])


def test_t_process_is_generated_continuously_then_masked_reproducibly(small):
    errors = small["instances"]["combined"]["errors"]
    errors["noise"] = source("imu.gyro_additive", "deg/h", "t", [0, 0, 0], [
        {"id": "drift", "type": "markov1", "mean": [0, 0, 0],
         "sigma": [1, 1, 1], "correlation_s": [1, 1, 1]},
    ])
    errors["noise"]["activation"] = {
        "mode": "intervals", "intervals": [{"start_s": 0.15, "end_s": 0.26}],
    }
    truths = generate_trajectories(small)
    trial = generate_trial(small, truths, "combined", "monte_carlo", 1)
    repeated = generate_trial(small, truths, "combined", "monte_carlo", 1)
    assert np.array_equal(trial.target_values["imu.gyro_additive"],
                          repeated.target_values["imu.gyro_additive"])
    assert np.all(trial.target_values["imu.gyro_additive"][[0, 1, 2, 6, 7, 8]] == 0)
    assert np.any(trial.target_values["imu.gyro_additive"][3:5] != 0)


def test_flexure_angle_and_rate_share_activation_mask(small):
    small["instances"]["combined"]["init_params"]["AlignMode"] = "transfer"
    errors = small["instances"]["combined"]["errors"]
    errors["flex"] = source("imu.flexure", "arcmin", "t", [1, 0, 0], [
        {"id": "drift", "type": "markov2", "mean": [1, 0, 0],
         "sigma": [1, 1, 1], "correlation_s": [0.5, 0.5, 0.5]},
    ])
    errors["flex"]["activation"] = {
        "mode": "intervals", "intervals": [{"start_s": 0.15, "end_s": 0.26}],
    }
    truths = generate_trajectories(small)
    trial = generate_trial(small, truths, "combined", "typical")
    outside = [0, 1, 2, 6, 7, 8]
    assert np.all(trial.target_values["imu.flexure"][outside] == 0)
    assert np.all(trial.flexure_rate[outside] == 0)
    monte_carlo = generate_trial(small, truths, "combined", "monte_carlo", 1)
    assert np.any(monte_carlo.flexure_rate[3:6] != 0)
    assert np.all(monte_carlo.flexure_rate[outside] == 0)


@pytest.mark.parametrize("experiment", ["zero", "typical", "monte_carlo"])
def test_transfer_sources_follow_align_mode_before_sampling(small, experiment):
    from sins_feas.run import _attempt_seeds

    instance = small["instances"]["combined"]
    errors = instance["errors"]
    models = {
        "imu.mounting": [{"id": "fixed", "type": "gaussian", "mean": [2, 0, 0],
                          "sigma": [0, 0, 0]}],
        "imu.flexure": [{"id": "bend", "type": "markov2", "mean": [2, 0, 0],
                         "sigma": [1, 0, 0], "correlation_s": [0.5, 0.5, 0.5]}],
        "master.delay": [{"id": "fixed", "type": "gaussian", "mean": [0.05],
                          "sigma": [0]}],
        "master.velocity": [{"id": "fixed", "type": "gaussian", "mean": [2, 0, 0],
                             "sigma": [0, 0, 0]}],
    }
    definitions = (
        ("mount", "imu.mounting", "arcmin", "n", [2, 0, 0]),
        ("flex", "imu.flexure", "arcmin", "t", [2, 0, 0]),
        ("delay", "master.delay", "s", "n", [0.05]),
        ("velocity", "master.velocity", "m/s", "t", [2, 0, 0]),
    )
    for name, target, unit, axis, typical in definitions:
        errors[name] = source(target, unit, axis, typical, models[target])
    errors["gyro"] = source("imu.gyro_additive", "deg/h", "n", [3600, 0, 0], [
        {"id": "fixed", "type": "gaussian", "mean": [3600, 0, 0],
         "sigma": [0, 0, 0]}])
    truths = generate_trajectories(small)
    skipped = generate_trial(small, truths, "combined", experiment)
    skipped_seeds = _attempt_seeds(small, "combined", experiment, 1)
    assert all(name not in skipped.source_values for name, *_ in definitions)
    assert not any(key.split("/")[0] in {"mount", "flex", "delay", "velocity"}
                   for key in skipped_seeds)
    assert skipped.seeds == skipped_seeds
    assert not skipped.n_models or set(skipped.n_models) == {"gyro/fixed"}
    assert not skipped.n_sources or set(skipped.n_sources) == {"gyro"}
    for _, target, *_ in definitions:
        assert np.count_nonzero(skipped.target_values[target]) == 0
        assert np.count_nonzero(skipped.n_targets[target]) == 0
    assert np.count_nonzero(skipped.flexure_rate) == 0
    assert np.array_equal(skipped.imu[:, 6], truths["maneuver"].imu[:, 6])
    np.testing.assert_allclose(skipped.master[skipped.master_valid, :9],
                               truths["maneuver"].avp[1:][skipped.master_valid, :9])

    baseline = copy.deepcopy(small)
    baseline["instances"]["combined"]["errors"] = {"gyro": errors["gyro"]}
    expected = generate_trial(baseline, truths, "combined", experiment)
    np.testing.assert_array_equal(skipped.imu, expected.imu)
    np.testing.assert_array_equal(skipped.master_valid, expected.master_valid)
    np.testing.assert_allclose(skipped.master, expected.master, equal_nan=True)
    np.testing.assert_allclose(skipped.gnss, expected.gnss, equal_nan=True)

    instance["init_params"]["AlignMode"] = "transfer"
    applied = generate_trial(small, truths, "combined", experiment)
    assert set(applied.source_values) == {"mount", "flex", "delay", "velocity", "gyro"}
    assert applied.seeds == _attempt_seeds(small, "combined", experiment, 1)
    if experiment == "zero":
        assert all(np.count_nonzero(applied.target_values[target]) == 0
                   for _, target, *_ in definitions)
    else:
        for _, target, *_ in definitions:
            assert np.any(applied.target_values[target] != 0)
        if experiment == "monte_carlo":
            assert np.any(applied.flexure_rate != 0)
        k = np.flatnonzero(applied.master_valid)[0]
        assert applied.master_read_time[k] == pytest.approx(
            truths["maneuver"].imu[k, 6] - 0.05)
        np.testing.assert_allclose(applied.master[k, 3:6],
                                   interpolate_avp(truths["maneuver"],
                                                   applied.master_read_time[k])[3:6] +
                                   [2, 0, 0])


def test_activation_semantic_validation(small):
    for activation in (
        {"mode": "stages", "stage_ids": ["missing"]},
        {"mode": "intervals", "intervals": [{"start_s": 1, "end_s": 1}]},
        {"mode": "intervals", "intervals": [{"start_s": -1, "end_s": 1}]},
    ):
        invalid = copy.deepcopy(small)
        invalid["instances"]["combined"]["errors"]["probe"] = source(
            "gnss.velocity", "m/s", "t", [0, 0, 0])
        invalid["instances"]["combined"]["errors"]["probe"]["activation"] = activation
        with pytest.raises((ValueError, ValidationError)):
            parse_config(yaml.safe_dump(invalid))


def test_typical_target_sum_and_injection_order(small):
    small["instances"]["combined"]["init_params"]["AlignMode"] = "transfer"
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
    small["instances"]["combined"]["init_params"]["AlignMode"] = "transfer"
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
    assert np.isnan(trial.master[1, :9]).all()
    assert trial.master[1, 9] == pytest.approx(0.1)
    assert trial.gnss_valid[3]


def test_master_delay_activation_uses_send_time(small):
    small["instances"]["combined"]["init_params"]["AlignMode"] = "transfer"
    errors = small["instances"]["combined"]["errors"]
    errors["delay"] = source("master.delay", "s", "n", [0.06])
    errors["delay"]["activation"] = {"mode": "stages", "stage_ids": ["first"]}
    truths = generate_trajectories(small)
    trial = generate_trial(small, truths, "combined", "typical")
    assert trial.master_valid[1] and trial.master_valid[3] and trial.master_valid[5]
    np.testing.assert_allclose(trial.master[1, :9], interpolate_avp(truths["maneuver"], 0.04))
    np.testing.assert_allclose(trial.master[3, :9], interpolate_avp(truths["maneuver"], 0.14))
    np.testing.assert_allclose(trial.master[5, :9], truths["maneuver"].avp[6, :9])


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
    small["instances"]["combined"]["errors"]["inactive_mount"] = source(
        "imu.mounting", "arcmin", "n", [2, 0, 0])
    path = tmp_path / "small.yaml"
    for name, setting in small["instances"]["combined"]["experiments"].items():
        setting["enabled"] = name in ['zero']
    path.write_text(source_yaml(small), encoding="utf-8")
    result = subprocess.run([sys.executable, "-m", "sins_feas", "generate", str(path),
                             "--output-root", str(tmp_path / "runs")],
                            check=True, capture_output=True, text=True)
    directory = Path(result.stdout.strip())
    metadata = json.loads((directory / "manifest.json").read_text())
    assert directory.parent.name == small["simulation"]["id"]
    assert (directory / "index.md").is_file()
    assert metadata["status"] == "complete"
    assert len(metadata["trials"]) == 1
    record = json.loads((directory / metadata["trials"][0]["manifest"]).read_text())
    assert record["imu_samples"] == 8
    assert record["gnss_valid"] == 2
    with np.load(directory / record["file"]) as arrays:
        assert arrays["imu"].shape == (8, 7)
        assert arrays["master_valid"].sum() == 4
    with np.load(directory / record["error_file"]) as arrays:
        assert arrays["error_imu_gyro_additive"].shape == (9, 3)
        assert arrays["flexure_rate_arcmin_s"].shape == (9, 3)
        assert "source_inactive_mount" not in arrays
        assert np.count_nonzero(arrays["error_imu_mounting"]) == 0
    assert (directory / metadata["trajectories"]["maneuver"]["segments"]).is_file()
    plots = metadata["trajectories"]["maneuver"]["plots"]
    index = (directory / "index.md").read_text(encoding="utf-8")
    assert "| inactive_mount |" not in index
    for kind, item in plots.items():
        assert item["status"] == "complete"
        assert kind + ".png" in index
        assert (directory / item["file"]).read_bytes().startswith(b"\x89PNG\r\n\x1a\n")
        reconstructed = tmp_path / f"{kind}.png"
        render_truth_plot(directory / metadata["trajectories"]["maneuver"]["file"],
                          directory / metadata["trajectories"]["maneuver"]["segments"],
                          kind, reconstructed)
        assert reconstructed.read_bytes().startswith(b"\x89PNG\r\n\x1a\n")
    assert _stage_boundaries(directory / metadata["trajectories"]["maneuver"]["segments"]) == [
        (0.2, 4)]
    truth_browser = metadata["trajectories"]["maneuver"]["interactive"]
    assert truth_browser["status"] == "complete"
    assert truth_browser["sha256"] == hashlib.sha256(
        (directory / truth_browser["file"]).read_bytes()).hexdigest()
    assert "交互式真值查看器" in index
    truth_html = (directory / truth_browser["file"]).read_text(encoding="utf-8")
    assert '<html lang="en">' in truth_html
    assert not re.search(r"[\u3400-\u9fff]", truth_html)
    assert truth_html.count('class="variable-button') == 16
    assert 'data-kind="track_east_north"' in truth_html
    case = metadata["cases"]["combined"]
    assert case["status"] == "complete"
    assert len(case["plots"]) == len(PLOT_LABELS) == 21
    assert all(item["status"] == "complete" for item in case["plots"].values())
    assert all((directory / item["file"]).read_bytes().startswith(b"\x89PNG\r\n\x1a\n")
               for item in case["plots"].values())
    assert "cases/combined/plots/input/master_attitude_pitch.png" in index
    browser = case["interactive"]
    assert browser["status"] == "complete"
    assert "交互式曲线查看器" in index
    html = (directory / browser["file"]).read_text(encoding="utf-8")
    assert '<html lang="en">' in html
    assert not re.search(r"[\u3400-\u9fff]", html)
    assert "Plotly.newPlot" in html
    assert "IMU angular rate R" in html
    assert "GNSS up displacement from truth start (m)" in html
    assert "scrollZoom" in html


def test_saved_truth_plot_conversions():
    from sins_feas.trajectory import E2, EARTH_G0, RE

    position = np.array([[0.1, 0.2, 10.0], [0.2, 0.3, 20.0], [0.3, 0.4, 30.0]])
    displacement = enu_displacement(position)
    assert np.all(displacement[0] == 0)
    for index in (1, 2):
        latitude, _, height = position[index]
        square = 1 - E2 * np.sin(latitude) ** 2
        expected = [0.1 * np.cos(latitude) * (RE / np.sqrt(square) + height),
                    0.1 * (RE * (1 - E2) / square**1.5 + height), 10.0]
        np.testing.assert_allclose(displacement[index] - displacement[index - 1], expected)
    imu = np.array([[np.pi / 180 * 0.1, 0, 0, EARTH_G0 * 0.1, 0, 0, 0.1],
                    [np.pi / 180 * 0.2, 0, 0, EARTH_G0 * 0.2, 0, 0, 0.3]])
    gyro, force = imu_rates(imu)
    np.testing.assert_allclose(gyro[:, 0], [1, 1])
    np.testing.assert_allclose(force[:, 0], [1, 1])


def test_plot_failure_keeps_truth_and_marks_run_incomplete(small, tmp_path, monkeypatch):
    from sins_feas import run

    path = tmp_path / "small.yaml"
    for name, setting in small["instances"]["combined"]["experiments"].items():
        setting["enabled"] = name in []
    path.write_text(source_yaml(small), encoding="utf-8")

    def fail_avp(truth_path, segments_path, kind, output_path):
        if kind == "avp_overview":
            raise RuntimeError("renderer unavailable")
        render_truth_plot(truth_path, segments_path, kind, output_path)

    monkeypatch.setattr(run, "render_truth_plot", fail_avp)
    directory = run.generate_run(path, tmp_path / "runs")
    metadata = json.loads((directory / "manifest.json").read_text(encoding="utf-8"))
    trajectory = metadata["trajectories"]["maneuver"]
    assert (directory / trajectory["file"]).is_file()
    assert metadata["status"] == "complete_with_failures"
    assert not metadata["integrity"]["passed"]
    assert trajectory["plots"]["avp_overview"]["status"] == "failed"
    assert trajectory["plots"]["avp_overview"]["file"] is None
    assert "renderer unavailable" in trajectory["plots"]["avp_overview"]["error"]
    assert trajectory["plots"]["imu_overview"]["status"] == "complete"


def test_observation_series_axes_units_times_and_validity(small, tmp_path):
    from sins_feas import run

    path = tmp_path / "small.yaml"
    for name, setting in small["instances"]["combined"]["experiments"].items():
        setting["enabled"] = name in ['zero']
    path.write_text(source_yaml(small), encoding="utf-8")
    directory = run.generate_run(path, tmp_path / "runs")
    metadata = json.loads((directory / "manifest.json").read_text(encoding="utf-8"))
    trial = metadata["trials"][0]
    with np.load(directory / trial["file"]) as observed, np.load(
            directory / metadata["trajectories"]["maneuver"]["file"]) as truth:
        series = observation_series(directory / trial["file"], truth["avp"][0, 6:9])
        gyro, accel = imu_rates(observed["imu"])
        for i, axis in enumerate("rfu"):
            np.testing.assert_allclose(series[f"imu_gyro_{axis}"][1], gyro[:, i])
            np.testing.assert_allclose(series[f"imu_accel_{axis}"][1], accel[:, i])
        np.testing.assert_allclose(series["imu_gyro_r"][0], observed["imu"][:, 6])
        master = observed["master"][observed["master_valid"]]
        gnss = observed["gnss"][observed["gnss_valid"]]
        for i, axis in enumerate(("pitch", "roll", "yaw")):
            np.testing.assert_allclose(series[f"master_attitude_{axis}"][1],
                                       np.rad2deg(master[:, i]))
        for i, axis in enumerate(("east", "north", "up")):
            np.testing.assert_allclose(series[f"master_velocity_{axis}"][1], master[:, 3 + i])
            np.testing.assert_allclose(series[f"gnss_velocity_{axis}"][1], gnss[:, i])
            for group, position in (("master", master[:, 6:9]), ("gnss", gnss[:, 3:6])):
                expected = enu_displacement(np.vstack((truth["avp"][0, 6:9], position)))[1:]
                np.testing.assert_allclose(series[f"{group}_position_{axis}"][1],
                                           expected[:, i])
        np.testing.assert_allclose(series["master_attitude_pitch"][0], master[:, 9])
        np.testing.assert_allclose(series["gnss_velocity_east"][0], gnss[:, 6])
        np.testing.assert_allclose(series["imu_gyro_r"][0][[0, -1]], [0.05, 0.4])
        np.testing.assert_allclose(series["master_attitude_pitch"][0][[0, -1]], [0.1, 0.4])
        np.testing.assert_allclose(series["gnss_velocity_east"][0][[0, -1]], [0.2, 0.4])
        assert len(master) == 4 and len(gnss) == 2


def test_observation_plot_failure_retains_data_and_other_plots(small, tmp_path, monkeypatch):
    from sins_feas import run

    path = tmp_path / "small.yaml"
    for name, setting in small["instances"]["combined"]["experiments"].items():
        setting["enabled"] = name in ['zero']
    path.write_text(source_yaml(small), encoding="utf-8")
    original = run.render_observation_plot

    def fail_one(kind, series, segments_path, final_time, output_path):
        if kind == "gnss_position_up":
            raise RuntimeError("renderer unavailable")
        original(kind, series, segments_path, final_time, output_path)

    monkeypatch.setattr(run, "render_observation_plot", fail_one)
    directory = run.generate_run(path, tmp_path / "runs")
    metadata = json.loads((directory / "manifest.json").read_text(encoding="utf-8"))
    case = metadata["cases"]["combined"]
    assert metadata["status"] == "complete_with_failures"
    assert not metadata["integrity"]["passed"]
    assert case["status"] == "failed"
    assert case["plots"]["gnss_position_up"]["file"] is None
    assert "renderer unavailable" in case["plots"]["gnss_position_up"]["error"]
    assert sum(plot["status"] == "complete" for plot in case["plots"].values()) == 20
    assert (directory / metadata["trials"][0]["file"]).is_file()
    assert "renderer unavailable" in (directory / "index.md").read_text(encoding="utf-8")
    assert case["interactive"]["status"] == "complete"


def test_observation_plots_include_every_successful_experiment(small, tmp_path, monkeypatch):
    from sins_feas import run

    path = tmp_path / "small.yaml"
    path.write_text(source_yaml(small), encoding="utf-8")
    original = run.render_observation_plot
    seen = []

    def capture(kind, series, segments_path, final_time, output_path):
        seen.append((kind, [label for label, _ in series], final_time,
                     _stage_boundaries(segments_path)))
        original(kind, series, segments_path, final_time, output_path)

    monkeypatch.setattr(run, "render_observation_plot", capture)
    small["instances"]["combined"]["experiments"]["monte_carlo"]["runs"] = 2
    path.write_text(source_yaml(small), encoding="utf-8")
    directory = run.generate_run(path, tmp_path / "runs")
    metadata = json.loads((directory / "manifest.json").read_text(encoding="utf-8"))
    assert metadata["status"] == "complete"
    assert metadata["integrity"]["passed"]
    assert len(seen) == 21
    assert {item[0] for item in seen} == set(PLOT_LABELS)
    for _, labels, final_time, boundaries in seen:
        assert labels == ["zero #0001", "typical #0001", "monte_carlo #0001",
                          "monte_carlo #0002"]
        assert final_time == pytest.approx(0.4)
        assert boundaries == [(0.2, 4)]


def test_interactive_viewer_switches_all_variables_and_preserves_samples(tmp_path, monkeypatch):
    from plotly.graph_objects import Figure

    captured = []
    original = Figure.to_html

    def inspect(figure, *args, **kwargs):
        captured.append(figure)
        return original(figure, *args, **kwargs)

    monkeypatch.setattr(Figure, "to_html", inspect)
    segments = tmp_path / "segments.csv"
    segments.write_text("stage_id,last_sample,end_s\n1,2,0.2\n2,4,0.4\n",
                        encoding="utf-8")
    kinds = list(PLOT_LABELS)
    series = [("zero #0001", {kind: (np.array([0.1, 0.4]), np.array([1.25, 2.5]))
                              for kind in kinds}),
              ("monte_carlo #0001", {kind: (np.array([0.2, 0.4]), np.array([3.5, 4.5]))
                                      for kind in kinds})]
    output = tmp_path / "interactive.html"
    render_observation_browser("combined", series, segments, 0.4, output)
    figure = captured[0]
    assert len(figure.data) == 42
    assert figure.layout.xaxis.range == (0, 0.4)
    assert len(figure.layout.shapes) == 1
    assert figure.layout.shapes[0].x0 == pytest.approx(0.2)
    np.testing.assert_array_equal(figure.data[0].x, [0.1, 0.4])
    np.testing.assert_array_equal(figure.data[0].y, [1.25, 2.5])
    assert figure.data[0].visible is True
    assert figure.data[2].visible is False
    html = output.read_text(encoding="utf-8")
    assert html.startswith("<!doctype html>")
    assert html.count('class="variable-button') == 21
    assert 'data-kind="master_attitude_pitch"' in html
    assert 'data-kind="gnss_position_up"' in html
    assert "Plotly.update(plot, {visible}" in html
    assert "Plotly.relayout(plot" in html


def test_truth_browser_all_components_track_and_boundaries(small, tmp_path, monkeypatch):
    from plotly.graph_objects import Figure

    captured = []
    original = Figure.to_html

    def inspect(figure, *args, **kwargs):
        captured.append(figure)
        return original(figure, *args, **kwargs)

    monkeypatch.setattr(Figure, "to_html", inspect)
    truth = generate_trajectories(small)["maneuver"]
    saved = tmp_path / "truth.npz"
    np.savez_compressed(saved, imu=truth.imu, avp=truth.avp)
    segments = tmp_path / "segments.csv"
    segments.write_text("stage_id,last_sample,end_s\n1,4,0.2\n2,8,0.4\n", encoding="utf-8")
    output = tmp_path / "interactive.html"
    render_truth_browser("maneuver", saved, segments, output)
    figure = captured[0]
    assert len(figure.data) == 16
    assert figure.layout.xaxis.range == (0, 0.4)
    assert figure.layout.shapes[0].x0 == pytest.approx(0.2)
    gyro, force = imu_rates(truth.imu)
    np.testing.assert_allclose(figure.data[0].x, truth.imu[:, 6])
    np.testing.assert_allclose(figure.data[0].y, gyro[:, 0])
    np.testing.assert_allclose(figure.data[3].y, force[:, 0])
    np.testing.assert_allclose(figure.data[6].y, np.rad2deg(truth.avp[:, 0]))
    np.testing.assert_allclose(figure.data[9].y, truth.avp[:, 3])
    displacement = enu_displacement(truth.avp[:, 6:9])
    np.testing.assert_allclose(figure.data[12].y, displacement[:, 0])
    np.testing.assert_allclose(figure.data[15].x, displacement[:, 0])
    np.testing.assert_allclose(figure.data[15].y, displacement[:, 1])
    np.testing.assert_allclose(figure.data[15].customdata, truth.avp[:, 9])
    assert figure.data[15].marker.size[4] == 8
    html = output.read_text(encoding="utf-8")
    assert html.count('class="variable-button') == 16
    for unit in ("deg/s", "g₀", "deg", "m/s", "(m)"):
        assert unit in html
    assert "Plotly.relayout(plot" in html
    track_ranges = json.loads(re.search(r"const trackRanges = (\{[^;]+\});", html).group(1))
    for axis, samples in (("xaxis.range", displacement[:, 0]),
                          ("yaxis.range", displacement[:, 1])):
        assert track_ranges[axis][0] < min(samples)
        assert track_ranges[axis][1] > max(samples)
    assert '"xaxis.range": kind === "track_east_north"' in html
    assert '"yaxis.range": kind === "track_east_north"' in html


def test_truth_browser_failure_retains_truth_and_pngs(small, tmp_path, monkeypatch):
    from sins_feas import run

    path = tmp_path / "small.yaml"
    for name, setting in small["instances"]["combined"]["experiments"].items():
        setting["enabled"] = name in []
    path.write_text(source_yaml(small), encoding="utf-8")

    def fail_browser(*args):
        raise RuntimeError("truth viewer unavailable")

    monkeypatch.setattr(run, "render_truth_browser", fail_browser)
    directory = run.generate_run(path, tmp_path / "runs")
    metadata = json.loads((directory / "manifest.json").read_text(encoding="utf-8"))
    trajectory = metadata["trajectories"]["maneuver"]
    assert metadata["status"] == "complete_with_failures"
    assert not metadata["integrity"]["passed"]
    assert "truth viewer unavailable" in metadata["integrity"]["errors"][0]
    assert trajectory["interactive"]["status"] == "failed"
    assert trajectory["interactive"]["file"] is None
    assert (directory / trajectory["file"]).is_file()
    assert all((directory / plot["file"]).is_file() for plot in trajectory["plots"].values())


def test_yaml_mc_count_and_legacy_cli_rejected(small, tmp_path):
    from sins_feas import run

    small["instances"]["combined"]["experiments"]["monte_carlo"]["runs"] = 10
    path = tmp_path / "small.yaml"
    for name, setting in small["instances"]["combined"]["experiments"].items():
        setting["enabled"] = name in ['monte_carlo']
    path.write_text(source_yaml(small), encoding="utf-8")
    output_root = tmp_path / "runs"
    rejected = subprocess.run(
        [sys.executable, "-m", "sins_feas", "generate", str(path), "--output-root",
         str(output_root), "--mc-runs", "2"], capture_output=True, text=True, check=False)
    assert rejected.returncode != 0
    assert "unrecognized arguments: --mc-runs 2" in rejected.stderr
    assert not output_root.exists()
    directory = run.generate_run(path, output_root)
    metadata = json.loads((directory / "manifest.json").read_text(encoding="utf-8"))
    assert len(metadata["trials"]) == 10
    assert [item["number"] for item in metadata["trials"]] == list(range(1, 11))
    assert "mc_runs_limit" not in metadata["selection"]


def test_failed_trial_is_absent_from_observation_curves(small, tmp_path, monkeypatch):
    from sins_feas import run

    path = tmp_path / "small.yaml"
    path.write_text(source_yaml(small), encoding="utf-8")
    original_generate = run.generate_trial
    original_render = run.render_observation_plot
    labels_seen = []

    def fail_second(config, truths, instance_id, experiment, number):
        if experiment == "monte_carlo" and number == 2:
            raise ValueError("trial rejected")
        return original_generate(config, truths, instance_id, experiment, number)

    def capture(kind, series, segments_path, final_time, output_path):
        labels_seen.append([label for label, _ in series])
        original_render(kind, series, segments_path, final_time, output_path)

    monkeypatch.setattr(run, "generate_trial", fail_second)
    monkeypatch.setattr(run, "render_observation_plot", capture)
    small["instances"]["combined"]["experiments"]["monte_carlo"]["runs"] = 2
    path.write_text(source_yaml(small), encoding="utf-8")
    directory = run.generate_run(path, tmp_path / "runs")
    metadata = json.loads((directory / "manifest.json").read_text(encoding="utf-8"))
    assert len(labels_seen) == 21
    assert all(labels == ["zero #0001", "typical #0001", "monte_carlo #0001"]
               for labels in labels_seen)
    assert metadata["trials"][-1]["status"] == "failed"
    assert "trial rejected" in metadata["trials"][-1]["error"]
    assert "trial rejected" in (directory / "index.md").read_text(encoding="utf-8")
    assert metadata["cases"]["combined"]["status"] == "complete"


def test_interactive_failure_keeps_pngs_and_observations(small, tmp_path, monkeypatch):
    from sins_feas import run

    path = tmp_path / "small.yaml"
    for name, setting in small["instances"]["combined"]["experiments"].items():
        setting["enabled"] = name in ['zero']
    path.write_text(source_yaml(small), encoding="utf-8")

    def fail_browser(*args):
        raise RuntimeError("interactive renderer unavailable")

    monkeypatch.setattr(run, "render_observation_browser", fail_browser)
    directory = run.generate_run(path, tmp_path / "runs")
    metadata = json.loads((directory / "manifest.json").read_text(encoding="utf-8"))
    case = metadata["cases"]["combined"]
    assert metadata["status"] == "complete_with_failures"
    assert not metadata["integrity"]["passed"]
    assert case["interactive"]["status"] == "failed"
    assert case["interactive"]["file"] is None
    assert "interactive renderer unavailable" in case["interactive"]["error"]
    assert all(plot["status"] == "complete" for plot in case["plots"].values())
    assert (directory / metadata["trials"][0]["file"]).is_file()


def test_nontransfer_mc_record_omits_transfer_sources(small, tmp_path):
    from sins_feas.run import generate_run

    instance = small["instances"]["combined"]
    instance["errors"]["mount"] = source("imu.mounting", "arcmin", "n", [2, 0, 0], [
        {"id": "fixed", "type": "gaussian", "mean": [2, 0, 0],
         "sigma": [0, 0, 0]}])
    instance["errors"]["gyro"] = source("imu.gyro_additive", "deg/h", "n", [1, 0, 0], [
        {"id": "fixed", "type": "gaussian", "mean": [1, 0, 0],
         "sigma": [0, 0, 0]}])
    for name, setting in instance["experiments"].items():
        setting["enabled"] = name == "monte_carlo"
    instance["experiments"]["monte_carlo"]["runs"] = 1
    path = tmp_path / "small.yaml"
    path.write_text(source_yaml(small), encoding="utf-8")
    directory = generate_run(path, tmp_path / "runs", run_name="nontransfer")
    record = json.loads((directory / "cases/combined/monte_carlo/0001/record.json").read_text())
    assert record["status"] == "complete"
    assert set(record["seeds"]) == {"gyro/fixed/n/0/all", "gyro/fixed/n/1/all",
                                    "gyro/fixed/n/2/all"}
    assert "| mount |" not in (directory / "index.md").read_text(encoding="utf-8")
    with np.load(directory / record["error_file"]) as arrays:
        assert "source_mount" not in arrays
        assert "source_gyro" in arrays
        assert np.count_nonzero(arrays["error_imu_mounting"]) == 0


def test_failure_record_and_cli_artifact(small, tmp_path):
    small["instances"]["combined"]["init_params"]["AlignMode"] = "transfer"
    errors = small["instances"]["combined"]["errors"]
    errors["delay"] = source("master.delay", "s", "n", [0], [
        {"id": "negative", "type": "gaussian", "mean": [-1], "sigma": [0]}])
    config_path = tmp_path / "small.yaml"
    small["instances"]["combined"]["experiments"]["monte_carlo"]["runs"] = 2
    for name, setting in small["instances"]["combined"]["experiments"].items():
        setting["enabled"] = name in ['monte_carlo']
    config_path.write_text(source_yaml(small), encoding="utf-8")
    result = subprocess.run([sys.executable, "-m", "sins_feas", "generate", str(config_path),
                             "--output-root", str(tmp_path / "runs"),
                             "--run-name", "case"], check=True, capture_output=True, text=True)
    directory = Path(result.stdout.strip())
    manifest = json.loads((directory / "manifest.json").read_text())
    assert manifest["status"] == "complete_with_failures"
    assert len(manifest["trials"]) == 2
    record = json.loads((directory / "cases/combined/monte_carlo/0001/record.json").read_text())
    assert record["status"] == "failed"
    assert "negative master.delay" in record["error"]
    assert record["seeds"]
    assert record["n_models"]["delay/negative"] == [-1]
    assert manifest["cases"]["combined"]["status"] == "no_data"
    assert manifest["cases"]["combined"]["interactive"]["status"] == "no_data"
    assert "无可绘制数据" in (directory / "index.md").read_text(encoding="utf-8")
    with np.load(directory / "trajectories/maneuver/truth.npz") as data:
        assert len(data["avp"]) == 9
    repeat = subprocess.run([sys.executable, "-m", "sins_feas", "generate", str(config_path),
                             "--output-root", str(tmp_path / "runs"), "--run-name", "case"],
                            capture_output=True, text=True, check=False)
    assert repeat.returncode != 0


def test_stage_boundary_after_zero_duration_row(tmp_path):
    table = tmp_path / "segments.csv"
    table.write_text("stage_id,last_sample,end_s\n1,4,0.2\n1,,0.2\n2,8,0.4\n",
                     encoding="utf-8")
    assert _stage_boundaries(table) == [(0.2, 4)]


def test_nonfinite_physical_output_rejected(small, monkeypatch):
    from sins_feas import generation

    original = generation.transfer_slave_imu

    def invalid(*args):
        imu, attitude = original(*args)
        imu[0, 0] = np.nan
        return imu, attitude

    monkeypatch.setattr(generation, "transfer_slave_imu", invalid)
    with pytest.raises(generation.TrialFailure, match="non-finite physical observation"):
        generate_trial(small, generate_trajectories(small), "combined", "zero")
