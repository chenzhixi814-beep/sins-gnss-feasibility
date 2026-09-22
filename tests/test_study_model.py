from __future__ import annotations

import copy
import json
from pathlib import Path

import numpy as np
import pytest

from sins_feas.study import load_study_config
from sins_feas.study_model import (
    ballistic_truth,
    complete_truth,
    first_order_markov,
    generate_inputs,
    gnss_is_valid,
    save_inputs,
    second_order_markov,
    transfer_truth,
)
from sins_feas.truth_inspection import save_complete_truth

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def cfg():
    result, _ = load_study_config(ROOT / "configs" / "study.yaml")
    result = copy.deepcopy(result)
    result["sampling"]["imu_hz"] = 20
    result["sampling"]["time_update_hz"] = 20
    return result


def test_ballistic_nodes_and_absolute_initial_speed(cfg):
    _, truth = ballistic_truth(cfg)
    for time_s, speed, altitude in ((10, 630, 9000), (20, 900, 9000),
                                    (80, 900, 20000), (350, 900, 20000)):
        row = truth[np.argmin(np.abs(truth[:, 9] - time_s))]
        assert np.linalg.norm(row[3:6]) == pytest.approx(speed, rel=2e-4)
        assert row[8] == pytest.approx(altitude, abs=1e-8)
    assert np.linalg.norm(truth[0, 3:6]) < 110


def test_error_units_and_seed_reproducibility(cfg):
    imu, truth = transfer_truth(cfg, "uniform")
    first = generate_inputs(imu, truth, cfg, 20251119, "random", use_inertial=True)
    second = generate_inputs(imu, truth, cfg, 20251119, "random", use_inertial=True)
    third = generate_inputs(imu, truth, cfg, 20251120, "random", use_inertial=True)
    assert np.array_equal(first.input_imu, second.input_imu)
    assert not np.array_equal(first.input_imu, third.input_imu)
    expected_dph = np.degrees(np.asarray(first.metadata["gyro_bias_rps"])) * 3600
    assert np.max(np.abs(expected_dph)) < 2.0


def test_fixed_mode_does_not_instantiate_rng(monkeypatch, cfg):
    imu, truth = transfer_truth(cfg, "uniform")

    def forbidden(*args, **kwargs):
        raise AssertionError("fixed mode attempted to instantiate RNG")

    monkeypatch.setattr(np.random, "default_rng", forbidden)
    generated = generate_inputs(imu, truth, cfg, 1, "fixed", use_inertial=True,
                                fixed_delay=True)
    assert generated.metadata["master_delay_ms"] == 35.0


def test_millisecond_delay_is_interpolated_not_sample_quantized(cfg):
    imu, truth = transfer_truth(cfg, "accel_decel")
    delayed = generate_inputs(imu, truth, cfg, 1, "fixed", use_inertial=False,
                              fixed_delay=True)
    index = np.argmin(np.abs(truth[:, 9] - 60.1))
    assert delayed.input_master[index, 4] != pytest.approx(truth[index, 4])
    assert delayed.metadata["master_delay_ms"] == 35.0


def test_markov_statistics():
    rng = np.random.default_rng(42)
    gm = first_order_markov(50_000, 2.0, 10.0, 0.05, rng.normal)
    assert np.std(gm[5_000:, 0]) == pytest.approx(2.0, rel=0.15)
    theta, omega = second_order_markov(
        50_000, 0.01, np.array([0.5, 0.5, 1.0]), 0.005, rng.normal)
    assert np.allclose(np.std(theta[5_000:], axis=0), 0.01, rtol=0.25)
    assert np.all(np.isfinite(omega))


@pytest.mark.parametrize("column", [7, 8, 9, 10, 11, 12, 13])
def test_gnss_validity_truth_table(column):
    row = np.array([0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 8, 1, 1, 1], float)
    assert gnss_is_valid(row)
    row[column] = 7 if column < 10 else (3 if column == 10 else 0)
    assert not gnss_is_valid(row)
    healthy = np.array([0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 8, 1, 1, 1], float)
    assert not gnss_is_valid(healthy, clock_ok=False)


def test_four_truth_outputs_and_actual_inputs(tmp_path, cfg):
    imu, truth = transfer_truth(cfg, "uniform")
    generated = generate_inputs(imu, truth, cfg, 1, "zero", use_inertial=False)
    save_inputs(tmp_path, generated)
    for name in ("truth_avp.tsv", "truth_imu.tsv", "truth_gnss.tsv", "truth_master.tsv",
                 "input_imu.tsv", "input_gnss.tsv", "input_master.tsv"):
        assert (tmp_path / name).is_file()


def test_truth_is_shared_with_relative_links(tmp_path, cfg):
    imu, truth = transfer_truth(cfg, "uniform")
    generated = generate_inputs(imu, truth, cfg, 1, "zero", use_inertial=False)
    shared = tmp_path / "truth" / "transfer_alignment"
    first = tmp_path / "transfer_alignment" / "zero" / "inputs"
    second = tmp_path / "transfer_alignment" / "fixed" / "inputs"
    save_inputs(first, generated, shared)
    save_inputs(second, generated, shared)
    for name in ("truth_avp.tsv", "truth_imu.tsv", "truth_gnss.tsv", "truth_master.tsv"):
        assert (shared / name).is_file()
        assert (first / name).is_symlink()
        assert (second / name).is_symlink()
        assert (first / name).resolve() == shared / name
        assert (second / name).resolve() == shared / name


def test_four_complete_truths_and_boundary(tmp_path, cfg):
    trajectories = {}
    for maneuver in cfg["transfer_alignment"]["maneuvers"]:
        imu, truth, boundary = complete_truth(cfg, maneuver)
        trajectories[maneuver] = truth
        hz = cfg["sampling"]["imu_hz"]
        assert boundary == 120 * hz
        assert len(truth) == 470 * hz
        assert np.allclose(np.diff(truth[:, 9]), 1 / hz)
        assert np.all(np.isfinite(imu)) and np.all(np.isfinite(truth))
        assert truth[boundary - 1, 4] == pytest.approx(90)
        assert truth[boundary, 4] > 90
        assert truth[boundary, 6] > truth[boundary - 1, 6]
        assert truth[boundary, 6] - truth[boundary - 1, 6] < 100 / hz / 6_000_000
        # The ballistic acceleration begins at the boundary (54 m/s²).
        assert np.linalg.norm(imu[boundary, :6] - imu[boundary - 1, :6]) < 60 / hz
        save_complete_truth(tmp_path / maneuver, cfg, maneuver, imu, truth, boundary)
        folder = tmp_path / maneuver
        for name, width in (("truth_avp.tsv", 10), ("truth_imu.tsv", 7),
                            ("truth_gnss.tsv", 7), ("truth_master.tsv", 10)):
            table = np.genfromtxt(folder / name, delimiter="\t", names=True)
            assert len(table) == len(truth)
            assert len(table.dtype.names) == width
        notebook = json.loads((folder / "inspect_truth.ipynb").read_text())
        notebook_source = "\n".join(
            "".join(cell["source"]) for cell in notebook["cells"]
        )
        assert "omg_" in notebook_source
        assert "acc_" in notebook_source
        assert "np.degrees(values * imu_hz)" in notebook_source
        assert "values * imu_hz" in notebook_source
        for cell in notebook["cells"]:
            if cell["cell_type"] == "code":
                compile("".join(cell["source"]), "inspect_truth.ipynb", "exec")

    uniform = trajectories["uniform"]
    rock = trajectories["wing_rock"]
    accel = trajectories["accel_decel"]
    both = trajectories["accel_decel_wing_rock"]
    assert np.max(np.abs(rock[:, 1])) == pytest.approx(np.radians(20), rel=1e-3)
    assert np.min(accel[:, 4]) == pytest.approx(60)
    assert np.min(both[:, 4]) == pytest.approx(60)
    assert np.all(uniform[:, 1] == 0)
    for other in (rock, accel, both):
        assert np.allclose(other[boundary:, :6], uniform[boundary:, :6])
        for column in (6, 7, 8):
            displacement = other[boundary:, column] - other[boundary - 1, column]
            reference = uniform[boundary:, column] - uniform[boundary - 1, column]
            assert np.allclose(displacement, reference, atol=1e-10)
