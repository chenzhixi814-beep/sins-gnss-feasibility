from __future__ import annotations

import copy
from pathlib import Path

import numpy as np
import pytest
import yaml

from sins_feas.study import _write_continuous_transitions, load_study_config
from sins_feas.study_analysis import (
    checkpoint_records,
    initialized_error_history,
    navigation_errors,
)

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def raw_config():
    return yaml.safe_load((ROOT / "configs" / "study.yaml").read_text(encoding="utf-8"))


@pytest.mark.parametrize(
    ("change", "message"),
    [
        (lambda cfg: cfg["sampling"].update(gnss_hz=0), "sampling.gnss_hz"),
        (lambda cfg: cfg["sampling"].update(gnss_hz=10.5), "sampling.gnss_hz"),
        (lambda cfg: cfg["study"].update(monte_carlo_runs=-1), "monte_carlo_runs"),
        (lambda cfg: cfg["ballistic"]["nodes"][2].update(time_s=5), "strictly increasing"),
        (lambda cfg: cfg["ballistic"].update(pure_sins_switches_s=[351]),
         "pure_sins_switches_s"),
    ],
)
def test_invalid_study_config_is_rejected(tmp_path, raw_config, change, message):
    cfg = copy.deepcopy(raw_config)
    change(cfg)
    path = tmp_path / "study.yaml"
    path.write_text(yaml.safe_dump(cfg), encoding="utf-8")
    with pytest.raises(ValueError, match=message):
        load_study_config(path)


def test_navigation_errors_reject_misaligned_data(tmp_path):
    columns = "time_s\tpitch_rad\troll_rad\tyaw_rad\tve\tvn\tvu\tlat_rad\tlon_rad\talt_m\n"
    row = "{time}\t0\t0\t0\t0\t0\t0\t0.5\t1\t0\n"
    nav = tmp_path / "navigation.tsv"
    truth = tmp_path / "truth.tsv"
    nav.write_text(columns + row.format(time=0.1) + row.format(time=0.2))
    truth.write_text(columns + row.format(time=0.1))
    with pytest.raises(ValueError, match="equal"):
        navigation_errors(nav, truth, tmp_path / "errors.tsv")
    truth.write_text(columns + row.format(time=0.1) + row.format(time=0.21))
    with pytest.raises(ValueError, match="match"):
        navigation_errors(nav, truth, tmp_path / "errors.tsv")


def test_checkpoint_outside_trial_is_rejected():
    trial = np.column_stack((np.array([0.1, 0.2]), np.zeros((2, 9))))
    with pytest.raises(ValueError, match="outside"):
        checkpoint_records([trial], [0.3])


def test_initialized_error_history_omits_waiting_master_rows(tmp_path):
    output = tmp_path / "outputs"
    output.mkdir()
    (output / "navigation.tsv").write_text(
        "time_s\tphase\n"
        "0.000\twaiting_master\n"
        "0.005\twaiting_master\n"
        "0.010\talignment\n"
        "0.015\tintegrated\n",
        encoding="utf-8",
    )
    errors = np.column_stack((np.array([0.0, 0.005, 0.01, 0.015]), np.arange(36).reshape(4, 9)))

    actual = initialized_error_history(tmp_path, errors)

    assert actual.shape == (2, 10)
    assert actual[:, 0].tolist() == [0.01, 0.015]
    assert actual[:, 1].tolist() == [18.0, 27.0]


def test_continuous_transitions_record_requested_and_actual_switch(tmp_path):
    output = np.array([
        (120.0, "alignment", 1),
        (120.005, "alignment_end", 1),
        (120.01, "integrated", 4),
        (220.0, "sins", 3),
    ], dtype=[("time_s", float), ("phase", "U20"), ("command_code", int)])
    cfg = {"transfer_alignment": {"duration_s": 120}, "sampling": {"imu_hz": 200}}
    _write_continuous_transitions(tmp_path, output, cfg, 100)
    assert '"requested_global_s": 220.0' in (
        tmp_path / "phase_transitions.json").read_text(encoding="utf-8")


def test_initialized_errors_preserve_large_valid_samples(tmp_path):
    (tmp_path / "outputs").mkdir()
    (tmp_path / "outputs/navigation.tsv").write_text(
        "time_s\tphase\n0.005\twaiting_master\n0.010\talignment\n0.015\tsins\n")
    errors = np.column_stack(([0.005, 0.010, 0.015], np.full((3, 9), 1e12)))
    actual = initialized_error_history(tmp_path, errors)
    assert actual.shape == (2, 10)
    assert np.all(actual[:, 1:] == 1e12)
