from pathlib import Path

import numpy as np
import pytest
import yaml

from sins_feas.trajectory import expand_segments, simulate_trajectory
from sins_feas.trajectory_interface import generate_trajectory, load_trajectory_config


def test_reference_configuration_matches_full_matlab_psins_export():
    cfg, _ = load_trajectory_config("configs/trajectory.yaml")
    segments = expand_segments(cfg["trajectory"]["segments"], 0.0)
    assert sum(round(segment.duration * 200) for segment in segments) == 212001
    reference = Path("demo_windows/project-PSINS/demos/reference")
    if not reference.is_dir():
        pytest.skip("local MATLAB PSINS reference output is not available")
    matlab_avp = np.loadtxt(reference / "reference_truth_avp.csv", delimiter="\t")
    matlab_imu = np.loadtxt(reference / "reference_imu.csv", delimiter="\t")
    python_imu, python_avp, _ = simulate_trajectory(cfg)
    assert python_avp.shape == matlab_avp.shape == (212001, 10)
    assert python_imu.shape == matlab_imu.shape == (212001, 7)
    assert np.allclose(python_avp, matlab_avp, rtol=0, atol=1e-10)
    assert np.allclose(python_imu, matlab_imu, rtol=0, atol=1e-12)


def test_interface_generates_versioned_complete_output(tmp_path):
    cfg = yaml.safe_load(Path("configs/trajectory.yaml").read_text(encoding="utf-8"))
    cfg["sampling"]["imu_hz"] = 20
    cfg["trajectory"]["segments"] = [{"type": "uniform", "duration_s": 0.1}]
    source = tmp_path / "short.yaml"
    source.write_text(yaml.safe_dump(cfg, sort_keys=False), encoding="utf-8")
    destination = generate_trajectory(source, tmp_path / "generated")
    assert {path.name for path in destination.iterdir()} == {
        "trajectory_config.yaml",
        "expanded_wat.tsv",
        "truth_avp.tsv",
        "truth_imu.tsv",
        "segment_ids.tsv",
        "metadata.json",
    }
    assert np.loadtxt(destination / "truth_avp.tsv", delimiter="\t", skiprows=1).shape == (2, 10)


def test_interface_rejects_unknown_segment(tmp_path):
    cfg = yaml.safe_load(Path("configs/trajectory.yaml").read_text(encoding="utf-8"))
    cfg["trajectory"]["segments"] = [{"type": "invented", "duration_s": 1}]
    source = tmp_path / "invalid.yaml"
    source.write_text(yaml.safe_dump(cfg), encoding="utf-8")
    with pytest.raises(ValueError, match="unsupported"):
        load_trajectory_config(source)
