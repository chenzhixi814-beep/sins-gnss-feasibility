import json
from pathlib import Path

import numpy as np
import pytest

from sins_feas.trajectory import expand_segments, simulate_trajectory


def test_reference_configuration_matches_full_matlab_psins_export():
    cfg = json.loads((Path(__file__).parent / "fixtures/matlab_trajectory.json").read_text())
    segments = expand_segments(cfg["segments"], 0.0)
    assert sum(round(segment.duration * 200) for segment in segments) == 212001
    reference = Path("demo_windows/project-PSINS/demos/reference")
    if not all((reference / name).is_file() for name in
               ("reference_truth_avp.csv", "reference_imu.csv")):
        pytest.skip("local MATLAB PSINS reference output is not available")
    matlab_avp = np.loadtxt(reference / "reference_truth_avp.csv", delimiter="\t")
    matlab_imu = np.loadtxt(reference / "reference_imu.csv", delimiter="\t")
    python_imu, python_avp, _ = simulate_trajectory(**cfg)
    assert python_avp.shape == matlab_avp.shape == (212001, 10)
    assert python_imu.shape == matlab_imu.shape == (212001, 7)
    assert np.allclose(python_avp, matlab_avp, rtol=0, atol=1e-10)
    assert np.allclose(python_imu, matlab_imu, rtol=0, atol=1e-12)
