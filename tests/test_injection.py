from __future__ import annotations

import json

import numpy as np
import pytest

from sins_feas.injection import phase_transitions, validate_inputs
from sins_feas.navigation_notebook import write_navigation_notebook
from sins_feas.study_model import generate_inputs, save_inputs


def test_full_truth_input_mapping(tmp_path):
    hz = 20
    time = np.arange(1, 5) / hz
    truth = np.column_stack((np.zeros((4, 6)), np.ones((4, 3)), time))
    imu = np.column_stack((np.ones((4, 6)), time))
    cfg = {"sampling": {"imu_hz": hz}, "errors": {}, "gnss_health": {
        "baseline": {"h_dop": 1, "v_dop": 1, "p_dop": 1, "satellites": 8},
        "events": []}, "transfer_alignment": {"mounting_arcmin": [66, 77, 88]}}
    generated = generate_inputs(imu, truth, cfg, 0, "zero", use_inertial=False)
    save_inputs(tmp_path / "inputs", generated, tmp_path / "truth")
    validate_inputs(tmp_path / "inputs", generated, hz)
    assert (tmp_path / "inputs" / "truth_avp.tsv").resolve() == tmp_path / "truth" / "truth_avp.tsv"
    assert not np.array_equal(generated.input_imu[:, :6], imu[:, :6])
    with (tmp_path / "inputs" / "input_master.tsv").open("a") as stream:
        stream.write("0\t0\t0\t0\t0\t0\t0\t0\t0\t0\n")
    with pytest.raises(ValueError, match="expected"):
        validate_inputs(tmp_path / "inputs", generated, hz)


def test_phase_switch_requires_completion_response(tmp_path):
    path = tmp_path / "navigation.tsv"
    path.write_text("time_s\tphase\tcommand_code\n"
                    "0.05\talignment\t1\n"
                    "0.1\talignment_end\t1\n"
                    "0.15\tintegrated\t4\n"
                    "0.2\tintegrated\t4\n")
    result = phase_transitions(path, 4, 20)
    assert result["alignment_end"]["sample"] == 2
    assert result["integrated_start"]["sample"] == 3
    path.write_text(path.read_text().replace("0.05\talignment\t1", "0.05\talignment\t4"))
    with pytest.raises(ValueError, match="before ALIGNMENT_END"):
        phase_transitions(path, 4, 20)


def test_navigation_comparison_notebook_compiles(tmp_path):
    (tmp_path / "outputs").mkdir()
    path = write_navigation_notebook(tmp_path)
    notebook = json.loads(path.read_text())
    for index, cell in enumerate(notebook["cells"]):
        if cell["cell_type"] == "code":
            compile("".join(cell["source"]), f"cell {index}", "exec")
