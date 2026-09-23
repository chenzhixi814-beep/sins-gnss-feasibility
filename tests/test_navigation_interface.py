from pathlib import Path

import yaml

from sins_feas.navigation_interface import (
    ERROR_CODES,
    FAULT_CODES,
    _truth,
    boundary_continuity,
    expected_alignment_window,
    load_navigation_interface_config,
    resolved_matrix,
)


def test_navigation_interface_matrix_is_fixed_and_complete():
    cfg, source = load_navigation_interface_config("configs/navigation_interface.yaml")
    assert source == Path("configs/navigation_interface.yaml").resolve()
    matrix = resolved_matrix(cfg)
    assert len(matrix) == 12
    assert [case["alignment_enum"] for case in matrix[::2]] == list(range(1, 7))
    assert {case["navigation_mode"] for case in matrix} == {"sins", "integrated"}
    assert {case["alignment_trajectory"] for case in matrix} == set(cfg["alignment_modes"])
    assert all(case["alignment_trajectory"] == case["alignment_mode"] for case in matrix)
    assert len({tuple(case["expected_alignment_window_samples"]) for case in matrix}) > 2


def test_configuration_disallows_errors(tmp_path):
    cfg = yaml.safe_load(Path("configs/navigation_interface.yaml").read_text())
    cfg["errors"]["enabled"] = True
    path = tmp_path / "bad.yaml"
    path.write_text(yaml.safe_dump(cfg))
    try:
        load_navigation_interface_config(path)
    except ValueError as exc:
        assert "requires every error" in str(exc)
    else:
        raise AssertionError("error-enabled suite was accepted")


def test_algorithm_status_and_fault_codes_are_distinct():
    assert {0, 1, 2, 3, 4, 5}.isdisjoint(FAULT_CODES)
    assert {6, 7, 8, 9, 10, 19, 255} <= FAULT_CODES
    assert ERROR_CODES[5] == "SINS_GNSS_CONVERGENT"
    assert ERROR_CODES[6] == "SINS_GNSS_DIVERGENT"


def test_six_truths_are_single_continuous_generated_trajectories():
    cfg, _ = load_navigation_interface_config("configs/navigation_interface.yaml")
    hz = cfg["sampling"]["imu_hz"]
    for kind in cfg["alignment_modes"]:
        imu, truth, boundary = _truth(cfg, kind)
        continuity = boundary_continuity(truth, boundary, hz)
        assert len(imu) == len(truth)
        assert boundary == sum(
            round(segment["duration_s"] * hz)
            for segment in cfg["trajectories"][kind]["alignment_segments"]
        )
        assert continuity["velocity_step_mps"] <= 3.0 / hz + 1e-12
        assert continuity["attitude_step_rad"] <= 2.0 * 3.141592653589793 / 180 / hz + 1e-12


def test_alignment_windows_follow_each_algorithm_mechanism():
    cfg, _ = load_navigation_interface_config("configs/navigation_interface.yaml")
    windows = {mode: expected_alignment_window(cfg, mode) for mode in cfg["alignment_modes"]}
    assert windows["all_external"] == (1, 1)
    assert windows["coarse"][0] == cfg["durations"]["coarse_s"] * 200
    assert windows["external_fine"][0] == cfg["durations"]["fine_s"] * 200
    assert windows["coarse_fine"][0] == sum(
        cfg["durations"][key] for key in ("coarse_s", "fine_s")
    ) * 200
    assert windows["transfer"][0] > cfg["durations"]["transfer_s"] * 200
