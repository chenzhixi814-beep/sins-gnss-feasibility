from __future__ import annotations

import ast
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

from sins_feas import navigation, run
from sins_feas.config import load_config, parse_config
from sins_feas.generation import TARGET_SIZE, generate_trajectories, generate_trial
from sins_feas.geodesy import perturb_position
from sins_feas.navigation_errors import calculate_errors, navigation_html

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


@pytest.fixture
def nav_config():
    config = load_config(ROOT / "configs/simulation.yaml")
    trajectory = copy.deepcopy(config["trajectories"]["stationary"])
    trajectory["sampling"]["imu_hz"] = 20
    trajectory["stages"] = [{"id": "short", "segments": [
        {"type": "uniform", "duration_s": 0.4}]}]
    config["trajectories"] = {"short": trajectory}
    instance = copy.deepcopy(config["instances"]["stationary_reference"])
    instance["trajectory"] = "short"
    instance["init_params"].update(Freq_IMU=20, Freq_timeupdate=20, Freq_meaupdate=5,
                                   Freq_master_update=10, Duration_CA=1, Duration_FA=1,
                                   Duration_TA=1)
    instance["control"] = {"after_alignment": "integrated", "switches": [
        {"time_basis": "global", "at_s": 0.05, "mode": "sins"},
        {"time_basis": "global", "at_s": 0.1, "mode": "sins"},
        {"time_basis": "global", "at_s": 0.15, "mode": "sins"},
        {"time_basis": "alignment_end", "at_s": 0.1, "mode": "presins"},
        {"time_basis": "global", "at_s": 0.2, "mode": "sins"},
        {"time_basis": "alignment_end", "at_s": 0, "mode": "presins"},
        {"time_basis": "alignment_end", "at_s": 1, "mode": "presins"},
        {"time_basis": "global", "at_s": 0, "mode": "presins"},
    ]}
    instance["errors"] = {"noise": {
        "enabled": True, "activation": {"mode": "full"}, "target": "imu.gyro_additive",
        "unit": "deg/h", "typical": [0.1, 0.2, 0.3], "axis": "t",
        "models": [{"id": "white", "type": "gaussian", "mean": [0, 0, 0],
                    "sigma": [0.1, 0.2, 0.3]}]}}
    instance["experiments"] = {"zero": {"enabled": True}, "typical": {"enabled": True},
                               "monte_carlo": {"enabled": True, "runs": 2}}
    config["instances"] = {"external": instance, "unfinished": copy.deepcopy(instance)}
    config["instances"]["unfinished"]["init_params"]["AlignMode"] = "transfer"
    config["instances"]["unfinished"]["init_params"]["Pulse_Data_Trigger_Mode"] = "internal"
    return config


@pytest.fixture
def library():
    return navigation.build_wrapper()


def fast_plots(monkeypatch):
    # Scheduling tests retain real data generation; chart rendering has its own tests.
    def saved(*args, **kwargs):
        output = args[-1]
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text("plot fixture", encoding="utf-8")
    for name in ("render_truth_plot", "render_truth_browser", "render_observation_plot",
                 "render_observation_browser"):
        monkeypatch.setattr(run, name, saved)


def assert_documented_arrays(path: Path, n: int) -> None:
    document = (ROOT / "docs/npz_data_format.md").read_text()
    section = document.split(f"## {path.name}\n", 1)[1].split("\n## ", 1)[0]
    declared = re.findall(r"^\| ([a-z_][a-z_0-9]*) \| (float64|int64|bool) \| (\([^|]+?\)|\(\)) \|",
                          section, re.MULTILINE)
    with np.load(path, allow_pickle=False) as arrays:
        if path.name != "errors.npz":
            assert set(arrays.files) == {key for key, _, _ in declared}
        for key, dtype, shape in declared:
            dimensions = shape.replace("N+1", str(n + 1)).replace("N", str(n))
            assert arrays[key].dtype == np.dtype(dtype)
            assert arrays[key].shape == ast.literal_eval(dimensions)
        if path.name == "errors.npz":
            for key in arrays:
                assert arrays[key].dtype == np.float64
                assert arrays[key].shape[0] == n + 1


def test_serial_parallel_protocol_and_control(nav_config, tmp_path, monkeypatch, library):
    fast_plots(monkeypatch)
    config_path = tmp_path / "config.yaml"
    config_path.write_text(source_yaml(nav_config), encoding="utf-8")
    serial = navigation.navigate_run(config_path, tmp_path, run_name="serial", jobs=1)
    old = {p.relative_to(serial): hashlib.sha256(p.read_bytes()).hexdigest()
           for p in serial.rglob("*") if p.is_file()}
    parallel = navigation.navigate_run(config_path, tmp_path, run_name="parallel", jobs=4)
    metadata = json.loads((parallel / "manifest.json").read_text())
    assert metadata["status"] == "complete"
    assert metadata["integrity"]["passed"]
    assert len(metadata["trials"]) == 8
    assert metadata["integrity"]["navigation_expected"] == 8
    index = (parallel / "index.md").read_text()
    for trial in metadata["trials"]:
        folder = run.trial_directory(parallel, trial["instance"], trial["experiment"],
                                     trial["number"])
        assert (folder / "observations.npz").relative_to(parallel).as_posix() == trial["file"]
        assert trial["navigation"]["record"] in index
        assert trial["navigation"]["exit_code"] == 0
        assert not (folder / "0001").exists()
        record = json.loads((folder / "navigation_record.json").read_text())
        assert record["init_params"] == nav_config["instances"][trial["instance"]]["init_params"]
        assert record["initialization_calls"] == 1
        assert record["main_navigation_calls"] == 8
        for name in ("observations.npz", "errors.npz", "navigation.npz", "alignment.npz",
                     "navigation_errors.npz"):
            assert_documented_arrays(folder / name, 8)
            with (np.load(folder / name, allow_pickle=False) as one,
                  np.load(serial / folder.relative_to(parallel) / name, allow_pickle=False) as two):
                assert one.files == two.files
                for key in one:
                    np.testing.assert_array_equal(one[key], two[key])
                    assert not one[key].dtype.hasobject
        with (np.load(folder / "navigation.npz", allow_pickle=False) as nav,
              np.load(folder / "alignment.npz", allow_pickle=False) as align):
            assert nav["time_s"].dtype == np.float64
            assert nav["phase_command"].dtype == np.int64
            assert nav["output_written"].dtype == np.bool_
            assert nav["state_avp"].shape == (8, 9)
            assert nav["gyro_bias_rad_s"].shape == (8, 3)
            assert align["initialization_return"].shape == ()
            assert align["alignment_end_seen"].dtype == np.bool_
            if trial["instance"] == "external":
                assert align["alignment_end_sample"] == 1
                assert align["alignment_end_time_s"] == pytest.approx(0.05)
                np.testing.assert_array_equal(nav["phase_command"], [1, 4, 4, 3, 3, 3, 3, 3])
                assert record["after_alignment"]["sample"] == 2
                assert [item["status"] for item in record["switches"]] == [
                    "before_alignment", "conflict", "conflict", "conflict", "executed",
                    "already_elapsed", "out_of_range", "out_of_range"]
                np.testing.assert_array_equal(align["alignment_avp"], nav["state_avp"][0])
            else:
                assert align["alignment_end_sample"] == -1
                assert not align["alignment_end_seen"]
                assert np.isnan(align["alignment_avp"]).all()
                assert np.isnan(align["alignment_end_time_s"])
                assert np.isnan(nav["output_avp"]).all()
                assert not nav["output_written"].any()
                assert record["after_alignment"]["status"] == "alignment_not_completed"
        with np.load(folder / "errors.npz", allow_pickle=False) as errors:
            assert set(errors) == {f"error_{target.replace('.', '_')}" for target in TARGET_SIZE} | {
                "flexure_rate_arcmin_s", "source_noise"}
            assert errors["source_noise"].shape == (9, 3)
            for target, size in TARGET_SIZE.items():
                array = errors[f"error_{target.replace('.', '_')}"]
                assert array.shape == (9, size)
                assert array.dtype == np.float64
    assert_documented_arrays(parallel / "trajectories/short/truth.npz", 8)
    for case in metadata["cases"].values():
        assert len(case["output_plots"]) == 10
        assert all(item["status"] == "complete" and
                   hashlib.sha256((parallel / item["file"]).read_bytes()).hexdigest()
                   == item["sha256"] for item in case["output_plots"].values())
    assert old == {p.relative_to(serial): hashlib.sha256(p.read_bytes()).hexdigest()
                   for p in serial.rglob("*") if p.is_file()}
    with pytest.raises(FileExistsError):
        navigation.navigate_run(config_path, tmp_path, run_name="serial", jobs=1)
    # Execute the published reading example against all six NPZ artifacts.
    document = (ROOT / "docs/npz_data_format.md").read_text()
    example = document.split("```python\n", 1)[1].split("```", 1)[0]
    exec(compile(example, "npz_data_format.md", "exec"),  # noqa: S102 - trusted repo example
         {"run_dir": parallel, "trajectory_id": "short", "instance_id": "external"})


def test_process_crash_retained_and_other_trials_continue(nav_config, tmp_path, monkeypatch,
                                                          library):
    fast_plots(monkeypatch)
    path = tmp_path / "config.yaml"
    path.write_text(source_yaml(nav_config), encoding="utf-8")
    original = subprocess.run

    def crash_one(command, **kwargs):
        if command[2] == "sins_feas.navigation" and command[5] == "zero":
            return original([sys.executable, "-c", "import os; os._exit(23)"], **kwargs)
        return original(command, **kwargs)

    monkeypatch.setattr(navigation.subprocess, "run", crash_one)
    root = navigation.navigate_run(path, tmp_path, run_name="crash", jobs=4)
    metadata = json.loads((root / "manifest.json").read_text())
    assert metadata["status"] == "complete_with_failures"
    assert not metadata["integrity"]["passed"]
    assert metadata["integrity"]["navigation_failed"] == 2
    for trial in metadata["trials"]:
        result = trial["navigation"]
        if trial["experiment"] == "zero":
            assert result["status"] == "failed" and result["exit_code"] == 23
            assert "exit code 23" in (root / result["log"]).read_text()
            record = json.loads((root / result["record"]).read_text())
            assert record["main_navigation_calls"] is None
        else:
            assert result["status"] == "complete" and result["exit_code"] == 0



@pytest.mark.parametrize("command", ["generate", "navigate"])
@pytest.mark.parametrize("option", ["--instance", "--experiment", "--mc-runs"])
def test_filters_removed(command, option, tmp_path):
    result = subprocess.run([sys.executable, "-m", "sins_feas", command,
                             "--output-root", str(tmp_path / "runs"), option, "zero"],
                            capture_output=True, text=True, check=False)
    assert result.returncode != 0
    assert "unrecognized arguments" in result.stderr
    assert not (tmp_path / "runs").exists()


def test_initial_parameters_are_yaml_driven(nav_config):
    instance = nav_config["instances"]["external"]
    trajectory = nav_config["trajectories"]["short"]
    for key, values in navigation.ENUMS.items():
        for index, value in enumerate(values, start=1):
            instance["init_params"][key] = value
            packed, initial, origin = navigation.native_parameters(instance, trajectory)
            assert packed[13 + list(navigation.ENUMS).index(key)] == index
    instance["initial_input"] = {
        "avp": {"source": "explicit", "value": {
            "attitude_deg": [1, 2, 3], "velocity_enu_mps": [4, 5, 6],
            "latitude_deg": 7, "longitude_deg": 8, "altitude_m": 9}},
        "origin": {"source": "explicit", "latitude_deg": 10, "longitude_deg": 11,
                   "altitude_m": 12, "azimuth_deg": 13}}
    packed, initial, origin = navigation.native_parameters(instance, trajectory)
    np.testing.assert_allclose(initial, [*np.deg2rad([1, 2, 3]), 4, 5, 6,
                                         *np.deg2rad([7, 8]), 9])
    np.testing.assert_allclose(origin, [*np.deg2rad([10, 11]), 12, np.deg2rad(13)])
    np.testing.assert_array_equal(packed[:7], [instance["init_params"][key]
                                              for key in navigation.PARAM_SCALARS])
    instance["initial_input"]["avp"] = {"source": "trajectory_initial"}
    instance["initial_input"]["origin"] = {"source": "trajectory_initial", "azimuth_deg": 20}
    _, initial, origin = navigation.native_parameters(instance, trajectory)
    np.testing.assert_allclose(initial[6:9], origin[:3])
    assert origin[3] == np.deg2rad(20)


def test_native_boundary_mapping_and_mutable_input(tmp_path):
    # Independent native double checks every field at the actual C++ call boundary.
    harness = tmp_path / "boundary.cpp"
    harness.write_text(r'''
#include "navi_algorithm.h"
#include "navigation_wrapper.h"
#include <cassert>
#include <cmath>
#include <cstdint>
int calls = 0;
int trigger_mode = 1;
unsigned char initial_navigation(INITPARAMS* p, INTERNAL* s) {
    assert(p->Freq_IMU == 20 && p->Freq_timeupdate == 10 && p->Freq_meaupdate == 5);
    assert(p->Freq_master_update == 4 && p->Duration_CA == 3);
    assert(p->Duration_FA == 2 && p->Duration_TA == 1);
    for (int i=0; i<3; ++i) {
        assert(p->level_arm_reciver[i] == 7+i && p->level_arm_master[i] == 10+i);
    }
    assert(p->AlignMode == TRANSFER_SIX && p->Imu_Data_Mode == FRD_THR);
    assert(p->Fix_mode == AVPED_THR && p->Gps_Data_Mode == ECEF_TWO);
    assert(p->Pulse_Data_Trigger_Mode == trigger_mode);
    s->SINSdata.IsInitial = 1;
    return 1;
}
NAVI_PHASE_RESPONSE main_navigation(NAVI_INPUT* in, NAVI_OUTPUT* out, INTERNAL* s) {
    for (int i=0; i<3; ++i) {
        assert(in->Imu.OmgXYZ[i] == (1+i)*20);
        assert(in->Imu.AccXYZ[i] == (4+i)*20);
    }
    assert(in->Imu.Data_flg == 1);
    assert(in->Avp0[0] == (calls == 0 ? 1 : 99));
    assert(in->Origin_Gsys_BLHA[3] == 13);
    if (calls == 0) {
        assert(in->phase_command == ALIGNMENT_ONE);
        assert(in->master.data_update_flg == 1);
        assert(in->master.att_enu2rfu_312[2] == 12);
        assert(in->master.Venu[2] == 15 && in->master.alt == 18);
        assert(in->Gnss.Pulse_flg == (trigger_mode == 1));
        assert(in->Gnss.Data_flg == (trigger_mode == 1) && in->Gnss.LCT_flg == 1);
        assert(in->Gnss.Gps_Vel[0] == 21 && in->Gnss.Gps_Pos[2] == 26);
        assert(in->Gnss.H_dop == 1 && in->Gnss.V_dop == 1 && in->Gnss.P_dop == 1);
        assert(in->Gnss.SatsNum == 8);
    } else {
        assert(in->phase_command == SINS_THR);
        assert(in->master.data_update_flg == 0 && in->Gnss.Data_flg == 0);
    }
    in->Avp0[0] = 99;
    s->SINSdata.Att[0] = 42;
    s->SINSdata.Inseb[0] = 0.25;
    s->SINSdata.Insdb[0] = 0.5;
    s->SINSdata.Num_SINS = 17;
    s->NaviKfMat.Kalman_total_Cnt = 23;
    s->NaviKfMat.Pulse_Cnt = 4;
    s->NaviKfMat.Data_Cnt = 5;
    s->NaviKfMat.Error_Code = GPS_SHORT_TERM_LOSS;
    out->Att.ENUtoRFU_312[0] = 43;
    ++calls;
    return calls == 1 ? ALIGNMENT_END : STAERROR;
}
int main(int argc, char**) {
    trigger_mode = argc == 1 ? 1 : 2;
    double p[18] = {20,10,5,4,3,2,1,7,8,9,10,11,12,6,3,3,2,1};
    p[17] = trigger_mode;
    double avp[9] = {1}, origin[4] = {10,11,12,13};
    double imu[14] = {1,2,3,4,5,6,0.05,1,2,3,4,5,6,0.1};
    double master[20] = {10,11,12,13,14,15,16,17,18,0.05};
    double gnss[14] = {21,22,23,24,25,26,0.05};
    std::uint8_t valid[2] = {1,0};
    double values[48], event[14];
    std::int64_t flags[22];
    assert(run_navigation_trial(p,avp,origin,3,0,nullptr,nullptr,2,imu,master,gnss,
                                valid,valid,values,flags,event) == 1);
    assert(calls == 2 && event[0] == 1 && event[1] == 0.05);
    assert(event[2] == 42 && event[5] == 42);
    assert(values[0] == 42 && values[9] == 43 && values[18] == 0.25 && values[21] == 0.5);
    assert(std::isnan(values[24+9]));
    assert(flags[2] == 8 && flags[7] == 17 && flags[8] == 23);
    assert(flags[9] == 4 && flags[10] == 5 && flags[11+3] == 0);
}
''', encoding="utf-8")
    binary = tmp_path / "boundary"
    subprocess.run(["c++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-I", str(ROOT / "cpp"),
                    str(harness), str(ROOT / "cpp/navigation_wrapper.cpp"), "-o", str(binary)],
                   check=True, capture_output=True)
    subprocess.run([str(binary)], check=True)
    subprocess.run([str(binary), "internal"], check=True)


def test_runtime_switch_resolution_accepted(nav_config):
    instance = nav_config["instances"]["external"]
    instance["control"]["switches"] += [
        {"time_basis": "global", "at_s": 8, "mode": "sins"},
        {"time_basis": "global", "at_s": 0.1, "mode": "sins"}]
    parse_config(source_yaml(nav_config))
    instance["control"]["switches"][0]["at_s"] = 0.0123
    with pytest.raises(ValueError, match="off IMU grid"):
        parse_config(source_yaml(nav_config))


def test_sources_protocol_and_invalid_delayed_send(nav_config):
    instance = nav_config["instances"]["external"]
    instance["init_params"]["AlignMode"] = "transfer"
    instance["errors"] = {"delay": {"enabled": True, "activation": {"mode": "full"},
                                    "target": "master.delay", "unit": "s", "typical": [1],
                                    "axis": "n", "models": []}}
    trial = generate_trial(nav_config, generate_trajectories(nav_config), "external", "typical")
    assert trial.source_values["delay"].shape == (9, 1)
    assert np.isnan(trial.master[1, :9]).all()
    assert trial.master[1, 9] == pytest.approx(0.1)
    assert trial.master_read_time[1] == pytest.approx(-0.9)
    assert not trial.master_valid[1]


def test_navigate_cli_with_actual_plots(nav_config, tmp_path):
    nav_config["instances"] = {"external": nav_config["instances"]["external"]}
    for name, setting in nav_config["instances"]["external"]["experiments"].items():
        setting["enabled"] = name == "zero"
    path = tmp_path / "cli.yaml"
    path.write_text(source_yaml(nav_config), encoding="utf-8")
    result = subprocess.run([sys.executable, "-m", "sins_feas", "navigate", str(path),
                             "--output-root", str(tmp_path), "--run-name", "cli", "--jobs", "2"],
                            capture_output=True, text=True, check=True)
    root = Path(result.stdout.strip())
    metadata = json.loads((root / "manifest.json").read_text())
    assert metadata["command"] == "navigate"
    assert metadata["status"] == "complete"
    assert metadata["integrity"]["passed"]
    assert metadata["trials"][0]["file"] == "cases/external/zero/observations.npz"
    assert (root / "cases/external/zero/navigation.npz").is_file()
    assert (root / "cases/external/zero/navigation_errors.npz").is_file()
    assert "Navigation trials" in result.stderr
    assert result.stdout.strip() == str(root)
    for plot in metadata["cases"]["external"]["plots"].values():
        assert (root / plot["file"]).read_bytes().startswith(b"\x89PNG\r\n\x1a\n")
        assert "/plots/input/" in plot["file"]
    for plot in metadata["cases"]["external"]["output_plots"].values():
        assert (root / plot["file"]).read_bytes().startswith(b"\x89PNG\r\n\x1a\n")
        assert "/plots/output/" in plot["file"]
    browser = (root / metadata["cases"]["external"]["interactive"]["file"]).read_text()
    assert "Alignment attitude error" in browser
    assert not re.search(r"[\u3400-\u9fff]", browser)
    assert browser.count('data-error="') == 9
    assert ('</main></div><div class="workspace navigation-workspace">'
            '<aside class="sidebar"') in browser
    assert 'class="error-button active"' in browser
    assert "navigation-chart" in browser
    assert 'id="navigation-reset-view"' in browser
    assert '"family":"system-ui, sans-serif"' in browser


def test_navigation_error_sample_alignment_wrap_position_and_sparse_output():
    truth = np.zeros((5, 10))
    truth[:, 9] = np.arange(5)
    truth[:, 6:9] = [np.deg2rad(45), np.deg2rad(120), 100]
    truth[1, 0] = np.deg2rad(179)
    truth[2, 2] = np.deg2rad(-179)
    output = np.full((4, 9), np.nan)
    output[1] = truth[2, :9]
    output[1, 2] = np.deg2rad(179)
    output[1, 3:6] = [1, 2, 3]
    output[1, 6:9] = perturb_position(truth[2, 6:9], np.array([4, 5, 6]))
    navigation_data = {"sample_index": np.arange(1, 5), "time_s": np.arange(1., 5.),
                       "output_written": np.array([True, True, False, False]),
                       "output_avp": output}
    alignment = {"alignment_end_seen": np.array(True), "alignment_end_sample": np.array(1),
                 "alignment_attitude_rad": np.array([np.deg2rad(-179), 0, 0])}
    result = calculate_errors(truth, navigation_data, alignment)
    assert result["alignment_attitude_error_deg"][0] == pytest.approx(2)
    np.testing.assert_array_equal(result["output_valid"], [False, True, False, False])
    assert result["avp_error"][1, 2] == pytest.approx(-2)
    np.testing.assert_allclose(result["avp_error"][1, 3:9], [1, 2, 3, 4, 5, 6], atol=1e-6)
    assert np.isnan(result["avp_error"][[0, 2, 3]]).all()
    alignment["alignment_end_seen"] = np.array(False)
    alignment["alignment_end_sample"] = np.array(-1)
    incomplete = calculate_errors(truth, navigation_data, alignment)
    assert not incomplete["output_valid"].any()
    assert np.isnan(incomplete["alignment_attitude_error_deg"]).all()


def test_navigation_browser_layers_all_trials_and_reports_missing_data():
    data = {"time_s": np.array([1., 2.]), "output_valid": np.array([False, True]),
            "avp_error": np.array([[np.nan] * 9, list(range(9))], dtype=float),
            "alignment_valid": np.array(True), "alignment_sample": np.array(1),
            "alignment_attitude_error_deg": np.array([1., 2., 3.])}
    failed = {"time_s": np.empty(0), "output_valid": np.empty(0, dtype=bool),
              "avp_error": np.empty((0, 9)), "alignment_valid": np.array(False),
              "alignment_sample": np.array(-1),
              "alignment_attitude_error_deg": np.full(3, np.nan),
              "trial_status": "failed"}
    html = navigation_html([("zero #0001", data), ("typical #0001", data),
                            ("monte_carlo #0001", failed)])
    assert html.count('data-error="') == 9
    assert html.startswith('<div class="workspace navigation-workspace">'
                           '<aside class="sidebar"')
    assert "Attitude" in html and "Velocity" in html and "Position" in html
    assert 'item.classList.toggle("active", active)' in html
    assert 'id="navigation-reset-view"' in html
    assert 'const errorCount=3' in html
    assert "monte_carlo #0001" in html and "failed" in html
    assert "navigation-chart" in html
