"""YAML-driven whole-trial native calls, isolated in one process per trial."""

from __future__ import annotations

import ctypes
import json
import os
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
from typing import Any

import numpy as np

from .generation import _initial_avp
from .navigation_errors import (
    ERROR_LABELS,
    calculate_errors,
    navigation_html,
    render_alignment_table,
    render_error_plot,
    series_from_file,
)
from .observation_plots import observation_series, render_observation_browser
from .progress import Progress
from .run import _sha, _write_index, _write_json, generate_run, trial_directory

PROJECT = Path(__file__).resolve().parents[2]
DEFAULT_JOBS = min(4, os.cpu_count() or 1)
PARAM_SCALARS = ("Freq_IMU", "Freq_timeupdate", "Freq_meaupdate", "Freq_master_update",
                 "Duration_CA", "Duration_FA", "Duration_TA")
ENUMS = {
    "AlignMode": ("all_external", "yaw_external", "coarse", "coarse_fine",
                  "external_fine", "transfer"),
    "Imu_Data_Mode": ("fur", "rfu", "frd", "ubr", "dfr"),
    "Fix_mode": ("vp", "avp", "avped", "adaptive"),
    "Gps_Data_Mode": ("enu", "ecef", "pxyz_venu", "blh_vxyz"),
    "Pulse_Data_Trigger_Mode": ("external", "internal"),
}
COMMANDS = {"presins": 2, "sins": 3, "integrated": 4}
SWITCH_STATUS = {1: "executed", 2: "before_alignment", 3: "conflict",
                 4: "out_of_range", 5: "alignment_not_completed", 6: "already_elapsed"}
FLAG_NAMES = ("phase_command", "phase_response", "error_code", "output_written", "imu_sent",
              "master_sent", "gnss_sent", "counter_sins", "counter_kalman",
              "counter_gnss_pulse", "counter_gnss_data")
BOOL_NAMES = {"output_written", "imu_sent", "master_sent", "gnss_sent"}
AVP_COLUMNS = ["pitch_rad", "roll_rad", "yaw_rad", "VE_mps", "VN_mps", "VU_mps",
               "lat_rad", "lon_rad", "alt_m"]

FIELD_DESCRIPTIONS = {
    "initial_avp": "AVP initially bound from YAML, angular fields converted to radians",
    "origin_blha": "initial latitude rad, longitude rad, altitude m, azimuth rad",
    "initialization_return": "initial_navigation return (1 success, 0 failure)",
    "alignment_end_seen": "first actual ALIGNMENT_END received",
    "alignment_end_sample": "first ALIGNMENT_END global 1-based sample, or -1",
    "alignment_end_time_s": "first ALIGNMENT_END global time, or NaN",
    "alignment_attitude_rad": "SINSdata.Att at first ALIGNMENT_END, or NaN",
    "alignment_avp": "internal AVP at first ALIGNMENT_END, or NaN",
    "sample_index": "global 1-based input sample index",
    "time_s": "global time copied from physical IMU column 6",
    "state_avp": "post-call internal SINSdata Att, Venu, Lat/Lon/Alt",
    "output_avp": "refreshed NAVI_OUTPUT Att.ENUtoRFU_312, Avp_n.Vel/Pos; else NaN",
    "phase_command": "actual NAVI_PHASE_COMMAND submitted before call",
    "phase_response": "actual main_navigation return NAVI_PHASE_RESPONSE",
    "error_code": "post-call INTERNAL.NaviKfMat.Error_Code, including early returns",
    "output_written": "native navigation_output branch executed; not an accuracy verdict",
    "imu_sent": "IMU.Data_flg supplied (true for each physical input sample)",
    "master_sent": "valid master input supplied, not proof of consumption",
    "gnss_sent": "valid GNSS input supplied, not proof of measurement update",
    "counter_sins": "post-call SINSdata.Num_SINS without correction",
    "counter_kalman": "post-call NaviKfMat.Kalman_total_Cnt without correction",
    "counter_gnss_pulse": "post-call NaviKfMat.Pulse_Cnt without correction",
    "counter_gnss_data": "post-call NaviKfMat.Data_Cnt without correction",
    "gyro_bias_rad_s": "post-call SINSdata.Inseb, RFU rad/s",
    "accel_bias_mps2": "post-call SINSdata.Insdb, RFU m/s^2",
}


def native_parameters(instance: dict[str, Any], trajectory: dict[str, Any]
                      ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Pass all fourteen settings; convert only explicit degree-valued initial fields."""
    params = instance["init_params"]
    packed = np.array([*(params[key] for key in PARAM_SCALARS),
                       *params["level_arm_reciver"], *params["level_arm_master"],
                       *(values.index(params[key]) + 1 for key, values in ENUMS.items())],
                      dtype=np.float64)
    initial = instance["initial_input"]
    avp = initial["avp"]
    avp = trajectory["initial"] if avp["source"] == "trajectory_initial" else avp["value"]
    origin = initial["origin"]
    position = trajectory["initial"] if origin["source"] == "trajectory_initial" else origin
    blha = np.array([np.deg2rad(position["latitude_deg"]),
                     np.deg2rad(position["longitude_deg"]), position["altitude_m"],
                     np.deg2rad(origin["azimuth_deg"])], dtype=np.float64)
    return packed, np.ascontiguousarray(_initial_avp(avp)[:9]), blha


def build_wrapper() -> Path:
    """Always let CMake check freshness before any trial starts."""
    for command in (["cmake", "-S", str(PROJECT / "cpp"), "-B", str(PROJECT / "build")],
                    ["cmake", "--build", str(PROJECT / "build"), "--config", "Release"]):
        result = subprocess.run(command, capture_output=True, text=True, check=False)
        if result.returncode:
            raise RuntimeError(f"native build failed:\n{result.stdout}\n{result.stderr}")
    names = ("libsins_navigation_wrapper.so", "libsins_navigation_wrapper.dylib",
             "sins_navigation_wrapper.dll", "Release/sins_navigation_wrapper.dll")
    for name in names:
        path = PROJECT / "build" / name
        if path.is_file():
            return path.resolve()
    raise FileNotFoundError("CMake did not produce the navigation wrapper")


def _atomic_npz(path: Path, arrays: dict[str, np.ndarray]) -> None:
    temporary = path.with_suffix(".tmp")
    with temporary.open("wb") as stream:
        np.savez_compressed(stream, **arrays)
    temporary.replace(path)


def run_trial(root: Path, instance_id: str, experiment: str, number: int,
              library: Path) -> None:
    """Worker entry point: called exactly once in a fresh interpreter."""
    config = json.loads((root / "config.normalized.json").read_text(encoding="utf-8"))
    instance = config["instances"][instance_id]
    directory = trial_directory(root, instance_id, experiment, number)
    params, initial, origin = native_parameters(instance, config["trajectories"][
        instance["trajectory"]])
    record_path = directory / "navigation_record.json"
    record = json.loads(record_path.read_text(encoding="utf-8"))
    with np.load(directory / "observations.npz", allow_pickle=False) as saved:
        imu, master, gnss = [np.ascontiguousarray(saved[name], dtype=np.float64)
                             for name in ("imu", "master", "gnss")]
        master_valid, gnss_valid = [np.ascontiguousarray(saved[name], dtype=np.uint8)
                                    for name in ("master_valid", "gnss_valid")]
    n = len(imu)
    if (imu.shape != (n, 7) or master.shape != (n, 10) or gnss.shape != (n, 7)
            or master_valid.shape != (n,) or gnss_valid.shape != (n,)):
        raise ValueError("invalid observation array shapes")
    control = instance["control"]
    switches = np.array([[item["time_basis"] == "alignment_end",
                          round(item["at_s"] * params[0]), COMMANDS[item["mode"]]]
                         for item in control["switches"]], dtype=np.int64).reshape(-1, 3)
    switch_results = np.zeros((len(switches), 2), dtype=np.int64)
    values = np.full((n, 24), np.nan, dtype=np.float64)
    flags = np.zeros((n, 11), dtype=np.int64)
    event = np.full(14, np.nan, dtype=np.float64)
    native = ctypes.CDLL(str(library)).run_navigation_trial
    double = np.ctypeslib.ndpointer(dtype=np.float64, flags="C_CONTIGUOUS")
    integer = np.ctypeslib.ndpointer(dtype=np.int64, flags="C_CONTIGUOUS")
    byte = np.ctypeslib.ndpointer(dtype=np.uint8, flags="C_CONTIGUOUS")
    native.argtypes = [double, double, double, ctypes.c_int, ctypes.c_int64, integer, integer,
                       ctypes.c_int64, double, double, double, byte, byte, double, integer, double]
    native.restype = ctypes.c_int
    print(f"initialization=1, samples={n}, instance={instance_id}, {experiment}/{number}",
          flush=True)
    initialized = native(params, initial, origin, COMMANDS[control["after_alignment"]],
                         len(switches), switches, switch_results, n, imu, master, gnss,
                         master_valid, gnss_valid, values, flags, event)
    navigation = {"sample_index": np.arange(1, n + 1, dtype=np.int64),
                  "time_s": imu[:, 6], "state_avp": values[:, :9],
                  "output_avp": values[:, 9:18], "gyro_bias_rad_s": values[:, 18:21],
                  "accel_bias_mps2": values[:, 21:24]}
    for index, name in enumerate(FLAG_NAMES):
        navigation[name] = flags[:, index].astype(np.bool_ if name in BOOL_NAMES else np.int64)
    alignment = {"initial_avp": initial, "origin_blha": origin,
                 "initialization_return": np.array(initialized, dtype=np.int64),
                 "alignment_end_seen": np.array(event[0] >= 1, dtype=np.bool_),
                 "alignment_end_sample": np.array(event[0], dtype=np.int64),
                 "alignment_end_time_s": event[1], "alignment_attitude_rad": event[2:5],
                 "alignment_avp": event[5:14]}
    for name, arrays in (("navigation", navigation), ("alignment", alignment)):
        _atomic_npz(directory / f"{name}.npz", arrays)
    truth_path = root / "trajectories" / instance["trajectory"] / "truth.npz"
    with np.load(truth_path, allow_pickle=False) as truth_saved:
        errors = calculate_errors(truth_saved["avp"], navigation, alignment)
    _atomic_npz(directory / "navigation_errors.npz", errors)
    record.update(status="complete", initialization_calls=1, initialization_return=initialized,
                  main_navigation_calls=n, alignment_end_sample=int(event[0]),
                  after_alignment={"mode": control["after_alignment"],
                                   "sample": int(event[0]) + 1 if event[0] >= 1 else None,
                                   "status": ("executed" if 1 <= event[0] < n else
                                              "out_of_range" if event[0] == n else
                                              "alignment_not_completed")},
                  switches=[{**item, "resolved_sample": int(result[0]),
                             "status": SWITCH_STATUS[int(result[1])]}
                            for item, result in zip(control["switches"], switch_results,
                                                    strict=True)],
                  fields={name: {key: {"dtype": str(np.asarray(value).dtype),
                                       "shape": list(np.shape(value)),
                                       "description": FIELD_DESCRIPTIONS[key]}
                                  for key, value in arrays.items()}
                          for name, arrays in (("alignment", alignment),
                                               ("navigation", navigation))},
                  files={name: {"file": name, "sha256": _sha(directory / name)}
                         for name in ("alignment.npz", "navigation.npz",
                                      "navigation_errors.npz")})
    _write_json(record_path, record)
    print(f"completed: initialization_return={initialized}, alignment_sample={int(event[0])}",
          flush=True)


def _launch(root: Path, trial: dict[str, Any], library: Path,
            config: dict[str, Any], provenance: dict[str, Any]) -> dict[str, Any]:
    directory = trial_directory(root, trial["instance"], trial["experiment"], trial["number"])
    record_path = directory / "navigation_record.json"
    instance = config["instances"][trial["instance"]]
    params, initial, origin = native_parameters(instance,
                                               config["trajectories"][instance["trajectory"]])
    record = {"status": "running", "instance": trial["instance"],
              "experiment": trial["experiment"], "number": trial["number"],
              "init_params": instance["init_params"], "native_parameters": params.tolist(),
              "initial_avp": initial.tolist(), "origin_blha": origin.tolist(),
              "control": instance["control"], "provenance": provenance,
              "input_sha256": _sha(directory / "observations.npz"),
              "initialization_calls": None, "main_navigation_calls": None,
              "avp_columns": AVP_COLUMNS, "gnss_placeholders": {"dop": 1.0, "satellites": 8},
              "master_unavailable_fields": {"omgxyz_master": [0, 0, 0],
                                             "accxyz_master": [0, 0, 0]},
              "conclusion_scope": "raw execution records; no health or accuracy assessment"}
    _write_json(record_path, record)
    log = directory / "navigation.log"
    exit_code = None
    try:
        with log.open("w", encoding="utf-8") as stream:
            process = subprocess.run(
                [sys.executable, "-m", "sins_feas.navigation", str(root), trial["instance"],
                 trial["experiment"], str(trial["number"]), str(library)],
                stdout=stream, stderr=subprocess.STDOUT, check=False)
        exit_code = process.returncode
        record = json.loads(record_path.read_text(encoding="utf-8"))
        if exit_code != 0 or record["status"] != "complete":
            raise RuntimeError(f"navigation process exit code {exit_code}; see navigation.log")
        verify_trial(directory)
    except Exception as exc:  # noqa: BLE001 - retain every failed process and continue others
        record.update(status="failed", error=f"{type(exc).__name__}: {exc}")
        with log.open("a", encoding="utf-8") as stream:
            stream.write(record["error"] + "\n")
    record.update(exit_code=exit_code, log_sha256=_sha(log))
    _write_json(record_path, record)
    return {"status": record["status"], "exit_code": exit_code,
            "record": record_path.relative_to(root).as_posix(), "sha256": _sha(record_path),
            "log": log.relative_to(root).as_posix(), "log_sha256": _sha(log),
            "files": {name: {**item, "file": (directory / name).relative_to(root).as_posix()}
                      for name, item in record.get("files", {}).items()},
            "error": record.get("error")}


def verify_trial(directory: Path) -> None:
    """Check saved evidence integrity without assessing numerical health or accuracy."""
    record = json.loads((directory / "navigation_record.json").read_text(encoding="utf-8"))
    if _sha(directory / "observations.npz") != record["input_sha256"]:
        raise ValueError("navigation input hash mismatch")
    for item in record["files"].values():
        if _sha(directory / item["file"]) != item["sha256"]:
            raise ValueError("navigation artifact hash mismatch")
    with np.load(directory / "navigation_errors.npz", allow_pickle=False) as errors:
        if (errors["avp_error"].shape[1] != 9 or
                not np.all(np.isnan(errors["avp_error"][~errors["output_valid"]]))):
            raise ValueError("navigation error shape or invalid mask mismatch")
    with (np.load(directory / "observations.npz", allow_pickle=False) as obs,
          np.load(directory / "navigation.npz", allow_pickle=False) as nav,
          np.load(directory / "alignment.npz", allow_pickle=False) as alignment):
        n = len(obs["imu"])
        if record["initialization_calls"] != 1 or record["main_navigation_calls"] != n:
            raise ValueError("native call count mismatch")
        for name, arrays in (("navigation", nav), ("alignment", alignment)):
            if set(arrays.files) != set(record["fields"][name]):
                raise ValueError("navigation field manifest mismatch")
            for key, field in record["fields"][name].items():
                if (str(arrays[key].dtype) != field["dtype"] or
                        list(arrays[key].shape) != field["shape"]):
                    raise ValueError(f"{name}.{key}: dtype/shape mismatch")
        np.testing.assert_array_equal(nav["sample_index"], np.arange(1, n + 1))
        np.testing.assert_array_equal(nav["imu_sent"], np.ones(n, dtype=bool))
        expected_commands = np.ones(n, dtype=np.int64)
        changes = {item["resolved_sample"]: COMMANDS[item["mode"]]
                   for item in record["switches"] if item["status"] == "executed"}
        after = record["after_alignment"]
        if after["status"] == "executed":
            changes[after["sample"]] = COMMANDS[after["mode"]]
        current = 1
        for index in range(n):
            current = changes.get(index + 1, current)
            expected_commands[index] = current
        np.testing.assert_array_equal(nav["phase_command"], expected_commands)
        np.testing.assert_array_equal(nav["time_s"], obs["imu"][:, 6])
        np.testing.assert_array_equal(nav["master_sent"], obs["master_valid"])
        np.testing.assert_array_equal(nav["gnss_sent"], obs["gnss_valid"])
        if not np.all(np.isnan(nav["output_avp"][~nav["output_written"]])):
            raise ValueError("unwritten output must be NaN")
        events = np.flatnonzero(nav["phase_response"] == 2)
        sample = int(alignment["alignment_end_sample"])
        if sample != (int(events[0]) + 1 if len(events) else -1):
            raise ValueError("alignment event mismatch")
        if bool(alignment["alignment_end_seen"]) != (sample >= 1):
            raise ValueError("alignment event flag mismatch")
        if sample < 1 and not all(np.all(np.isnan(alignment[key])) for key in
                                  ("alignment_end_time_s", "alignment_attitude_rad",
                                   "alignment_avp")):
            raise ValueError("absent alignment event must retain NaN results")
        if sample >= 1:
            np.testing.assert_array_equal(alignment["alignment_avp"], nav["state_avp"][sample-1])
            if alignment["alignment_end_time_s"] != nav["time_s"][sample-1]:
                raise ValueError("alignment time mismatch")


def navigate_run(config_path: str | Path, output_root: str | Path = "runs", *,
                 run_name: str | None = None, jobs: int = DEFAULT_JOBS,
                 progress: Progress | None = None) -> Path:
    """Generate once, then launch at most jobs independent sequential trial processes."""
    if isinstance(jobs, bool) or not isinstance(jobs, int) or jobs < 1:
        raise ValueError("jobs must be a positive integer")
    progress = progress or Progress()
    progress.stage("Native build", 1)
    library = build_wrapper()
    progress.advance()
    root = generate_run(config_path, output_root, run_name=run_name,
                        progress=progress).resolve()
    config = json.loads((root / "config.normalized.json").read_text(encoding="utf-8"))
    metadata = json.loads((root / "manifest.json").read_text(encoding="utf-8"))
    provenance = {"wrapper_abi": 1, "library_sha256": _sha(library),
                  "source_sha256": {p.relative_to(PROJECT).as_posix(): _sha(p) for p in
                                    [Path(__file__), Path(__file__).with_name("navigation_errors.py"),
                                     *sorted((PROJECT / "cpp").glob("*.cpp")),
                                     *sorted((PROJECT / "cpp").glob("*.h")),
                                     PROJECT / "cpp/CMakeLists.txt"]}}
    metadata.update(command="navigate", navigation={"jobs": jobs, **provenance},
                    conclusion_scope="truth, observations and raw navigation; no health or accuracy claim")
    generation_status = metadata["status"]
    metadata["status"] = "navigating"
    _write_json(root / "manifest.json", metadata)
    tasks = [trial for trial in metadata["trials"] if trial["status"] == "complete"]
    progress.stage("Navigation trials", len(tasks))
    with ThreadPoolExecutor(max_workers=jobs) as executor:
        futures = {executor.submit(_launch, root, trial, library, config, provenance): trial
                   for trial in tasks}
        for future in as_completed(futures):
            trial = futures[future]
            trial["navigation"] = future.result()
            _write_json(root / "manifest.json", metadata)
            progress.advance()
    for trial in metadata["trials"]:
        if trial["status"] != "complete":
            trial["navigation"] = {"status": "skipped", "error": "observation generation failed"}
    failures = [trial for trial in tasks if trial["navigation"]["status"] != "complete"]
    metadata["status"] = "complete_with_failures" if failures else generation_status
    metadata["integrity"]["errors"].extend(
        f"{item['navigation']['record']}: {item['navigation']['error']}" for item in failures)
    metadata["integrity"]["passed"] = not metadata["integrity"]["errors"]
    metadata["integrity"].update(navigation_expected=len(tasks),
                                navigation_recorded=len(tasks), navigation_failed=len(failures))
    progress.stage("Navigation errors and plots", len(metadata["cases"]) *
                   (len(ERROR_LABELS) + 2))
    for case_id, case in metadata["cases"].items():
        trials = [item for item in metadata["trials"] if item["instance"] == case_id]
        series = []
        for item in trials:
            label = f"{item['experiment']} #{item['number']:04d}"
            if item["navigation"]["status"] == "complete":
                file = item["navigation"]["files"]["navigation_errors.npz"]["file"]
                data = series_from_file(root / file)
            else:
                data = {"time_s": np.empty(0), "output_valid": np.empty(0, dtype=bool),
                        "avp_error": np.empty((0, 9)), "alignment_valid": np.array(False),
                        "alignment_sample": np.array(-1),
                        "alignment_attitude_error_deg": np.full(3, np.nan),
                        "trial_status": item["navigation"]["status"]}
            series.append((label, data))
        case["output_plots"] = {}
        plot_names = ["alignment_attitude_error", *ERROR_LABELS]
        for kind in plot_names:
            relative = f"cases/{case_id}/plots/output/{kind}.png"
            output = root / relative
            try:
                if kind == "alignment_attitude_error":
                    render_alignment_table(series, output)
                else:
                    render_error_plot(kind, series, output)
                case["output_plots"][kind] = {"status": "complete", "file": relative,
                                               "sha256": _sha(output)}
            except Exception as exc:  # noqa: BLE001 - retain other evidence
                case["output_plots"][kind] = {"status": "failed", "file": None,
                                               "sha256": None,
                                               "error": f"{type(exc).__name__}: {exc}"}
                metadata["integrity"]["errors"].append(f"case {case_id}: {kind}: {exc}")
            progress.advance()
        if case["interactive"]["status"] == "complete":
            try:
                trajectory = metadata["trajectories"][case["trajectory"]]
                with np.load(root / trajectory["file"], allow_pickle=False) as truth:
                    origin = truth["avp"][0, 6:9]
                observations = [(f"{item['experiment']} #{item['number']:04d}",
                                 observation_series(root / item["file"], origin))
                                for item in metadata["trials"] if item["instance"] == case_id
                                and item["status"] == "complete"]
                output = root / case["interactive"]["file"]
                render_observation_browser(case_id, observations, root / trajectory["segments"],
                                           trajectory["final_time_s"], output,
                                           navigation_section=navigation_html(
                                               series, trajectory["final_time_s"],
                                               root / trajectory["segments"]))
                case["interactive"]["sha256"] = _sha(output)
            except Exception as exc:  # noqa: BLE001 - report browser failure
                case["interactive"].update(status="failed", error=f"{type(exc).__name__}: {exc}")
                metadata["integrity"]["errors"].append(f"case {case_id}: interactive: {exc}")
        progress.advance()
    metadata["integrity"]["passed"] = not metadata["integrity"]["errors"]
    if metadata["integrity"]["errors"]:
        metadata["status"] = "complete_with_failures"
    _write_index(root / "index.md", metadata, config)
    metadata["index"]["sha256"] = _sha(root / "index.md")
    _write_json(root / "manifest.json", metadata)
    return root


if __name__ == "__main__":
    run_trial(Path(sys.argv[1]), sys.argv[2], sys.argv[3], int(sys.argv[4]), Path(sys.argv[5]))
