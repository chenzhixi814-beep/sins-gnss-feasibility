from __future__ import annotations

import json
import math
import subprocess
from datetime import UTC, datetime
from itertools import pairwise
from pathlib import Path
from typing import Any

import matplotlib
import numpy as np
import yaml

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from .config import enum_value
from .observability import normalized_gramian, save_observability
from .pipeline import PROJECT_ROOT, algorithm_hashes, build_driver
from .study_analysis import (
    checkpoint_records,
    initialized_error_history,
    navigation_errors,
    plot_complete_run,
    plot_nine_panel,
    write_summary,
)
from .study_docs import write_run_readmes
from .study_model import (
    GeneratedInputs,
    generate_inputs,
    save_inputs,
)
from .truth_inspection import generate_study_truths


def load_study_config(path: str | Path) -> tuple[dict[str, Any], Path]:
    source = Path(path).resolve()
    cfg = yaml.safe_load(source.read_text(encoding="utf-8"))
    if not isinstance(cfg, dict):
        raise TypeError("study configuration root must be a mapping")
    required = {"study", "sampling", "site", "transfer_alignment", "ballistic", "errors",
                "gnss_health", "capability", "navigation"}
    missing = required - set(cfg)
    if missing:
        raise ValueError(f"study configuration missing sections: {sorted(missing)}")
    required_fields = {
        "study": {"output_root", "base_seed", "monte_carlo_runs"},
        "sampling": {"imu_hz", "time_update_hz", "gnss_hz", "master_hz"},
        "site": {"latitude_deg", "longitude_deg", "altitude_m"},
        "transfer_alignment": {"duration_s", "speed_mps", "mounting_arcmin",
                               "maneuvers", "wing_rock", "accel_decel"},
        "ballistic": {"duration_s", "nodes", "pure_sins_switches_s"},
        "errors": {"master", "slave_imu", "gnss", "flexure"},
        "gnss_health": {"baseline", "thresholds", "events"},
        "capability": {"gyro", "accelerometer"},
        "navigation": {"alignment", "imu_axes", "fix", "gnss_format", "trigger",
                       "receiver_lever_arm_m", "master_lever_arm_m"},
    }
    for section, fields in required_fields.items():
        if not isinstance(cfg[section], dict):
            raise TypeError(f"{section} must be a mapping")
        absent = fields - set(cfg[section])
        if absent:
            raise ValueError(f"{section} missing fields: {sorted(absent)}")
    sampling = cfg["sampling"]
    for key in ("imu_hz", "time_update_hz", "gnss_hz", "master_hz"):
        value = sampling[key]
        if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
            raise ValueError(f"sampling.{key} must be a positive integer")
    imu_hz = sampling["imu_hz"]
    for key in ("time_update_hz", "gnss_hz", "master_hz"):
        if imu_hz % sampling[key]:
            raise ValueError(f"sampling.{key} must divide sampling.imu_hz")
    for key in ("base_seed", "monte_carlo_runs"):
        value = cfg["study"][key]
        minimum = 0 if key == "base_seed" else 1
        if isinstance(value, bool) or not isinstance(value, int) or value < minimum:
            raise ValueError(f"study.{key} must be an integer >= {minimum}")
    quick_runs = cfg["study"].get("quick_runs")
    if quick_runs is not None and (isinstance(quick_runs, bool) or not isinstance(quick_runs, int)
                                   or quick_runs <= 0):
        raise ValueError("study.quick_runs must be a positive integer or null")
    for section, key in (("transfer_alignment", "duration_s"), ("ballistic", "duration_s")):
        value = float(cfg[section][key])
        if not math.isfinite(value) or value <= 0 or not math.isclose(value * imu_hz,
                                                                      round(value * imu_hz), abs_tol=1e-8):
            raise ValueError(f"{section}.{key} must be positive and align to IMU samples")
    nodes = cfg["ballistic"]["nodes"]
    if not isinstance(nodes, list) or len(nodes) < 2:
        raise ValueError("ballistic.nodes must contain at least two nodes")
    node_times = [float(node["time_s"]) for node in nodes]
    if not all(math.isfinite(value) for value in node_times):
        raise ValueError("ballistic node times must be finite")
    if any(later <= earlier for earlier, later in pairwise(node_times)):
        raise ValueError("ballistic node times must be strictly increasing")
    for index, node in enumerate(nodes):
        for key in ("speed_mps", "altitude_m"):
            if not math.isfinite(float(node[key])):
                raise ValueError(f"ballistic.nodes[{index}].{key} must be finite")
    duration = float(cfg["ballistic"]["duration_s"])
    switches = cfg["ballistic"]["pure_sins_switches_s"]
    if not isinstance(switches, list) or any(
        not math.isfinite(float(value)) or not 0 < float(value) < duration for value in switches
    ) or len(set(switches)) != len(switches):
        raise ValueError("ballistic.pure_sins_switches_s must be unique times inside navigation")
    if any(not math.isclose(float(value) * imu_hz, round(float(value) * imu_hz), abs_tol=1e-8)
           for value in switches):
        raise ValueError("ballistic.pure_sins_switches_s must align to IMU samples")
    nav = cfg["navigation"]
    supported = {"alignment": "transfer", "imu_axes": "rfu", "fix": "vp",
                 "gnss_format": "enu", "trigger": "external"}
    for key, value in supported.items():
        if nav.get(key) != value:
            raise ValueError(f"navigation.{key} must be {value} for this study generator")
    for key in ("receiver_lever_arm_m", "master_lever_arm_m"):
        arm = nav[key]
        if not isinstance(arm, list) or len(arm) != 3 or not all(
            math.isfinite(float(value)) for value in arm
        ):
            raise ValueError(f"navigation.{key} must contain three finite components")
    for group, keys in {
        "slave_imu": ("gyro_bias_sigma_dph", "gyro_arw_deg_sqrt_h", "accel_bias_sigma_ug",
                      "accel_vrw_ug_sqrt_hz"),
        "gnss": ("position_sigma_m", "velocity_sigma_mps"),
        "master": ("heading_sigma_deg", "horizontal_attitude_sigma_deg",
                   "velocity_sigma_mps", "fixed_delay_ms"),
        "flexure": ("sigma_arcmin",),
    }.items():
        for key in keys:
            value = float(cfg["errors"][group][key])
            if not math.isfinite(value) or value < 0:
                raise ValueError(f"errors.{group}.{key} must be finite and nonnegative")
    for group, key in (("gnss", "position_correlation_s"),):
        value = float(cfg["errors"][group][key])
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f"errors.{group}.{key} must be finite and positive")
    tau = cfg["errors"]["flexure"]["tau_s"]
    if not isinstance(tau, list) or len(tau) != 3 or any(
        not math.isfinite(float(value)) or float(value) <= 0 for value in tau
    ):
        raise ValueError("errors.flexure.tau_s must contain three positive values")
    delay = cfg["errors"]["master"]["random_delay_ms"]
    if not isinstance(delay, list) or len(delay) != 2 or any(
        not math.isfinite(float(value)) or float(value) < 0 for value in delay
    ) or delay[1] < delay[0]:
        raise ValueError("errors.master.random_delay_ms must be an ordered nonnegative range")
    for key in ("speed_mps",):
        value = float(cfg["transfer_alignment"][key])
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f"transfer_alignment.{key} must be positive and finite")
    mounting = cfg["transfer_alignment"]["mounting_arcmin"]
    if not isinstance(mounting, list) or len(mounting) != 3 or any(
        not math.isfinite(float(value)) for value in mounting
    ):
        raise ValueError("transfer_alignment.mounting_arcmin must contain three finite values")
    if float(cfg["ballistic"]["nodes"][-1]["time_s"]) != float(cfg["ballistic"]["duration_s"]):
        raise ValueError("last ballistic node must equal ballistic duration")
    first_node = cfg["ballistic"]["nodes"][0]
    if float(first_node["time_s"]) != 0.0:
        raise ValueError("first ballistic node must start at zero")
    if float(first_node["speed_mps"]) != float(cfg["transfer_alignment"]["speed_mps"]):
        raise ValueError("ballistic starting speed must equal transfer-alignment ending speed")
    if float(first_node["altitude_m"]) != float(cfg["site"]["altitude_m"]):
        raise ValueError("ballistic starting altitude must equal alignment altitude")
    expected_maneuvers = {"uniform", "wing_rock", "accel_decel", "accel_decel_wing_rock"}
    maneuvers = cfg["transfer_alignment"]["maneuvers"]
    if len(maneuvers) != 4 or set(maneuvers) != expected_maneuvers:
        raise ValueError("transfer_alignment.maneuvers must contain each of the four study maneuvers")
    cfg["_source"] = str(source)
    return cfg, source


def _run_root(cfg: dict[str, Any]) -> Path:
    stamp = datetime.now(UTC).strftime("%Y%m%dT%H%M%S.%fZ")
    return PROJECT_ROOT / cfg["study"]["output_root"] / f"study_{stamp}"


def _render(value: Any) -> str:
    if isinstance(value, (list, tuple, np.ndarray)):
        return ",".join(str(float(item)) for item in value)
    return str(value)


def _driver_configuration(cfg: dict[str, Any], run_dir: Path, generated: GeneratedInputs,
                          phase: str, switch_s: float | None) -> str:
    nav, sampling = cfg["navigation"], cfg["sampling"]
    first = generated.truth_avp[0]
    mounting = np.asarray(cfg["transfer_alignment"]["mounting_arcmin"], float)
    initial_attitude = first[:3].copy()
    initial_velocity = first[3:6].copy()
    initial_position = first[6:9].copy()
    if phase in ("transfer", "continuous"):
        initial_attitude += np.radians(mounting / 60.0)
        alignment, duration, post = "transfer", cfg["transfer_alignment"]["duration_s"], 4
        schedule = ("none" if switch_s is None else
                    f"{float(cfg['transfer_alignment']['duration_s']) + float(switch_s)}:3")
    else:
        raise ValueError(f"unsupported study phase: {phase}")
    values = {
        "imu_path": run_dir / "inputs" / "input_imu.tsv",
        "truth_path": run_dir / "inputs" / "truth_avp.tsv",
        "gnss_path": run_dir / "inputs" / "input_gnss.tsv",
        "master_path": run_dir / "inputs" / "input_master.tsv",
        "output_path": run_dir / "outputs" / "navigation.tsv",
        "imu_hz": sampling["imu_hz"], "time_update_hz": sampling["time_update_hz"],
        "gnss_hz": sampling["gnss_hz"], "master_hz": sampling["master_hz"],
        "coarse_duration_s": duration, "fine_duration_s": duration,
        "transfer_duration_s": duration, "alignment": enum_value("alignment", alignment),
        "imu_axes": enum_value("imu_axes", nav["imu_axes"]),
        "fix_mode": enum_value("fix", nav["fix"]),
        "gnss_format": enum_value("gnss_format", nav["gnss_format"]),
        "trigger": enum_value("trigger", nav["trigger"]),
        "receiver_lever_arm_m": nav["receiver_lever_arm_m"],
        "master_lever_arm_m": nav["master_lever_arm_m"],
        "avp0_att_rad": initial_attitude, "avp0_velocity_mps": initial_velocity,
        "avp0_position": initial_position, "origin_blh": initial_position,
        "origin_azimuth_rad": 0, "imu_is_increment": 1,
        "post_alignment_phase": post, "phase_schedule": schedule,
        # Millisecond delay is applied by interpolation in input_master; the driver
        # must not quantize it to the 25 Hz master-data period.
        "gnss_delay_samples": 0, "master_delay_samples": 0,
        "require_health_columns": 1,
        "expected_samples": len(generated.truth_avp),
    }
    if phase == "continuous":
        values["require_alignment_end"] = 1
    return "\n".join(f"{key}={_render(value)}" for key, value in values.items()) + "\n"


def _execute_run(cfg: dict[str, Any], root: Path, relative: str, generated: GeneratedInputs,
                 driver: Path, phase: str, switch_s: float | None = None,
                 truth_maneuver: str = "accel_decel_wing_rock"
                 ) -> tuple[Path, np.ndarray]:
    run_dir = root / relative
    (run_dir / "outputs").mkdir(parents=True, exist_ok=True)
    truth_directory = root / "truth" / truth_maneuver
    if phase != "continuous":
        truth_directory = truth_directory / "stages" / phase
    save_inputs(run_dir / "inputs", generated, truth_directory)
    config_text = _driver_configuration(cfg, run_dir, generated, phase, switch_s)
    (run_dir / "driver.conf").write_text(config_text, encoding="utf-8")
    (run_dir / "config_snapshot.yaml").write_text(
        yaml.safe_dump({key: value for key, value in cfg.items() if not key.startswith("_")},
                       allow_unicode=True, sort_keys=False), encoding="utf-8")
    before = algorithm_hashes()
    manifest_path = run_dir / "manifest.json"
    manifest = {
        "seed": generated.metadata["seed"], "phase": phase, "switch_s": switch_s,
        "error_draws": generated.metadata, "algorithm_hashes": before,
        "created_utc": datetime.now(UTC).isoformat(), "status": "running",
    }
    manifest_path.write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    process = subprocess.run([str(driver), str(run_dir / "driver.conf")], text=True,
                             capture_output=True, check=False)
    (run_dir / "run.log").write_text(process.stdout + process.stderr, encoding="utf-8")
    if process.returncode:
        manifest.update(status="failed", reason=f"driver exit {process.returncode}")
        manifest_path.write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
        raise RuntimeError(f"driver failed for {relative}: {process.stderr.strip()}")
    after = algorithm_hashes()
    if before != after:
        manifest.update(status="failed", reason="algorithm sources changed during simulation")
        manifest_path.write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
        raise RuntimeError("algorithm changed during simulation")
    try:
        errors = navigation_errors(run_dir / "outputs" / "navigation.tsv",
                                   run_dir / "inputs" / "truth_avp.tsv", run_dir / "errors.tsv")
        nav_output = np.genfromtxt(run_dir / "outputs" / "navigation.tsv", delimiter="\t",
                                   names=True, dtype=None, encoding="utf-8")
        if phase == "continuous":
            _write_continuous_transitions(run_dir, nav_output, cfg, switch_s)
        diagnostics = {
            "final_state_15": [float(nav_output[f"state_{index}"][-1]) for index in range(15)],
            "final_covariance_diagonal_15": [
                float(nav_output[f"covariance_{index}"][-1]) for index in range(15)
            ],
            "final_phase": str(nav_output["phase"][-1]),
            "final_error_code": int(nav_output["error_code"][-1]),
        }
        (run_dir / "state_diagnostics.json").write_text(
            json.dumps(diagnostics, ensure_ascii=False, indent=2), encoding="utf-8")
    except (ValueError, KeyError, IndexError) as exc:
        manifest.update(status="invalid", reason=str(exc))
        manifest_path.write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
        raise
    manifest["status"] = "completed"
    manifest_path.write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    return run_dir, errors


def _plot_algorithm_alignment(run_dir: Path, maneuver: str) -> list[dict[str, float | str]]:
    """Plot the real transfer-alignment output for one maneuver without extra errors."""
    nav = np.atleast_1d(np.genfromtxt(run_dir / "outputs" / "navigation.tsv", delimiter="\t",
                                      names=True, dtype=None, encoding="utf-8"))
    truth = np.atleast_1d(np.genfromtxt(run_dir / "inputs" / "truth_avp.tsv", delimiter="\t",
                                        names=True))
    errors = np.atleast_1d(np.genfromtxt(run_dir / "errors.tsv", delimiter="\t", names=True))
    active = np.isin(nav["phase"], ("alignment", "alignment_end"))
    if not np.any(active):
        raise ValueError(f"algorithm alignment {maneuver} did not enter alignment phase")
    names = ("pitch", "roll", "yaw")
    figure, axes = plt.subplots(3, 1, figsize=(11, 9), sharex=True, constrained_layout=True)
    for index, axis in enumerate(axes):
        field = f"{names[index]}_rad"
        axis.plot(nav["time_s"][active], np.degrees(nav[field][active]), label="algorithm")
        axis.plot(truth["time_s"][active], np.degrees(truth[field][active]), "--", label="truth")
        axis.set(ylabel=f"{names[index]} (deg)")
        axis.grid(alpha=0.25)
        axis.legend(loc="best")
    axes[-1].set_xlabel("Time (s)")
    figure.suptitle(f"{maneuver}: transfer-alignment attitude estimate and truth")
    figure.savefig(run_dir / "attitude_estimate_vs_truth.png", dpi=220)
    plt.close(figure)

    figure, axes = plt.subplots(3, 1, figsize=(11, 9), sharex=True, constrained_layout=True)
    records = []
    for index, axis in enumerate(axes):
        field = f"att_{names[index]}_arcmin"
        axis.plot(errors["time_s"][active], errors[field][active])
        axis.axhline(0, color="black", linewidth=0.6)
        axis.set(ylabel=f"{names[index]} error (arcmin)")
        axis.grid(alpha=0.25)
        final = float(errors[field][np.flatnonzero(active)[-1]])
        records.append({"component": field, "final_error_arcmin": final})
    axes[-1].set_xlabel("Time (s)")
    figure.suptitle(f"{maneuver}: transfer-alignment attitude error convergence")
    figure.savefig(run_dir / "attitude_error_convergence.png", dpi=220)
    plt.close(figure)
    (run_dir / "attitude_convergence.json").write_text(
        json.dumps(records, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return records


def _write_continuous_transitions(run_dir: Path, output: np.ndarray,
                                  cfg: dict[str, Any], switch_s: float | None) -> None:
    output = np.atleast_1d(output)
    end = np.flatnonzero(output["phase"] == "alignment_end")
    if len(end) != 1 or end[0] + 1 >= len(output):
        raise ValueError("continuous trial must have exactly one alignment completion")
    index = int(end[0])
    if output["phase"][index + 1] != "integrated" or output["command_code"][index + 1] != 4:
        raise ValueError("integrated navigation did not follow alignment completion")
    result: dict[str, Any] = {
        "physical_navigation_start_s": float(cfg["transfer_alignment"]["duration_s"]),
        "alignment_end": {"sample": index + 1, "time_s": float(output["time_s"][index])},
        "integrated_start": {"sample": index + 2,
                             "time_s": float(output["time_s"][index + 1])},
    }
    if switch_s is not None:
        requested = float(cfg["transfer_alignment"]["duration_s"]) + float(switch_s)
        indices = np.flatnonzero(output["command_code"] == 3)
        if len(indices) == 0:
            raise ValueError("pure SINS switch was not issued")
        switched = int(indices[0])
        actual = float(output["time_s"][switched])
        if actual + 1e-8 < requested or actual - requested > 1 / cfg["sampling"]["imu_hz"] + 1e-8:
            raise ValueError("pure SINS switch occurred at the wrong sample")
        if output["phase"][switched] != "sins":
            raise ValueError("pure SINS mode did not respond to the switch")
        result["pure_sins_start"] = {"requested_global_s": requested,
                                     "requested_navigation_s": float(switch_s),
                                     "sample": switched + 1, "time_s": actual}
    (run_dir / "phase_transitions.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")


def _capability_matrix(cfg: dict[str, Any], ballistic_imu: np.ndarray) -> dict[str, Any]:
    hz = int(cfg["sampling"]["imu_hz"])
    angular_rate = np.abs(ballistic_imu[:, :3]) * hz * 180.0 / np.pi
    acceleration = np.abs(ballistic_imu[:, 3:6]) * hz / 9.7803267714
    gyro = cfg["capability"]["gyro"]
    accelerometer = cfg["capability"]["accelerometer"]
    return {
        "gyro_range": {"requirement_dps": gyro["range_dps"],
                       "observed_peak_dps": float(angular_rate.max()),
                       "within_range": bool(angular_rate.max() <= gyro["range_dps"])},
        "accelerometer_range": {"requirement_g": accelerometer["range_g"],
                                "observed_peak_g": float(acceleration.max()),
                                "within_range": bool(acceleration.max() <= accelerometer["range_g"])},
        "bandwidth": {"configured_sample_rate_hz": hz,
                      "gyro_requirement_hz": gyro["bandwidth_hz"],
                      "accelerometer_requirement_hz": accelerometer["bandwidth_hz"]},
        "not_injected": ["scale_stability", "scale_nonlinearity", "scale_asymmetry"],
        "reason": "The source supplies limits but no response function or statistical definition.",
    }


def _plot_transfer_estimates(trials: list[Path], output: Path, title: str,
                             mounting: list[float]) -> None:
    figure, axes = plt.subplots(3, 1, figsize=(10, 9), sharex=True, constrained_layout=True)
    names = ["Pitch", "Roll", "Yaw"]
    for trial in trials:
        nav = np.genfromtxt(trial / "outputs" / "navigation.tsv", delimiter="\t", names=True,
                            dtype=None, encoding="utf-8")
        for index, axis in enumerate(axes):
            axis.plot(nav["time_s"], nav[f"state_{12 + index}"] * 180.0 / np.pi * 60.0,
                      linewidth=0.45, alpha=0.65)
    truth = np.asarray(mounting)
    for index, axis in enumerate(axes):
        axis.axhline(truth[index], color="black", linestyle="--", linewidth=0.8)
        axis.set(ylabel=f"{names[index]} (arcmin)")
        axis.grid(alpha=0.2)
    axes[-1].set_xlabel("Time (s)")
    figure.suptitle(title)
    figure.savefig(output, dpi=240)
    plt.close(figure)


def run_study(config_path: str | Path, quick_runs: int | None = None) -> Path:
    cfg, source = load_study_config(config_path)
    if quick_runs is not None and (isinstance(quick_runs, bool) or quick_runs <= 0):
        raise ValueError("--runs must be a positive integer")
    root = _run_root(cfg)
    root.mkdir(parents=True, exist_ok=False)
    (root / "study_config.yaml").write_text(source.read_text(encoding="utf-8"), encoding="utf-8")
    count = int(quick_runs if quick_runs is not None else
                (cfg["study"]["quick_runs"] if cfg["study"].get("quick_runs") is not None
                 else cfg["study"]["monte_carlo_runs"]))
    from .study_contract import conditions, trial_paths
    from .study_validation import evidence_hashes, provenance, validate_study

    metadata = provenance(PROJECT_ROOT, count, quick_runs)
    metadata["base_seed"] = cfg["study"]["base_seed"]
    (root / "run_metadata.json").write_text(json.dumps(metadata, indent=2))
    status_path = root / "run_status.json"
    status_path.write_text(json.dumps({"status": "running"}))
    try:
        _write_matrix(root, cfg, count, cfg["study"]["base_seed"])
        complete = generate_study_truths(cfg, root)
        driver = build_driver()
        for case in conditions(cfg, count):
            full_imu, full_truth, boundary = complete[case["maneuver"]]
            imu, truth = ((full_imu[:boundary], full_truth[:boundary])
                          if case["phase"] == "transfer" else (full_imu, full_truth))
            if case["path"].startswith("observability/"):
                result = normalized_gramian(truth, cfg["sampling"]["master_hz"])
                save_observability(root / "observability", case["maneuver"], truth, result)
            histories, plots, paths = [], [], []
            for index, relative in enumerate(trial_paths(case)):
                generated = generate_inputs(imu, truth, cfg, case["seeds"][index],
                                            case["mode"], **case["options"])
                trial, errors = _execute_run(cfg, root, relative, generated, driver,
                                            case["phase"], case["switch_s"], case["maneuver"])
                manifest_path = trial / "manifest.json"
                manifest = json.loads(manifest_path.read_text())
                manifest["condition"] = case
                manifest_path.write_text(json.dumps(manifest, ensure_ascii=False, indent=2))
                histories.append(errors)
                paths.append(trial)
                if case["mode"] == "random":
                    plots.append(initialized_error_history(trial, errors))
            folder = root / case["path"]
            if case["mode"] == "random":
                write_summary(folder, checkpoint_records(histories, case["checkpoints"]))
                plot_nine_panel(plots, folder / "all_trials_9panel.png", case["path"])
                if case["phase"] == "transfer":
                    _plot_transfer_estimates(paths, folder / "mounting_estimates.png",
                                             case["path"], cfg["transfer_alignment"]["mounting_arcmin"])
            elif case["path"].startswith("observability/"):
                _plot_algorithm_alignment(folder, case["maneuver"])
            else:
                plot_complete_run(folder, case["path"])
        full_imu, _, boundary = complete["accel_decel_wing_rock"]
        (root / "capability_matrix.json").write_text(
            json.dumps(_capability_matrix(cfg, full_imu[boundary:]), indent=2))
        (root / "evidence_hashes.json").write_text(json.dumps(evidence_hashes(root), indent=2))
        result = validate_study(root, documents=False)
        if not result["passed"]:
            raise ValueError(f"data validation failed: {result['errors']}")
        write_run_readmes(root, cfg, count)
        from .study_report import create_report

        create_report(root, cfg, count)
        result = validate_study(root)
        if not result["passed"]:
            raise ValueError(f"study validation failed: {result['errors']}")
        status_path.write_text(json.dumps({"status": "completed"}))
    except Exception as exc:
        status_path.write_text(json.dumps({"status": "failed", "reason": str(exc)},
                                         ensure_ascii=False, indent=2))
        raise
    return root


def _write_matrix(root: Path, cfg: dict[str, Any], count: int, base_seed: int) -> None:
    matrix = {
        "observability": {
            "maneuvers": list(cfg["transfer_alignment"]["maneuvers"]),
            "deterministic_runs": len(cfg["transfer_alignment"]["maneuvers"]),
            "algorithm_alignment": {
                "execution": f"real transfer-alignment algorithm, {cfg['transfer_alignment']['duration_s']:g} s",
                "mode": "zero", "mounting_arcmin": cfg["transfer_alignment"]["mounting_arcmin"],
                "additional_errors": "none",
            },
        },
        "transfer_alignment": {
            "single_runs": ["zero", "fixed"],
            "monte_carlo_conditions": ["inertial_errors", "random_delay",
                                       "fixed_35ms_delay", "dynamic_flexure",
                                       "random_delay_dynamic_flexure"],
            "runs_per_condition": count,
            "execution": "alignment-only diagnostics",
        },
        "navigation": {
            "zero_integrated_runs": 1,
            "fixed_runs": 1 + len(cfg["ballistic"]["pure_sins_switches_s"]),
            "monte_carlo_switches_s": list(cfg["ballistic"]["pure_sins_switches_s"]),
            "runs_per_switch": count,
            "execution": "one initialized algorithm instance per complete trial",
            "random_input": "inertial, master, random delay, flexure, GNSS errors",
        },
        "base_seed": base_seed, "seed_rule": "base_seed + zero_based_trial_index",
        "physical_navigation_start_s": float(cfg["transfer_alignment"]["duration_s"]),
        "navigation_end_global_s": (float(cfg["transfer_alignment"]["duration_s"])
                                    + float(cfg["ballistic"]["duration_s"])),
    }
    from .study_contract import conditions

    matrix["conditions"] = conditions(cfg, count)
    (root / "simulation_matrix.json").write_text(
        json.dumps(matrix, ensure_ascii=False, indent=2), encoding="utf-8")
