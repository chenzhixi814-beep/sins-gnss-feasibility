from __future__ import annotations

import json
import subprocess
from datetime import UTC, datetime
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
    navigation_errors,
    plot_complete_run,
    plot_nine_panel,
    write_summary,
)
from .study_model import (
    GeneratedInputs,
    generate_inputs,
    save_inputs,
)
from .truth_inspection import generate_study_truths


def load_study_config(path: str | Path) -> tuple[dict[str, Any], Path]:
    source = Path(path).resolve()
    cfg = yaml.safe_load(source.read_text(encoding="utf-8"))
    required = {"study", "sampling", "site", "transfer_alignment", "ballistic", "errors",
                "gnss_health", "capability", "navigation"}
    missing = required - set(cfg)
    if missing:
        raise ValueError(f"study configuration missing sections: {sorted(missing)}")
    imu_hz = int(cfg["sampling"]["imu_hz"])
    for key in ("time_update_hz", "gnss_hz", "master_hz"):
        if imu_hz % int(cfg["sampling"][key]):
            raise ValueError(f"sampling.{key} must divide sampling.imu_hz")
    if float(cfg["ballistic"]["nodes"][-1]["time_s"]) != float(cfg["ballistic"]["duration_s"]):
        raise ValueError("last ballistic node must equal ballistic duration")
    first_node = cfg["ballistic"]["nodes"][0]
    if float(first_node["time_s"]) != 0.0:
        raise ValueError("first ballistic node must start at zero")
    if float(first_node["speed_mps"]) != float(cfg["transfer_alignment"]["speed_mps"]):
        raise ValueError("ballistic starting speed must equal transfer-alignment ending speed")
    if float(first_node["altitude_m"]) != float(cfg["site"]["altitude_m"]):
        raise ValueError("ballistic starting altitude must equal alignment altitude")
    cfg["_source"] = str(source)
    return cfg, source


def _run_root(cfg: dict[str, Any]) -> Path:
    stamp = datetime.now(UTC).strftime("%Y%m%dT%H%M%SZ")
    return PROJECT_ROOT / cfg["study"]["output_root"] / f"study_{stamp}"


def _render(value: Any) -> str:
    if isinstance(value, (list, tuple, np.ndarray)):
        return ",".join(str(float(item)) for item in value)
    return str(value)


def _driver_configuration(cfg: dict[str, Any], run_dir: Path, generated: GeneratedInputs,
                          phase: str, switch_s: float | None,
                          inherited_error: np.ndarray | None = None) -> str:
    nav, sampling = cfg["navigation"], cfg["sampling"]
    first = generated.truth_avp[0]
    mounting = np.asarray(cfg["transfer_alignment"]["mounting_arcmin"], float)
    initial_attitude = first[:3].copy()
    initial_velocity = first[3:6].copy()
    initial_position = first[6:9].copy()
    if phase == "transfer":
        initial_attitude += np.radians(mounting / 60.0)
        alignment, duration, post = "transfer", cfg["transfer_alignment"]["duration_s"], 4
        schedule = "none"
    else:
        if inherited_error is not None:
            initial_attitude += inherited_error[:3] / 60.0 * np.pi / 180.0
            initial_velocity += inherited_error[3:6]
            initial_position[0] += inherited_error[7] / 6_378_137.0
            initial_position[1] += inherited_error[6] / (
                6_378_137.0 * np.cos(initial_position[0]))
            initial_position[2] += inherited_error[8]
        alignment, duration, post = "all_external", 0, 4
        schedule = "none" if switch_s is None else f"{switch_s}:3"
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
    }
    return "\n".join(f"{key}={_render(value)}" for key, value in values.items()) + "\n"


def _execute_run(cfg: dict[str, Any], root: Path, relative: str, generated: GeneratedInputs,
                 driver: Path, phase: str, switch_s: float | None = None,
                 inherited_error: np.ndarray | None = None) -> tuple[Path, np.ndarray]:
    run_dir = root / relative
    (run_dir / "outputs").mkdir(parents=True, exist_ok=True)
    truth_directory = root / "truth" / "accel_decel_wing_rock" / "stages" / phase
    save_inputs(run_dir / "inputs", generated, truth_directory)
    config_text = _driver_configuration(cfg, run_dir, generated, phase, switch_s, inherited_error)
    (run_dir / "driver.conf").write_text(config_text, encoding="utf-8")
    (run_dir / "config_snapshot.yaml").write_text(
        yaml.safe_dump({key: value for key, value in cfg.items() if not key.startswith("_")},
                       allow_unicode=True, sort_keys=False), encoding="utf-8")
    before = algorithm_hashes()
    process = subprocess.run([str(driver), str(run_dir / "driver.conf")], text=True,
                             capture_output=True, check=False)
    (run_dir / "run.log").write_text(process.stdout + process.stderr, encoding="utf-8")
    if process.returncode:
        raise RuntimeError(f"driver failed for {relative}: {process.stderr.strip()}")
    after = algorithm_hashes()
    if before != after:
        raise RuntimeError("algorithm changed during simulation")
    errors = navigation_errors(run_dir / "outputs" / "navigation.tsv",
                               run_dir / "inputs" / "truth_avp.tsv", run_dir / "errors.tsv")
    nav_output = np.genfromtxt(run_dir / "outputs" / "navigation.tsv", delimiter="\t",
                               names=True, dtype=None, encoding="utf-8")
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
    manifest = {
        "seed": generated.metadata["seed"], "phase": phase, "switch_s": switch_s,
        "error_draws": generated.metadata, "algorithm_hashes": before,
        "created_utc": datetime.now(UTC).isoformat(),
    }
    (run_dir / "manifest.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    return run_dir, errors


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


def _plot_transfer_estimates(trials: list[Path], output: Path, title: str) -> None:
    figure, axes = plt.subplots(3, 1, figsize=(10, 9), sharex=True, constrained_layout=True)
    names = ["Pitch", "Roll", "Yaw"]
    for trial in trials:
        nav = np.genfromtxt(trial / "outputs" / "navigation.tsv", delimiter="\t", names=True,
                            dtype=None, encoding="utf-8")
        for index, axis in enumerate(axes):
            axis.plot(nav["time_s"], nav[f"state_{12 + index}"] * 180.0 / np.pi * 60.0,
                      linewidth=0.45, alpha=0.65)
    truth = np.asarray([66.0, 77.0, 88.0])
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
    root = _run_root(cfg)
    root.mkdir(parents=True)
    (root / "study_config.yaml").write_text(source.read_text(encoding="utf-8"), encoding="utf-8")
    count = int(quick_runs or cfg["study"].get("quick_runs") or cfg["study"]["monte_carlo_runs"])
    base_seed = int(cfg["study"]["base_seed"])
    complete = generate_study_truths(cfg, root)
    driver = build_driver()

    observability_dir = root / "observability"
    transfer_truths: dict[str, tuple[np.ndarray, np.ndarray]] = {}
    for maneuver, (full_imu, full_truth, boundary) in complete.items():
        ideal_imu, truth = full_imu[:boundary], full_truth[:boundary]
        transfer_truths[maneuver] = (ideal_imu, truth)
        result = normalized_gramian(truth, int(cfg["sampling"]["master_hz"]))
        save_observability(observability_dir, maneuver, truth, result)

    ideal_ta, truth_ta = transfer_truths["accel_decel_wing_rock"]
    ta_cases = {
        "zero": {"mode": "zero", "use_inertial": False},
        "fixed": {"mode": "fixed", "use_inertial": True, "fixed_delay": True},
    }
    for name, options in ta_cases.items():
        generated = generate_inputs(ideal_ta, truth_ta, cfg, base_seed, **options)
        run_dir, _ = _execute_run(cfg, root, f"transfer_alignment/{name}", generated,
                                  driver, "transfer")
        plot_complete_run(run_dir, f"Transfer alignment - {name}")

    mc_cases = {
        "inertial_errors": {"use_inertial": True},
        "random_delay": {"use_inertial": True, "random_delay": True},
        "fixed_35ms_delay": {"use_inertial": True, "fixed_delay": True},
        "dynamic_flexure": {"use_inertial": True, "flexure": True},
        "random_delay_dynamic_flexure": {
            "use_inertial": True, "random_delay": True, "flexure": True
        },
    }
    ta_terminal: dict[int, np.ndarray] = {}
    for case_name, options in mc_cases.items():
        case_errors, trial_paths = [], []
        for index in range(count):
            seed = base_seed + index
            generated = generate_inputs(ideal_ta, truth_ta, cfg, seed, "random", **options)
            trial_dir, errors = _execute_run(
                cfg, root, f"transfer_alignment/{case_name}/trial_{index + 1:02d}", generated,
                driver, "transfer")
            case_errors.append(errors)
            trial_paths.append(trial_dir)
            if case_name == "random_delay_dynamic_flexure":
                ta_terminal[seed] = errors[-1, 1:].copy()
        case_dir = root / "transfer_alignment" / case_name
        plot_nine_panel(case_errors, case_dir / "all_20_trials_9panel.png", case_name)
        _plot_transfer_estimates(trial_paths, case_dir / "mounting_estimates.png", case_name)
        write_summary(case_dir, checkpoint_records(case_errors, [120.0]))

    full_imu, full_truth, boundary = complete["accel_decel_wing_rock"]
    ideal_nav, truth_nav = full_imu[boundary:].copy(), full_truth[boundary:].copy()
    phase_start = full_truth[boundary - 1, 9]
    ideal_nav[:, 6] -= phase_start
    truth_nav[:, 9] -= phase_start
    capability = _capability_matrix(cfg, ideal_nav)
    (root / "capability_matrix.json").write_text(
        json.dumps(capability, ensure_ascii=False, indent=2), encoding="utf-8")
    zero_nav = generate_inputs(ideal_nav, truth_nav, cfg, base_seed, "zero", use_inertial=False)
    zero_dir, _ = _execute_run(cfg, root, "navigation/zero_integrated", zero_nav, driver,
                               "navigation")
    plot_complete_run(zero_dir, "Navigation - zero-error integrated")
    fixed_nav = generate_inputs(ideal_nav, truth_nav, cfg, base_seed, "fixed", use_inertial=True,
                                fixed_delay=True)
    for switch in [None, *cfg["ballistic"]["pure_sins_switches_s"]]:
        label = "fixed_integrated" if switch is None else f"fixed_switch_{int(switch)}s"
        run_dir, _ = _execute_run(cfg, root, f"navigation/{label}", fixed_nav, driver,
                                  "navigation", switch)
        plot_complete_run(run_dir, f"Navigation - {label}")

    for switch in cfg["ballistic"]["pure_sins_switches_s"]:
        trials = []
        for index in range(count):
            seed = base_seed + index
            generated = generate_inputs(ideal_nav, truth_nav, cfg, seed, "random",
                                        use_inertial=True, gnss_errors=True)
            _, errors = _execute_run(
                cfg, root, f"navigation/switch_{int(switch)}s/trial_{index + 1:02d}", generated,
                driver, "navigation", float(switch), ta_terminal[seed])
            trials.append(errors)
        case_dir = root / "navigation" / f"switch_{int(switch)}s"
        plot_nine_panel(trials, case_dir / "all_20_trials_9panel.png",
                        f"Integrated to {switch:g} s, then pure SINS")
        write_summary(case_dir, checkpoint_records(trials, [float(switch), 350.0]))

    _write_matrix(root, count, base_seed)
    from .study_report import create_report

    create_report(root, cfg, count)
    return root


def _write_matrix(root: Path, count: int, base_seed: int) -> None:
    matrix = {
        "observability": {"maneuvers": 4, "deterministic_runs": 4},
        "transfer_alignment": {
            "single_runs": ["zero", "fixed"],
            "monte_carlo_conditions": 5, "runs_per_condition": count,
        },
        "navigation": {
            "zero_integrated_runs": 1, "fixed_runs": 5,
            "monte_carlo_switches_s": [100, 200, 250, 300], "runs_per_switch": count,
        },
        "base_seed": base_seed, "seed_rule": "base_seed + zero_based_trial_index",
    }
    (root / "simulation_matrix.json").write_text(
        json.dumps(matrix, ensure_ascii=False, indent=2), encoding="utf-8")
