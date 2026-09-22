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
                 driver: Path, phase: str, switch_s: float | None = None
                 ) -> tuple[Path, np.ndarray]:
    run_dir = root / relative
    (run_dir / "outputs").mkdir(parents=True, exist_ok=True)
    truth_directory = root / "truth" / "accel_decel_wing_rock"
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
    if quick_runs is not None and (isinstance(quick_runs, bool) or quick_runs <= 0):
        raise ValueError("--runs must be a positive integer")
    root = _run_root(cfg)
    root.mkdir(parents=True, exist_ok=False)
    (root / "study_config.yaml").write_text(source.read_text(encoding="utf-8"), encoding="utf-8")
    count = int(quick_runs if quick_runs is not None else
                (cfg["study"]["quick_runs"] if cfg["study"].get("quick_runs") is not None
                 else cfg["study"]["monte_carlo_runs"]))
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
        case_dir = root / "transfer_alignment" / case_name
        plot_nine_panel(case_errors, case_dir / "all_trials_9panel.png", case_name)
        _plot_transfer_estimates(trial_paths, case_dir / "mounting_estimates.png", case_name)
        write_summary(case_dir, checkpoint_records(case_errors, [120.0]))

    full_imu, full_truth, boundary = complete["accel_decel_wing_rock"]
    capability = _capability_matrix(cfg, full_imu[boundary:])
    (root / "capability_matrix.json").write_text(
        json.dumps(capability, ensure_ascii=False, indent=2), encoding="utf-8")
    zero_nav = generate_inputs(full_imu, full_truth, cfg, base_seed, "zero", use_inertial=False)
    zero_dir, _ = _execute_run(cfg, root, "navigation/zero_integrated", zero_nav, driver,
                               "continuous")
    plot_complete_run(zero_dir, "Navigation - zero-error integrated")
    fixed_nav = generate_inputs(full_imu, full_truth, cfg, base_seed, "fixed", use_inertial=True,
                                fixed_delay=True)
    for switch in [None, *cfg["ballistic"]["pure_sins_switches_s"]]:
        label = "fixed_integrated" if switch is None else f"fixed_switch_{int(switch)}s"
        run_dir, _ = _execute_run(cfg, root, f"navigation/{label}", fixed_nav, driver,
                                  "continuous", switch)
        plot_complete_run(run_dir, f"Navigation - {label}")

    random_trials: dict[float, list[np.ndarray]] = {
        float(switch): [] for switch in cfg["ballistic"]["pure_sins_switches_s"]
    }
    for index in range(count):
        seed = base_seed + index
        generated = generate_inputs(full_imu, full_truth, cfg, seed, "random",
                                    use_inertial=True, gnss_errors=True,
                                    random_delay=True, flexure=True)
        for switch in cfg["ballistic"]["pure_sins_switches_s"]:
            _, errors = _execute_run(
                cfg, root, f"navigation/switch_{int(switch)}s/trial_{index + 1:02d}", generated,
                driver, "continuous", float(switch))
            random_trials[float(switch)].append(errors)
    alignment_duration = float(cfg["transfer_alignment"]["duration_s"])
    end_time = alignment_duration + float(cfg["ballistic"]["duration_s"])
    for switch, trials in random_trials.items():
        case_dir = root / "navigation" / f"switch_{int(switch)}s"
        plot_nine_panel(trials, case_dir / "all_trials_9panel.png",
                        f"Integrated to {switch:g} s after physical navigation start")
        write_summary(case_dir, checkpoint_records(trials, [alignment_duration + switch, end_time]))

    _write_matrix(root, cfg, count, base_seed)
    from .study_report import create_report

    create_report(root, cfg, count)
    return root


def _write_matrix(root: Path, cfg: dict[str, Any], count: int, base_seed: int) -> None:
    matrix = {
        "observability": {"maneuvers": list(cfg["transfer_alignment"]["maneuvers"]),
                          "deterministic_runs": len(cfg["transfer_alignment"]["maneuvers"])},
        "transfer_alignment": {
            "single_runs": ["zero", "fixed"],
            "monte_carlo_conditions": ["inertial_errors", "random_delay",
                                       "fixed_35ms_delay", "dynamic_flexure",
                                       "random_delay_dynamic_flexure"],
            "runs_per_condition": count,
            "execution": "alignment-only diagnostics",
        },
        "navigation": {
            "zero_integrated_runs": 1, "fixed_runs": 5,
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
    (root / "simulation_matrix.json").write_text(
        json.dumps(matrix, ensure_ascii=False, indent=2), encoding="utf-8")
