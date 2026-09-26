"""Deterministic long-duration fixed-error evidence suite."""

from __future__ import annotations

import hashlib
import json
import os
import subprocess
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

import matplotlib
import numpy as np
import yaml

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from .config import ENUMS, enum_value
from .error_model import fixed_magnitudes, load_error_model
from .navigation_interface import ERROR_CODES, FAULT_CODES
from .pipeline import PROJECT_ROOT, algorithm_hashes, build_driver
from .study_contract import (
    FIXED_CONTINUOUS_FILES,
    FIXED_CONTINUOUS_TRUTH_FILES,
    MONTE_CARLO_CONDITION_FILES,
    MONTE_CARLO_TRIAL_FILES,
)
from .study_model import fixed_continuous_truth
from .trajectory import G0, RE, _rotvec_to_matrix, expand_segments
from .trajectory_interface import load_trajectory_config

VERSION = "fixed-continuous-v1"
MODES = tuple(ENUMS["alignment"])
DURATIONS = {
    "all_external": "all_external_s",
    "yaw_external": "yaw_external_s",
    "coarse": "coarse_s",
    "coarse_fine": "coarse_fine_s",
    "external_fine": "external_fine_s",
    "transfer": "transfer_s",
}
FORBIDDEN = ("seed", "random", "sigma", "markov", "monte_carlo", "flexure", "noise")


def _dump(path: Path, value: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def _walk_keys(value: Any, prefix: str = "") -> list[str]:
    found: list[str] = []
    if isinstance(value, dict):
        for key, child in value.items():
            path = f"{prefix}.{key}" if prefix else str(key)
            found.append(path.lower())
            found.extend(_walk_keys(child, path))
    elif isinstance(value, list):
        for index, child in enumerate(value):
            found.extend(_walk_keys(child, f"{prefix}[{index}]"))
    return found


def load_fixed_config(path: str | Path) -> tuple[dict[str, Any], Path]:
    source = Path(path).resolve()
    cfg = yaml.safe_load(source.read_text(encoding="utf-8"))
    required = {
        "suite",
        "sampling",
        "site",
        "durations",
        "alignment_modes",
        "navigation_modes",
        "navigation",
        "error_model",
        "trajectory_config",
        "monte_carlo_navigation_modes",
    }
    if not isinstance(cfg, dict) or required - set(cfg):
        raise ValueError(f"fixed suite configuration missing {sorted(required - set(cfg or {}))}")
    deterministic_cfg = {
        key: value
        for key, value in cfg.items()
        if key not in {"error_model", "trajectory_config", "monte_carlo_navigation_modes"}
    }
    rejected = [
        key for key in _walk_keys(deterministic_cfg) if any(token in key for token in FORBIDDEN)
    ]
    if rejected:
        raise ValueError(f"random or stochastic fields are forbidden: {rejected}")
    if tuple(cfg["alignment_modes"]) != MODES:
        raise ValueError(f"alignment_modes must be {list(MODES)}")
    if tuple(cfg["navigation_modes"]) != ("sins", "integrated"):
        raise ValueError("navigation_modes must be [sins, integrated]")
    velocities = cfg["navigation"].get("alignment_initial_velocity_enu_mps")
    if not isinstance(velocities, dict) or set(velocities) != set(MODES):
        raise ValueError(
            "navigation.alignment_initial_velocity_enu_mps must contain exactly "
            f"{list(MODES)}"
        )
    for mode, value in velocities.items():
        vector = np.asarray(value, dtype=float)
        if vector.shape != (3,) or not np.all(np.isfinite(vector)):
            raise ValueError(f"initial velocity for {mode} must be a finite ENU three-vector")
        expected = np.array([0.0, 90.0, 0.0]) if mode == "transfer" else np.zeros(3)
        if not np.array_equal(vector, expected):
            requirement = "[0, 90, 0]" if mode == "transfer" else "[0, 0, 0]"
            raise ValueError(f"initial velocity for {mode} must be {requirement} m/s")
    hz = int(cfg["sampling"]["imu_hz"])
    for name in ("time_update_hz", "gnss_hz", "master_hz"):
        if hz % int(cfg["sampling"][name]):
            raise ValueError(f"sampling.{name} must divide imu_hz")
    model_path = Path(cfg["error_model"])
    if not model_path.is_absolute():
        model_path = PROJECT_ROOT / model_path
    model, _ = load_error_model(model_path)
    cfg["_error_model"] = model
    trajectory_path = Path(cfg["trajectory_config"])
    if not trajectory_path.is_absolute():
        trajectory_path = PROJECT_ROOT / trajectory_path
    trajectory_cfg, _ = load_trajectory_config(trajectory_path)
    if int(trajectory_cfg["sampling"]["imu_hz"]) != hz:
        raise ValueError("trajectory_config sampling rate must equal fixed suite imu_hz")
    reference_initial = trajectory_cfg["trajectory"]["initial"]
    if [
        float(reference_initial["latitude_deg"]),
        float(reference_initial["longitude_deg"]),
        float(reference_initial["altitude_m"]),
    ] != [
        float(cfg["site"]["latitude_deg"]),
        float(cfg["site"]["longitude_deg"]),
        float(cfg["site"]["altitude_m"]),
    ]:
        raise ValueError("trajectory_config initial position must equal fixed suite site")
    reference_segments = trajectory_cfg["trajectory"]["segments"]
    first = reference_segments[0]
    if first != {"type": "uniform", "duration_s": cfg["durations"]["all_external_s"]}:
        raise ValueError("trajectory_config first segment must be all_external alignment")
    cfg["_trajectory_config"] = trajectory_cfg
    cfg["fixed_errors"] = fixed_magnitudes(model)
    for key, value in cfg["fixed_errors"].items():
        array = np.asarray(value, dtype=float)
        if not np.all(np.isfinite(array)):
            raise ValueError(f"fixed_errors.{key} must be finite")
    if np.asarray(cfg["fixed_errors"]["mounting_arcmin"]).shape != (3,):
        raise ValueError("fixed_errors.mounting_arcmin must have three axes")
    expanded = expand_segments(reference_segments, 0.0)
    reference_duration = sum(round(segment.duration * hz) for segment in expanded) / hz
    navigation_duration = reference_duration - float(cfg["durations"]["all_external_s"])
    if float(cfg["durations"]["navigation_s"]) != navigation_duration:
        raise ValueError(
            "durations.navigation_s must equal trajectory_config duration after alignment"
        )
    return cfg, source


def error_variants(cfg: dict[str, Any], mode: str) -> list[dict[str, Any]]:
    """Return the only two deterministic conditions: zero and simultaneous all-max."""
    e = cfg["fixed_errors"]
    components: dict[str, Any] = {
        "gyro_bias_dph": list(e["gyro_bias_dph"]),
        "accelerometer_bias_ug": list(e["accelerometer_bias_ug"]),
    }
    if mode == "yaw_external":
        components["external_attitude_deg"] = [0.0, 0.0, float(e["master_heading_deg"])]
    elif mode == "external_fine":
        components["external_attitude_deg"] = [
            float(e["master_level_deg"]),
            float(e["master_level_deg"]),
            float(e["master_heading_deg"]),
        ]
    elif mode == "transfer":
        components.update(
            master_attitude_deg=[
                float(e["master_level_deg"]),
                float(e["master_level_deg"]),
                float(e["master_heading_deg"]),
            ],
            master_velocity_mps=[float(e["master_velocity_mps"])] * 3,
            mounting_arcmin=list(e["mounting_arcmin"]),
            master_delay_ms=float(e["master_delay_ms"]),
        )
    return [
        {"id": "zero", "components": {}},
        {"id": "all_max", "components": components},
    ]


def resolved_matrix(cfg: dict[str, Any]) -> list[dict[str, Any]]:
    return [
        {
            "case_id": f"{mode}/{navigation}/{error['id']}",
            "alignment_mode": mode,
            "alignment_enum": enum_value("alignment", mode),
            "navigation_mode": navigation,
            "post_alignment_command": 3 if navigation == "sins" else 4,
            "fixed_error": error,
            "alignment_duration_s": float(cfg["durations"][DURATIONS[mode]]),
            "navigation_duration_s": float(cfg["durations"]["navigation_s"]),
        }
        for mode in MODES
        for error in error_variants(cfg, mode)
        for navigation in ("sins", "integrated")
    ]


def _actual_inputs(
    ideal_imu: np.ndarray, truth: np.ndarray, case: dict[str, Any], cfg: dict[str, Any]
) -> tuple[np.ndarray, np.ndarray, np.ndarray, dict[str, Any]]:
    dt = 1.0 / int(cfg["sampling"]["imu_hz"])
    imu, master = ideal_imu.copy(), truth.copy()
    gnss = np.c_[
        truth[:, 6:9],
        truth[:, 3:6],
        truth[:, 9],
        np.ones((len(truth), 3)),
        np.full(len(truth), 8),
        np.ones((len(truth), 3)),
    ]
    error = case["fixed_error"]
    components = error["components"]
    avp_error = np.zeros(3)
    delay_samples = 0
    imu[:, :3] += np.radians(np.asarray(components.get("gyro_bias_dph", [0] * 3))) / 3600 * dt
    imu[:, 3:6] += np.asarray(components.get("accelerometer_bias_ug", [0] * 3)) * 1e-6 * G0 * dt
    avp_error[:] = np.radians(components.get("external_attitude_deg", [0] * 3))
    master[:, :3] += np.radians(components.get("master_attitude_deg", [0] * 3))
    master[:, 3:6] += np.asarray(components.get("master_velocity_mps", [0] * 3))
    if "master_delay_ms" in components:
        delay_s = float(components["master_delay_ms"]) / 1000.0
        query = np.maximum(truth[:, 9] - delay_s, truth[0, 9])
        for column in range(9):
            master[:, column] = np.interp(query, truth[:, 9], truth[:, column])
    if "mounting_arcmin" in components:
        rotation = _rotvec_to_matrix(np.radians(np.asarray(components["mounting_arcmin"]) / 60.0))
        imu[:, :3] = imu[:, :3] @ rotation
        imu[:, 3:6] = imu[:, 3:6] @ rotation
    metadata = {
        "version": VERSION,
        "deterministic": True,
        "rng_created": False,
        "condition": error["id"],
        "components": components,
        "configured_value": list(components.values()),
        "start_s": float(truth[0, 9]),
        "end_s": float(truth[-1, 9]),
        "master_delay_updates": delay_samples,
        "delay_semantics": "linear interpolation at t-delay, clamped to first sample",
        "avp0_attitude_error_rad": avp_error.tolist(),
        "formula": {
            "gyro": "deg/h*pi/180/3600*dt",
            "accelerometer": "ug*1e-6*G0*dt",
            "G0_mps2": G0,
        },
    }
    return imu, gnss, master, metadata


def _save_table(path: Path, data: np.ndarray, header: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savetxt(path, data, delimiter="\t", fmt="%.15g", header=header, comments="")


def _save_inputs(
    directory: Path,
    ideal_imu: np.ndarray,
    truth: np.ndarray,
    imu: np.ndarray,
    gnss: np.ndarray,
    master: np.ndarray,
) -> None:
    _save_table(
        directory / "truth_imu.tsv",
        ideal_imu,
        "dtheta_x\tdtheta_y\tdtheta_z\tdv_x\tdv_y\tdv_z\ttime_s",
    )
    _save_table(
        directory / "truth_avp.tsv",
        truth,
        "pitch_rad\troll_rad\tyaw_rad\tve\tvn\tvu\tlat_rad\tlon_rad\talt_m\ttime_s",
    )
    _save_table(
        directory / "truth_gnss.tsv",
        gnss,
        "lat_rad\tlon_rad\talt_m\tve\tvn\tvu\ttime_s\tdop_x\tdop_y\tdop_z\tsatellites\tlock\tpulse\tdata",
    )
    _save_table(
        directory / "truth_master.tsv",
        truth,
        "pitch_rad\troll_rad\tyaw_rad\tve\tvn\tvu\tlat_rad\tlon_rad\talt_m\ttime_s",
    )
    _save_table(
        directory / "input_imu.tsv", imu, "dtheta_x\tdtheta_y\tdtheta_z\tdv_x\tdv_y\tdv_z\ttime_s"
    )
    _save_table(
        directory / "input_gnss.tsv",
        gnss,
        "lat_rad\tlon_rad\talt_m\tve\tvn\tvu\ttime_s\tdop_x\tdop_y\tdop_z\tsatellites\tlock\tpulse\tdata",
    )
    _save_table(
        directory / "input_master.tsv",
        master,
        "pitch_rad\troll_rad\tyaw_rad\tve\tvn\tvu\tlat_rad\tlon_rad\talt_m\ttime_s",
    )


def _driver_config(
    cfg: dict[str, Any],
    case: dict[str, Any],
    directory: Path,
    truth: np.ndarray,
    injection: dict[str, Any],
) -> str:
    nav, sampling = cfg["navigation"], cfg["sampling"]
    avp0 = truth[0, :3] + np.asarray(injection["avp0_attitude_error_rad"])
    values = {
        "imu_path": directory / "inputs/input_imu.tsv",
        "truth_path": directory / "inputs/truth_avp.tsv",
        "gnss_path": directory / "inputs/input_gnss.tsv",
        "master_path": directory / "inputs/input_master.tsv",
        "output_path": directory / "outputs/navigation.tsv",
        "call_trace_path": directory / "outputs/call_trace.tsv",
        "imu_hz": sampling["imu_hz"],
        "time_update_hz": sampling["time_update_hz"],
        "gnss_hz": sampling["gnss_hz"],
        "master_hz": sampling["master_hz"],
        "coarse_duration_s": cfg["durations"]["coarse_s"],
        "fine_duration_s": 120,
        "transfer_duration_s": cfg["durations"]["transfer_s"],
        "alignment": case["alignment_enum"],
        "imu_axes": enum_value("imu_axes", nav["imu_axes"]),
        "fix_mode": enum_value("fix", nav["fix"]),
        "gnss_format": enum_value("gnss_format", nav["gnss_format"]),
        "trigger": enum_value("trigger", nav["trigger"]),
        "receiver_lever_arm_m": nav["receiver_lever_arm_m"],
        "master_lever_arm_m": nav["master_lever_arm_m"],
        "avp0_att_rad": avp0,
        "avp0_velocity_mps": truth[0, 3:6],
        "avp0_position": truth[0, 6:9],
        "origin_blh": truth[0, 6:9],
        "origin_azimuth_rad": 0,
        "imu_is_increment": 1,
        "post_alignment_phase": case["post_alignment_command"],
        "phase_schedule": "none",
        "phase_schedule_relative": 0,
        "gnss_delay_samples": 0,
        "master_delay_samples": injection["master_delay_updates"],
        "disable_gnss_after_alignment": int(case["navigation_mode"] == "sins"),
        "require_health_columns": 1,
        "require_alignment_end": 1,
        "require_post_response_next": 1,
        "expected_samples": len(truth),
    }
    render = lambda value: (
        ",".join(str(float(x)) for x in value)
        if isinstance(value, (list, tuple, np.ndarray))
        else str(value)
    )
    return "\n".join(f"{key}={render(value)}" for key, value in values.items()) + "\n"


def _errors(nav: np.ndarray, truth: np.ndarray) -> np.ndarray:
    att = (
        np.column_stack([nav[name] for name in ("pitch_rad", "roll_rad", "yaw_rad")]) - truth[:, :3]
    )
    att = np.degrees(np.arctan2(np.sin(att), np.cos(att))) * 60
    vel = np.column_stack([nav[name] for name in ("ve", "vn", "vu")]) - truth[:, 3:6]
    pos = np.empty_like(vel)
    pos[:, 0] = (nav["lon_rad"] - truth[:, 7]) * RE * np.cos(truth[:, 6])
    pos[:, 1] = (nav["lat_rad"] - truth[:, 6]) * RE
    pos[:, 2] = nav["alt_m"] - truth[:, 8]
    return np.column_stack((att, vel, pos))


def _plot_grid(
    path: Path,
    time: np.ndarray,
    values: np.ndarray,
    titles: list[str],
    events: list[float],
    *,
    log: bool = False,
) -> None:
    step = max(1, len(time) // 3000)
    time, values = time[::step], values[::step]
    rows, cols = (5, 3) if values.shape[1] == 15 else (3, 3)
    fig, axes = plt.subplots(
        rows, cols, figsize=(14, 3 * rows), sharex=True, constrained_layout=True
    )
    for axis, series, title in zip(axes.flat, values.T, titles):
        plotted = np.maximum(np.abs(series), np.finfo(float).tiny) if log else series
        axis.plot(time, plotted, linewidth=0.55)
        if log:
            axis.set_yscale("log")
        for event in events:
            axis.axvline(event, color="0.5", linewidth=0.45, linestyle="--")
        axis.set_title(title)
        axis.grid(alpha=0.2)
    fig.savefig(path, dpi=100)
    plt.close(fig)


def _analyse(
    directory: Path, case: dict[str, Any], truth: np.ndarray, injection: dict[str, Any]
) -> None:
    nav = np.atleast_1d(
        np.genfromtxt(
            directory / "outputs/navigation.tsv",
            delimiter="\t",
            names=True,
            dtype=None,
            encoding="utf-8",
        )
    )
    trace = np.atleast_1d(
        np.genfromtxt(
            directory / "outputs/call_trace.tsv",
            delimiter="\t",
            names=True,
            dtype=None,
            encoding="utf-8",
        )
    )
    input_imu = np.loadtxt(
        directory / "inputs/input_imu.tsv", delimiter="\t", skiprows=1, ndmin=2
    )
    rates = np.column_stack(
        [
            trace[name]
            for name in (
                "imu_omg_x",
                "imu_omg_y",
                "imu_omg_z",
                "imu_acc_x",
                "imu_acc_y",
                "imu_acc_z",
            )
        ]
    )
    hz = float(1.0 / np.median(np.diff(input_imu[:, 6])))
    if len(trace) != len(input_imu) or not np.allclose(
        rates, input_imu[:, :6] * hz, rtol=0, atol=1e-10
    ):
        raise ValueError("IMU increment-to-rate mapping differs, changed axis order, or scaled twice")
    ends = np.flatnonzero(nav["phase"] == "alignment_end")
    if len(ends) != 1:
        raise ValueError(f"expected one ALIGNMENT_END, got {len(ends)}")
    end, start = int(ends[0]), int(ends[0] + 1)
    if start >= len(nav) or int(nav["command_code"][start]) != case["post_alignment_command"]:
        raise ValueError("post-alignment command did not switch on next sample")
    values = _errors(nav, truth)
    analysis = directory / "analysis"
    analysis.mkdir()
    header = "time_s\tatt_pitch_arcmin\tatt_roll_arcmin\tatt_yaw_arcmin\tvel_e_mps\tvel_n_mps\tvel_u_mps\tpos_e_m\tpos_n_m\tpos_u_m"
    _save_table(analysis / "errors.tsv", np.c_[nav["time_s"], values], header)
    events = [
        float(nav["time_s"][end]),
        float(nav["time_s"][end]) + 10,
        float(nav["time_s"][end]) + 40,
        float(nav["time_s"][end]) + 260,
        float(nav["time_s"][end]) + 290,
        float(nav["time_s"][end]) + case["navigation_duration_s"],
    ]
    names = [
        "pitch arcmin",
        "roll arcmin",
        "yaw arcmin",
        "ve m/s",
        "vn m/s",
        "vu m/s",
        "east m",
        "north m",
        "up m",
    ]
    _plot_grid(analysis / "avp_errors_9panel.png", nav["time_s"], values, names, events)
    estimates = np.column_stack(
        [
            nav[name]
            for name in (
                "pitch_rad",
                "roll_rad",
                "yaw_rad",
                "ve",
                "vn",
                "vu",
                "lat_rad",
                "lon_rad",
                "alt_m",
            )
        ]
    )
    _plot_grid(
        analysis / "avp_estimate_truth.png", nav["time_s"], estimates - truth[:, :9], names, events
    )
    states = np.column_stack([nav[f"state_{i}"] for i in range(15)])
    covariance = np.column_stack([nav[f"covariance_{i}"] for i in range(15)])
    _plot_grid(
        analysis / "filter_states_15.png",
        nav["time_s"],
        states,
        [f"state {i}" for i in range(15)],
        events,
    )
    _plot_grid(
        analysis / "covariance_15_log.png",
        nav["time_s"],
        covariance,
        [f"P[{i},{i}]" for i in range(15)],
        events,
        log=True,
    )
    biases = np.column_stack(
        [nav[f"inseb_{x}"] for x in "xyz"] + [nav[f"insdb_{x}"] for x in "xyz"]
    )
    _plot_grid(
        analysis / "bias_estimates.png",
        nav["time_s"],
        np.c_[biases, np.zeros((len(nav), 3))],
        ["Inseb x", "Inseb y", "Inseb z", "Insdb x", "Insdb y", "Insdb z", "", "", ""],
        events,
    )
    checkpoints = [start + round(f * (len(nav) - start - 1)) for f in (0, 0.25, 0.5, 0.75, 1)]
    stats = {}
    for i, name in enumerate(names):
        series = values[start:, i]
        t = np.asarray(nav["time_s"][start:]) - nav["time_s"][start]
        stats[name] = {
            "final": float(series[-1]),
            "maximum_absolute": float(np.max(np.abs(series))),
            "rms": float(np.sqrt(np.mean(series**2))),
            "window_mean": float(np.mean(series)),
            "linear_slope_per_s": float(np.polyfit(t, series, 1)[0]),
        }
    _dump(analysis / "statistics.json", {"accuracy_judged": False, "values": stats})
    _dump(
        analysis / "checkpoints.json",
        [
            {"fraction": f, "time_s": float(nav["time_s"][i]), "errors": values[i].tolist()}
            for f, i in zip((0, 0.25, 0.5, 0.75, 1), checkpoints)
        ],
    )
    codes, counts = np.unique(nav["error_code"], return_counts=True)
    fault_samples = (np.flatnonzero(np.isin(nav["error_code"], list(FAULT_CODES))) + 1).tolist()
    gnss_after = int(np.sum(trace["gnss_update_flag"][start:]))
    audit = {
        "algorithm_initializations": 1,
        "samples": len(nav),
        "alignment_end_sample": end + 1,
        "navigation_start_sample": start + 1,
        "next_sample_switch": True,
        "gnss_updates_after_alignment": gnss_after,
        "fault_samples": fault_samples,
        "error_code_counts": {
            f"{int(c)}:{ERROR_CODES.get(int(c), 'UNKNOWN')}": int(n) for c, n in zip(codes, counts)
        },
        "injection": injection,
        "accuracy_judged": False,
    }
    if case["navigation_mode"] == "sins" and gnss_after:
        raise ValueError("pure SINS received valid GNSS updates")
    if case["navigation_mode"] == "integrated" and not gnss_after:
        raise ValueError("integrated navigation received no GNSS updates")
    _dump(directory / "call_audit.json", audit)
    _dump(
        directory / "phase_transitions.json",
        {"alignment_end": end + 1, "navigation_start": start + 1},
    )
    endpoint = {
        "time_s": float(nav["time_s"][end]),
        "errors": values[end].tolist(),
        "Inseb_rad_s": biases[end, :3].tolist(),
        "Insdb_m_s2": biases[end, 3:].tolist(),
    }
    _dump(analysis / "alignment_endpoint.json", endpoint)
    (directory / "manual_review.yaml").write_text(
        "status: pending\naccuracy_judged: false\nreviewer: null\nnotes: null\n", encoding="utf-8"
    )


def validate_fixed_run(root: Path, matrix: list[dict[str, Any]]) -> dict[str, Any]:
    errors: list[dict[str, str]] = []
    for mode in MODES:
        truth_directory = root / "shared" / mode / "truth"
        for relative in FIXED_CONTINUOUS_TRUTH_FILES:
            if not (truth_directory / relative).is_file():
                errors.append(
                    {"path": f"shared/{mode}/truth/{relative}", "reason": "missing"}
                )
        try:
            metadata = json.loads((truth_directory / "metadata.json").read_text())
            expected = [0.0, 90.0, 0.0] if mode == "transfer" else [0.0, 0.0, 0.0]
            if metadata["initial_velocity_enu_mps"] != expected:
                raise ValueError("truth metadata violates alignment velocity contract")
            expected_assumption = (
                "moving_transfer_alignment" if mode == "transfer" else "stationary_base"
            )
            if metadata["motion_assumption"] != expected_assumption:
                raise ValueError("truth metadata violates algorithm motion assumption")
        except (OSError, ValueError, KeyError) as exc:
            errors.append({"path": f"shared/{mode}/truth", "reason": str(exc)})
    for case in matrix:
        directory = root / "cases" / case["case_id"]
        for relative in FIXED_CONTINUOUS_FILES:
            if not (directory / relative).is_file():
                errors.append({"path": f"cases/{case['case_id']}/{relative}", "reason": "missing"})
        try:
            audit = json.loads((directory / "call_audit.json").read_text())
            if audit["algorithm_initializations"] != 1 or not audit["next_sample_switch"]:
                raise ValueError("initialization or phase-switch contract failed")
            review = yaml.safe_load((directory / "manual_review.yaml").read_text())
            if review["status"] != "pending":
                raise ValueError("manual review must default to pending")
            injection = audit["injection"]
            if not injection["deterministic"] or injection["rng_created"]:
                raise ValueError("fixed injection is not deterministic")
            for value in injection["components"].values():
                if not np.isfinite(np.asarray(value, dtype=float)).all():
                    raise ValueError("fixed injection contains non-finite values")
        except (OSError, ValueError, KeyError) as exc:
            errors.append({"path": f"cases/{case['case_id']}", "reason": str(exc)})
    for case in matrix[::2]:
        base = root / "cases" / case["alignment_mode"]
        for filename in ("input_imu.tsv", "input_gnss.tsv", "input_master.tsv"):
            condition = case["fixed_error"]["id"]
            left = base / "sins" / condition / "inputs" / filename
            right = base / "integrated" / condition / "inputs" / filename
            if left.resolve() != right.resolve():
                errors.append(
                    {
                        "path": str(base.relative_to(root)),
                        "reason": f"navigation branches do not share {filename}",
                    }
                )
    return {
        "passed": not errors,
        "version": VERSION,
        "case_count": len(matrix),
        "scope": "truth, injection, interface and evidence completeness only",
        "fault_codes_are_numeric_evidence": True,
        "engineering_accuracy_judged": False,
        "errors": errors,
    }


def validate_fixed_directory(path: str | Path) -> dict[str, Any]:
    """Revalidate an immutable evidence directory without rerunning any trial."""
    root = Path(path).resolve()
    cfg, _ = load_fixed_config(root / "suite_config.yaml")
    matrix = json.loads((root / "resolved_matrix.json").read_text(encoding="utf-8"))
    result = validate_fixed_run(root, matrix)
    batches = sorted(root.glob("shared/*/monte_carlo/batch_manifest.json"))
    if batches:
        counts = {int(json.loads(path.read_text())["runs"]) for path in batches}
        if len(counts) != 1:
            result["errors"].append(
                {"path": "shared", "reason": "inconsistent Monte Carlo run counts"}
            )
        else:
            count = counts.pop()
            result["monte_carlo_runs"] = count
            result["errors"].extend(_validate_monte_carlo(root, cfg, count))
        result["passed"] = not result["errors"]
    _dump(root / "validation.json", result)
    _dump(
        root / "run_status.json",
        {
            "execution_status": "completed" if result["passed"] else "failed",
            "evidence_status": "complete" if result["passed"] else "incomplete",
            "manual_review_status": "pending",
        },
    )
    return result


def _validate_monte_carlo(root: Path, cfg: dict[str, Any], runs: int) -> list[dict[str, str]]:
    errors: list[dict[str, str]] = []
    for mode in MODES:
        shared = root / "shared" / mode / "monte_carlo"
        if not (shared / "batch_manifest.json").is_file():
            errors.append(
                {"path": str(shared.relative_to(root)), "reason": "missing batch manifest"}
            )
        for trial in range(1, runs + 1):
            draw = shared / "draws" / f"trial_{trial:03d}.json"
            if not draw.is_file():
                errors.append({"path": str(draw.relative_to(root)), "reason": "missing draw"})
        for nav_cfg in cfg["monte_carlo_navigation_modes"]:
            condition = root / "cases" / mode / nav_cfg["id"] / "monte_carlo"
            for relative in MONTE_CARLO_CONDITION_FILES:
                if not (condition / relative).is_file():
                    errors.append(
                        {"path": str((condition / relative).relative_to(root)), "reason": "missing"}
                    )
            for trial in range(1, runs + 1):
                trial_dir = condition / "trials" / f"trial_{trial:03d}"
                for relative in MONTE_CARLO_TRIAL_FILES:
                    if not (trial_dir / relative).is_file():
                        errors.append(
                            {
                                "path": str((trial_dir / relative).relative_to(root)),
                                "reason": "missing",
                            }
                        )
                trial_path = trial_dir / "trial.json"
                if trial_path.is_file() and nav_cfg.get("switch_navigation_s") is not None:
                    transitions = json.loads(trial_path.read_text())["phase_transitions"]["transitions"]
                    switch = float(nav_cfg["switch_navigation_s"])
                    tolerance = 1 / int(cfg["sampling"]["imu_hz"])
                    if not any(
                        item["to"] == "sins"
                        and abs(float(item["time_nav_s"]) - switch) <= tolerance
                        for item in transitions
                    ):
                        errors.append(
                            {
                                "path": str(trial_path.relative_to(root)),
                                "reason": "configured integrated-to-SINS switch missing",
                            }
                        )
                nav = trial_dir / "navigation_1hz.tsv"
                if nav.is_file():
                    data = np.loadtxt(nav, delimiter="\t", skiprows=1)
                    duration = int(cfg["durations"]["navigation_s"])
                    if data.shape != (duration, 16) or not np.array_equal(
                        data[:, 0], np.arange(1, duration + 1)
                    ):
                        errors.append(
                            {
                                "path": str(nav.relative_to(root)),
                                "reason": (
                                    f"must contain time_nav_s=1..{duration} and 15 fields"
                                ),
                            }
                        )
            figures = list((condition / "aggregate" / "figures").glob("*.png"))
            if len(figures) != 15:
                errors.append(
                    {
                        "path": str(condition.relative_to(root)),
                        "reason": f"expected 15 figures, got {len(figures)}",
                    }
                )
    return errors


def verify_fixed_continuous(config_path: str | Path, runs: int | None = None) -> Path:
    cfg, source = load_fixed_config(config_path)
    root = (
        PROJECT_ROOT
        / cfg["suite"]["output_root"]
        / ("fixed_continuous_" + datetime.now(UTC).strftime("%Y%m%dT%H%M%S.%fZ"))
    )
    root.mkdir(parents=True)
    (root / "suite_config.yaml").write_bytes(source.read_bytes())
    error_source = Path(cfg["error_model"])
    if not error_source.is_absolute():
        error_source = PROJECT_ROOT / error_source
    (root / "error_model.yaml").write_bytes(error_source.read_bytes())
    trajectory_source = Path(cfg["trajectory_config"])
    if not trajectory_source.is_absolute():
        trajectory_source = PROJECT_ROOT / trajectory_source
    (root / "trajectory_config.yaml").write_bytes(trajectory_source.read_bytes())
    effective_runs = int(
        runs if runs is not None else cfg["_error_model"]["monte_carlo"]["default_runs"]
    )
    if effective_runs <= 0:
        raise ValueError("--runs must be positive")
    matrix = resolved_matrix(cfg)
    if len(matrix) != 24:
        raise ValueError(f"fixed matrix must contain exactly 24 cases, got {len(matrix)}")
    _dump(root / "resolved_matrix.json", matrix)
    _dump(
        root / "run_status.json",
        {
            "execution_status": "running",
            "evidence_status": "incomplete",
            "manual_review_status": "pending",
        },
    )
    git_commit = subprocess.run(
        ["git", "rev-parse", "HEAD"], cwd=PROJECT_ROOT, text=True, capture_output=True, check=True
    ).stdout.strip()
    git_status = subprocess.run(
        ["git", "status", "--porcelain"],
        cwd=PROJECT_ROOT,
        text=True,
        capture_output=True,
        check=True,
    ).stdout.splitlines()
    _dump(
        root / "run_metadata.json",
        {
            "suite_version": VERSION,
            "error_model_version": cfg["_error_model"]["version"],
            "monte_carlo_runs": effective_runs,
            "git_commit": git_commit,
            "working_tree_changes": git_status,
            "algorithm_hashes": algorithm_hashes(),
        },
    )
    driver = build_driver()
    shared = root / "shared"
    shared.mkdir()
    truths: dict[str, tuple[np.ndarray, np.ndarray, dict[str, Any]]] = {}
    for mode in MODES:
        truths[mode] = fixed_continuous_truth(
            hz=int(cfg["sampling"]["imu_hz"]),
            alignment_mode=mode,
            alignment_duration_s=float(cfg["durations"][DURATIONS[mode]]),
            latitude_deg=float(cfg["site"]["latitude_deg"]),
            longitude_deg=float(cfg["site"]["longitude_deg"]),
            altitude_m=float(cfg["site"]["altitude_m"]),
            initial_velocity_enu_mps=cfg["navigation"][
                "alignment_initial_velocity_enu_mps"
            ][mode],
            navigation_segments=cfg["_trajectory_config"]["trajectory"]["segments"][1:],
        )
    cached: dict[tuple[str, str], tuple[np.ndarray, np.ndarray, np.ndarray, dict[str, Any]]] = {}
    for case in matrix:
        directory = root / "cases" / case["case_id"]
        (directory / "inputs").mkdir(parents=True)
        (directory / "outputs").mkdir()
        ideal_imu, truth, stages = truths[case["alignment_mode"]]
        key = (case["alignment_mode"], case["fixed_error"]["id"])
        suffix = "zero_inputs" if case["fixed_error"]["id"] == "zero" else "all_max_inputs"
        shared_directory = shared / case["alignment_mode"] / suffix
        if key not in cached:
            cached[key] = _actual_inputs(ideal_imu, truth, case, cfg)
            imu, gnss, master, _ = cached[key]
            _save_inputs(shared_directory, ideal_imu, truth, imu, gnss, master)
            truth_directory = shared / case["alignment_mode"] / "truth"
            truth_directory.mkdir(exist_ok=True)
            _dump(
                truth_directory / "metadata.json",
                {
                    "version": VERSION,
                    "alignment_mode": case["alignment_mode"],
                    "motion_assumption": stages["alignment_motion_assumption"],
                    "initial_velocity_enu_mps": stages["initial_velocity_enu_mps"],
                    "alignment_boundary_velocity_enu_mps": stages[
                        "alignment_boundary_velocity_enu_mps"
                    ],
                    "navigation_final_velocity_enu_mps": stages[
                        "navigation_final_velocity_enu_mps"
                    ],
                    "navigation_profile_semantics": (
                        "relative velocity profile continuous from the alignment endpoint"
                    ),
                },
            )
            for name in ("truth_imu.tsv", "truth_avp.tsv", "truth_gnss.tsv", "truth_master.tsv"):
                source_path = shared_directory / name
                truth_path = truth_directory / name
                if truth_path.exists():
                    source_path.unlink()
                else:
                    source_path.replace(truth_path)
                source_path.symlink_to(os.path.relpath(truth_path, source_path.parent))
        imu, gnss, master, injection = cached[key]
        for source_path in shared_directory.iterdir():
            target = directory / "inputs" / source_path.name
            target.symlink_to(os.path.relpath(source_path, target.parent))
        (directory / "driver.conf").write_text(
            _driver_config(cfg, case, directory, truth, injection), encoding="utf-8"
        )
        _dump(
            directory / "manifest.json",
            {
                "case": case,
                "stages": stages,
                "injection": injection,
                "algorithm_hashes": algorithm_hashes(),
                "accuracy_judged": False,
            },
        )
        result = subprocess.run(
            [str(driver), str(directory / "driver.conf")],
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            check=False,
        )
        (directory / "run.log").write_text(result.stdout, encoding="utf-8")
        if result.returncode:
            raise RuntimeError(f"driver failed for {case['case_id']}: {result.stdout}")
        _analyse(directory, case, truth, injection)
    from .monte_carlo import run_monte_carlo

    monte_carlo_truths = {
        mode: fixed_continuous_truth(
            hz=int(cfg["sampling"]["imu_hz"]),
            alignment_mode=mode,
            alignment_duration_s=float(cfg["durations"][DURATIONS[mode]]),
            latitude_deg=float(cfg["site"]["latitude_deg"]),
            longitude_deg=float(cfg["site"]["longitude_deg"]),
            altitude_m=float(cfg["site"]["altitude_m"]),
            initial_velocity_enu_mps=cfg["navigation"][
                "alignment_initial_velocity_enu_mps"
            ][mode],
            navigation_segments=cfg["_trajectory_config"]["trajectory"]["segments"][1:],
            tail_padding_samples=int(cfg["sampling"]["imu_hz"]),
        )
        for mode in MODES
    }
    monte_carlo = run_monte_carlo(root, cfg, driver, monte_carlo_truths, effective_runs)
    validation = validate_fixed_run(root, matrix)
    validation["monte_carlo_runs"] = effective_runs
    validation["monte_carlo_conditions"] = monte_carlo
    validation["errors"].extend(_validate_monte_carlo(root, cfg, effective_runs))
    validation["passed"] = not validation["errors"]
    _dump(root / "validation.json", validation)
    hashes = {
        str(path.relative_to(root)): hashlib.sha256(path.read_bytes()).hexdigest()
        for path in root.rglob("*.tsv")
    }
    _dump(root / "evidence_hashes.json", hashes)
    _dump(
        root / "run_status.json",
        {
            "execution_status": "completed" if validation["passed"] else "failed",
            "evidence_status": "complete" if validation["passed"] else "incomplete",
            "manual_review_status": "pending",
        },
    )
    if not validation["passed"]:
        raise RuntimeError(f"fixed evidence validation failed: {validation['errors'][:10]}")
    return root
