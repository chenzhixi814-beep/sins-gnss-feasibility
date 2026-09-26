"""All-error Monte Carlo execution, 1 Hz reduction, and descriptive analysis."""

from __future__ import annotations

import csv
import json
import os
import shutil
import subprocess
import tempfile
from collections import Counter
from pathlib import Path
from typing import Any

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from .error_model import D2R, child_seed, first_order_markov, internal_sigmas, psins_markov2
from .fixed_continuous import _driver_config, _dump, _errors, _save_inputs, _save_table
from .navigation_interface import ERROR_CODES
from .pipeline import algorithm_hashes
from .trajectory import RE, _rotvec_to_matrix

CONDITION = "monte_carlo"
FIELDS = (
    "att_pitch_arcmin",
    "att_roll_arcmin",
    "att_yaw_arcmin",
    "vel_e_mps",
    "vel_n_mps",
    "vel_u_mps",
    "pos_e_m",
    "pos_n_m",
    "pos_u_m",
    "Inseb_x_rad_s",
    "Inseb_y_rad_s",
    "Inseb_z_rad_s",
    "Insdb_x_m_s2",
    "Insdb_y_m_s2",
    "Insdb_z_m_s2",
)


def _rng(base: int, mode: str, trial: int, error: str) -> tuple[np.random.Generator, int]:
    seed = child_seed(base, mode, trial, error)
    return np.random.default_rng(seed), seed


def _optional_rng(
    enabled: bool, base: int, mode: str, trial: int, error: str
) -> tuple[np.random.Generator | None, int | None]:
    return _rng(base, mode, trial, error) if enabled else (None, None)


def _entry(
    enabled: bool,
    reason: str | None,
    unit: str,
    internal_unit: str,
    configured: Any,
    sampled: Any,
    seed: int | None,
) -> dict[str, Any]:
    def convert(value: Any) -> Any:
        if isinstance(value, np.ndarray):
            return value.tolist()
        if isinstance(value, np.generic):
            return value.item()
        if isinstance(value, dict):
            return {key: convert(child) for key, child in value.items()}
        if isinstance(value, (list, tuple)):
            return [convert(child) for child in value]
        return value

    return {
        "enabled": bool(enabled),
        "reason": reason,
        "configured_unit": unit,
        "internal_unit": internal_unit,
        "configured_value": convert(configured),
        "sampled_value": convert(sampled),
        "child_seed": seed,
    }


def generate_trial_inputs(
    ideal: np.ndarray, truth: np.ndarray, suite: dict[str, Any], mode: str, trial: int
) -> tuple[np.ndarray, np.ndarray, np.ndarray, dict[str, Any]]:
    """Draw and apply every applicable source with independent stable sub-seeds."""
    model = suite["_error_model"]
    hz = int(suite["sampling"]["imu_hz"])
    dt = 1.0 / hz
    count = len(truth)
    align_count = round(
        float(
            suite["durations"][
                {
                    "all_external": "all_external_s",
                    "yaw_external": "yaw_external_s",
                    "coarse": "coarse_s",
                    "coarse_fine": "coarse_fine_s",
                    "external_fine": "external_fine_s",
                    "transfer": "transfer_s",
                }[mode]
            ]
        )
        * hz
    )
    base = int(model["monte_carlo"]["base_seed"])
    imu = ideal.copy()
    master = truth.copy()
    gnss = np.c_[
        truth[:, 6:9],
        truth[:, 3:6],
        truth[:, 9],
        np.ones((count, 3)),
        np.full(count, 8),
        np.ones((count, 3)),
    ]
    manifest: dict[str, Any] = {
        "version": model["version"],
        "base_seed": base,
        "alignment_mode": mode,
        "trial_id": trial,
        "errors": {},
    }
    sigmas = internal_sigmas(model)

    # IMU n-functions and t-functions apply throughout every phase using this IMU.
    for error_id, sigma_key, configured_key, unit, internal_unit, columns in (
        (
            "gyro_bias_repeatability",
            "gyro_repeatability",
            "gyro_bias_repeatability_sigma_dph",
            "deg/h",
            "rad/s",
            slice(0, 3),
        ),
        (
            "accelerometer_bias_repeatability",
            "accel_repeatability",
            "accelerometer_bias_repeatability_sigma_ug",
            "ug",
            "m/s^2",
            slice(3, 6),
        ),
    ):
        sigma = sigmas[sigma_key]
        enabled = bool(np.any(sigma))
        rng, seed = _optional_rng(enabled, base, mode, trial, error_id)
        assert rng is not None or not enabled
        draw = rng.normal(size=3) * sigma if enabled else np.zeros(3)
        if enabled:
            imu[:, columns] += draw * dt
        manifest["errors"][error_id] = _entry(
            enabled,
            None if enabled else "all amplitudes are zero",
            unit,
            internal_unit,
            model["imu"][configured_key],
            draw,
            seed,
        )

    for error_id, sigma_key, configured_key, tau_key, unit, internal_unit, columns in (
        (
            "gyro_bias_stability",
            "gyro_stability",
            "gyro_bias_stability_sigma_dph",
            "gyro_bias_stability_tau_s",
            "deg/h",
            "rad/s",
            slice(0, 3),
        ),
        (
            "accelerometer_bias_stability",
            "accel_stability",
            "accelerometer_bias_stability_sigma_ug",
            "accelerometer_bias_stability_tau_s",
            "ug",
            "m/s^2",
            slice(3, 6),
        ),
    ):
        sigma = sigmas[sigma_key]
        enabled = bool(np.any(sigma))
        rng, seed = _optional_rng(enabled, base, mode, trial, error_id)
        assert rng is not None or not enabled
        process = (
            first_order_markov(count, sigma, np.asarray(model["imu"][tau_key]), dt, rng)
            if enabled
            else np.zeros((count, 3))
        )
        if enabled:
            imu[:, columns] += process * dt
        manifest["errors"][error_id] = _entry(
            enabled,
            None if enabled else "all amplitudes are zero",
            unit,
            internal_unit,
            {"sigma": model["imu"][configured_key], "tau_s": model["imu"][tau_key]},
            {"initial": process[0], "rms": np.sqrt(np.mean(process**2, axis=0))},
            seed,
        )

    for error_id, sigma_key, configured_key, unit, internal_unit, columns in (
        (
            "gyro_angle_random_walk",
            "gyro_arw",
            "gyro_arw_deg_sqrt_h",
            "deg/sqrt(h)",
            "rad increment",
            slice(0, 3),
        ),
        (
            "accelerometer_velocity_random_walk",
            "accel_vrw",
            "accelerometer_vrw_ug_sqrt_hz",
            "ug/sqrt(Hz)",
            "m/s increment",
            slice(3, 6),
        ),
    ):
        sigma = sigmas[sigma_key]
        enabled = bool(np.any(sigma))
        rng, seed = _optional_rng(enabled, base, mode, trial, error_id)
        assert rng is not None or not enabled
        increments = rng.normal(size=(count, 3)) * sigma * np.sqrt(dt) if enabled else 0.0
        if enabled:
            imu[:, columns] += increments
        manifest["errors"][error_id] = _entry(
            enabled,
            None if enabled else "all amplitudes are zero",
            unit,
            internal_unit,
            model["imu"][configured_key],
            {
                "increment_rms": np.sqrt(np.mean(np.asarray(increments) ** 2, axis=0))
                if enabled
                else [0.0] * 3
            },
            seed,
        )

    transfer = mode == "transfer"
    # Mounting and PSINS second-order flexure affect only transfer-alignment samples.
    mount_cfg = model["mounting"]
    mount_sigma = np.asarray(mount_cfg["sigma_arcmin"], float)
    mount_enabled = transfer and bool(
        np.any(np.asarray(mount_cfg["mean_arcmin"], float)) or np.any(mount_sigma)
    )
    rng, seed = _optional_rng(mount_enabled, base, mode, trial, "mounting")
    mounting = np.asarray(mount_cfg["mean_arcmin"], float)
    if mount_enabled and np.any(mount_sigma):
        assert rng is not None
        mounting = mounting + rng.normal(size=3) * mount_sigma
    if mount_enabled:
        rotation = _rotvec_to_matrix(mounting * D2R / 60)
        imu[:align_count, :3] = imu[:align_count, :3] @ rotation
        imu[:align_count, 3:6] = imu[:align_count, 3:6] @ rotation
    reason = (
        None
        if mount_enabled
        else ("alignment is not transfer" if not transfer else "all amplitudes are zero")
    )
    manifest["errors"]["mounting"] = _entry(
        mount_enabled, reason, "arcmin", "rad", mount_cfg, mounting, seed
    )

    flex = model["flexure"]
    flex_sigma = np.asarray(flex["sigma_arcmin"]) * D2R / 60
    flex_enabled = transfer and bool(np.any(flex_sigma))
    rng, seed = _optional_rng(flex_enabled, base, mode, trial, "flexure")
    if flex_enabled:
        assert rng is not None
        theta, omega = psins_markov2(align_count, flex_sigma, np.asarray(flex["tau_s"]), dt, rng)
        for index in range(align_count):
            rotation = _rotvec_to_matrix(theta[index])
            imu[index, :3] = rotation.T @ imu[index, :3] + omega[index] * dt
            imu[index, 3:6] = rotation.T @ imu[index, 3:6]
        flex_sample = {
            "angle_rms_rad": np.sqrt(np.mean(theta**2, axis=0)),
            "rate_rms_rad_s": np.sqrt(np.mean(omega**2, axis=0)),
        }
    else:
        flex_sample = {"angle_rms_rad": [0.0] * 3, "rate_rms_rad_s": [0.0] * 3}
    manifest["errors"]["flexure"] = _entry(
        flex_enabled,
        None
        if flex_enabled
        else ("alignment is not transfer" if not transfer else "all amplitudes are zero"),
        "arcmin,s",
        "rad,rad/s",
        flex,
        flex_sample,
        seed,
    )

    # Master n-functions and continuous (interpolated) delay are transfer-only.
    mcfg = model["master"]
    for error_id, sigma, columns, unit, internal_unit in (
        (
            "master_attitude",
            np.array([mcfg["level_sigma_deg"], mcfg["level_sigma_deg"], mcfg["heading_sigma_deg"]]),
            slice(0, 3),
            "deg",
            "rad",
        ),
        ("master_velocity", np.full(3, mcfg["velocity_sigma_mps"]), slice(3, 6), "m/s", "m/s"),
    ):
        enabled = transfer and bool(np.any(sigma))
        rng, seed = _optional_rng(enabled, base, mode, trial, error_id)
        draw = rng.normal(size=3) * sigma if enabled and rng is not None else np.zeros(3)
        internal = draw * D2R if error_id == "master_attitude" else draw
        if enabled:
            master[:align_count, columns] += internal
        manifest["errors"][error_id] = _entry(
            enabled,
            None
            if enabled
            else ("alignment is not transfer" if not transfer else "all amplitudes are zero"),
            unit,
            internal_unit,
            sigma,
            internal,
            seed,
        )
    bounds = np.asarray(mcfg["delay_uniform_ms"], float)
    delay_enabled = transfer and bounds[1] > 0
    rng, seed = _optional_rng(delay_enabled, base, mode, trial, "master_delay")
    delay_ms = float(rng.uniform(*bounds)) if rng is not None else 0.0
    if delay_enabled:
        query = np.maximum(truth[:align_count, 9] - delay_ms / 1000, truth[0, 9])
        for column in range(9):
            master[:align_count, column] = np.interp(query, truth[:, 9], master[:, column])
    manifest["errors"]["master_delay"] = _entry(
        delay_enabled,
        None
        if delay_enabled
        else ("alignment is not transfer" if not transfer else "upper bound is zero"),
        "ms",
        "s",
        bounds,
        delay_ms / 1000,
        seed,
    )

    # GNSS errors are generated only for the post-alignment range; branch consumption is audited later.
    gcfg = model["gnss"]
    nav_count = count - align_count
    for error_id, bias_key, sigma_key, tau_key, columns, unit in (
        (
            "gnss_position",
            "position_constant_bias_m",
            "position_markov_sigma_m",
            "position_markov_tau_s",
            slice(0, 3),
            "m",
        ),
        (
            "gnss_velocity",
            "velocity_constant_bias_mps",
            "velocity_markov_sigma_mps",
            "velocity_markov_tau_s",
            slice(3, 6),
            "m/s",
        ),
    ):
        bias = np.asarray(gcfg[bias_key], float)
        sigma = np.asarray(gcfg[sigma_key], float)
        enabled = bool(np.any(bias) or np.any(sigma))
        rng, seed = _optional_rng(enabled, base, mode, trial, error_id)
        process = (
            first_order_markov(nav_count, sigma, np.asarray(gcfg[tau_key]), dt, rng)
            if np.any(sigma) and rng is not None
            else np.zeros((nav_count, 3))
        ) + bias
        if enabled and error_id == "gnss_position":
            gnss[align_count:, 0] += process[:, 1] / RE
            gnss[align_count:, 1] += process[:, 0] / (RE * np.cos(truth[align_count:, 6]))
            gnss[align_count:, 2] += process[:, 2]
        elif enabled:
            gnss[align_count:, columns] += process
        manifest["errors"][error_id] = _entry(
            enabled,
            None if enabled else "all amplitudes are zero",
            unit,
            unit,
            {"constant": gcfg[bias_key], "sigma": gcfg[sigma_key], "tau_s": gcfg[tau_key]},
            {"initial": process[0], "rms": np.sqrt(np.mean(process**2, axis=0))},
            seed,
        )
    manifest["repeatability_bias_internal"] = {
        "gyro_rad_s": manifest["errors"]["gyro_bias_repeatability"]["sampled_value"],
        "accelerometer_m_s2": manifest["errors"]["accelerometer_bias_repeatability"][
            "sampled_value"
        ],
    }
    return imu, gnss, master, manifest


def _reduce_trial(
    directory: Path,
    truth: np.ndarray,
    hz: int,
    navigation_seconds: int,
    injected: dict[str, Any],
    navigation_mode: str,
) -> None:
    nav = np.atleast_1d(
        np.genfromtxt(
            directory / "navigation.tsv", delimiter="\t", names=True, dtype=None, encoding="utf-8"
        )
    )
    ends = np.flatnonzero(nav["phase"] == "alignment_end")
    if len(ends) != 1:
        raise ValueError(f"expected one alignment_end, got {len(ends)}")
    end = int(ends[0])
    seconds = np.arange(1, navigation_seconds + 1)
    indices = end + seconds * hz
    if indices[-1] >= len(nav):
        raise ValueError(
            f"navigation output does not contain {navigation_seconds} complete seconds"
        )
    errors = _errors(nav, truth)[indices]
    biases = np.column_stack(
        [nav[f"inseb_{axis}"] for axis in "xyz"] + [nav[f"insdb_{axis}"] for axis in "xyz"]
    )[indices]
    data = np.c_[seconds, errors, biases]
    _save_table(directory / "navigation_1hz.tsv", data, "time_nav_s\t" + "\t".join(FIELDS))
    endpoint_bias = np.r_[
        [nav[f"inseb_{a}"][end] for a in "xyz"], [nav[f"insdb_{a}"][end] for a in "xyz"]
    ]
    _dump(
        directory / "alignment_endpoint.json",
        {
            "global_time_s": float(nav["time_s"][end]),
            "sample": end + 1,
            "Inseb_rad_s": endpoint_bias[:3].tolist(),
            "Insdb_m_s2": endpoint_bias[3:].tolist(),
        },
    )
    injected_bias = np.r_[
        injected["repeatability_bias_internal"]["gyro_rad_s"],
        injected["repeatability_bias_internal"]["accelerometer_m_s2"],
    ]
    rows = []
    t = seconds.astype(float)
    for index, field in enumerate(FIELDS):
        values = data[:, index + 1]
        rows.append(
            {
                "field": field,
                "final": float(values[-1]),
                "maximum_absolute": float(np.max(np.abs(values))),
                "mean": float(np.mean(values)),
                "sample_std": float(np.std(values, ddof=1)),
                "rms": float(np.sqrt(np.mean(values**2))),
                "linear_slope_per_s": float(np.polyfit(t, values, 1)[0]),
            }
        )
    _dump(directory / "trial_statistics.json", {"navigation_mode": navigation_mode, "values": rows})
    codes, counts = np.unique(nav["error_code"], return_counts=True)
    phases, phase_counts = np.unique(nav["phase"][end + 1 :], return_counts=True)
    transitions = []
    previous = str(nav["phase"][end])
    for index in range(end + 1, len(nav)):
        current = str(nav["phase"][index])
        if current != previous:
            transitions.append(
                {
                    "sample": index + 1,
                    "global_time_s": float(nav["time_s"][index]),
                    "time_nav_s": float(nav["time_s"][index] - nav["time_s"][end]),
                    "from": previous,
                    "to": current,
                }
            )
            previous = current
    _dump(
        directory / "phase_transitions.json",
        {"alignment_end_sample": end + 1, "transitions": transitions},
    )
    _dump(
        directory / "algorithm_health.json",
        {
            "accuracy_judged": False,
            "finite": bool(np.isfinite(data).all()),
            "error_code_counts": {
                f"{int(code)}:{ERROR_CODES.get(int(code), 'UNKNOWN')}": int(n)
                for code, n in zip(codes, counts)
            },
            "navigation_phase_counts": {
                str(phase): int(n) for phase, n in zip(phases, phase_counts)
            },
        },
    )
    _dump(
        directory / "bias_endpoint_errors.json",
        {
            "estimated": endpoint_bias.tolist(),
            "injected_repeatability": injected_bias.tolist(),
            "estimate_minus_injected": (endpoint_bias - injected_bias).tolist(),
        },
    )


def analyze_monte_carlo(condition_dir: str | Path) -> dict[str, Any]:
    """Rebuild aggregate statistics and 15 figures solely from retained 1 Hz trials."""
    root = Path(condition_dir).resolve()
    trial_dirs = sorted((root / "trials").glob("trial_*"))
    valid: list[tuple[Path, np.ndarray]] = []
    failed: list[str] = []
    health: Counter[str] = Counter()
    for trial in trial_dirs:
        try:
            data = np.loadtxt(trial / "navigation_1hz.tsv", delimiter="\t", skiprows=1)
            if (
                data.ndim != 2
                or data.shape[1] != 16
                or not np.array_equal(data[:, 0], np.arange(1, len(data) + 1))
                or not np.isfinite(data).all()
            ):
                raise ValueError(f"invalid shape/finite state: {data.shape}")
            valid.append((trial, data))
            trial_data = json.loads((trial / "trial.json").read_text())
            health.update(trial_data["algorithm_health"]["error_code_counts"])
        except (OSError, ValueError, KeyError, json.JSONDecodeError) as exc:
            failed.append(f"{trial.name}: {exc}")
    aggregate = root / "aggregate"
    figures = aggregate / "figures"
    figures.mkdir(parents=True, exist_ok=True)
    if not valid:
        summary = {
            "valid_trials": 0,
            "failed_trials": len(failed),
            "failures": failed,
            "accuracy_judged": False,
        }
        _dump(aggregate / "summary.json", summary)
        return summary
    stack = np.stack([data for _, data in valid])
    stat_names = ("mean", "sample_std", "median", "p05", "p95", "min", "max")
    sample_count = stack.shape[1]
    stat_arrays = (
        np.mean(stack[:, :, 1:], axis=0),
        np.std(stack[:, :, 1:], axis=0, ddof=1)
        if len(valid) > 1
        else np.zeros((sample_count, 15)),
        np.median(stack[:, :, 1:], axis=0),
        np.percentile(stack[:, :, 1:], 5, axis=0),
        np.percentile(stack[:, :, 1:], 95, axis=0),
        np.min(stack[:, :, 1:], axis=0),
        np.max(stack[:, :, 1:], axis=0),
    )
    time_table = np.c_[stack[0, :, 0], *stat_arrays]
    header = "time_nav_s\t" + "\t".join(
        f"{field}_{stat}" for stat in stat_names for field in FIELDS
    )
    _save_table(aggregate / "time_statistics.tsv", time_table, header)
    trial_rows: list[dict[str, Any]] = []
    bias_rows: list[dict[str, Any]] = []
    for trial, _ in valid:
        trial_data = json.loads((trial / "trial.json").read_text())
        for row in trial_data["trial_statistics"]["values"]:
            trial_rows.append({"trial": trial.name, **row})
        bias = trial_data["bias_endpoint_errors"]
        for index, field in enumerate(FIELDS[9:]):
            bias_rows.append(
                {
                    "trial": trial.name,
                    "field": field,
                    "estimated": bias["estimated"][index],
                    "injected": bias["injected_repeatability"][index],
                    "error": bias["estimate_minus_injected"][index],
                }
            )

    def write_csv(name: str, rows: list[dict[str, Any]]) -> None:
        with (aggregate / name).open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)

    write_csv("trial_statistics.csv", trial_rows)
    endpoint_rows = []
    for field_index, field in enumerate(FIELDS):
        values = stack[:, -1, field_index + 1]
        endpoint_rows.append(
            {
                "field": field,
                "mean": np.mean(values),
                "sample_std": np.std(values, ddof=1) if len(values) > 1 else 0,
                "median": np.median(values),
                "p05": np.percentile(values, 5),
                "p95": np.percentile(values, 95),
                "min": np.min(values),
                "max": np.max(values),
            }
        )
    write_csv("endpoint_statistics.csv", endpoint_rows)
    write_csv("bias_endpoint_errors.csv", bias_rows)
    plots = []
    time = stack[0, :, 0]
    mean, p05, p95 = stat_arrays[0], stat_arrays[3], stat_arrays[4]
    for index, field in enumerate(FIELDS):
        fig, axis = plt.subplots(figsize=(9, 4.5), constrained_layout=True)
        for trial_data in stack:
            axis.plot(time, trial_data[:, index + 1], color="0.7", linewidth=0.5, alpha=0.6)
        axis.fill_between(
            time, p05[:, index], p95[:, index], color="C0", alpha=0.2, label="P05-P95"
        )
        axis.plot(time, mean[:, index], color="C0", linewidth=1.5, label="mean")
        axis.set(xlabel="navigation time (s)", ylabel=field, title=field)
        axis.grid(alpha=0.25)
        axis.legend()
        filename = f"{index + 1:02d}_{field}.png"
        fig.savefig(figures / filename, dpi=120)
        plt.close(fig)
        plots.append(
            {
                "field": field,
                "file": f"figures/{filename}",
                "trial_curves": len(valid),
                "time_range_s": [1, int(time[-1])],
            }
        )
    _dump(aggregate / "plot_manifest.json", plots)
    summary = {
        "valid_trials": len(valid),
        "failed_trials": len(failed),
        "failures": failed,
        "algorithm_health_code_counts": dict(health),
        "accuracy_judged": False,
    }
    _dump(aggregate / "summary.json", summary)
    return summary


def run_monte_carlo(
    root: Path,
    suite: dict[str, Any],
    driver: Path,
    truths: dict[str, tuple[np.ndarray, np.ndarray, dict[str, Any]]],
    runs: int,
) -> list[dict[str, Any]]:
    results = []
    hz = int(suite["sampling"]["imu_hz"])
    for mode, (ideal, truth, stages) in truths.items():
        shared = root / "shared" / mode / CONDITION
        (shared / "draws").mkdir(parents=True, exist_ok=True)
        draws: dict[int, tuple[np.ndarray, np.ndarray, np.ndarray, dict[str, Any]]] = {}
        for trial in range(1, runs + 1):
            draws[trial] = generate_trial_inputs(ideal, truth, suite, mode, trial)
            _dump(shared / "draws" / f"trial_{trial:03d}.json", draws[trial][3])
        _dump(
            shared / "batch_manifest.json",
            {
                "condition": CONDITION,
                "runs": runs,
                "alignment_mode": mode,
                "shared_draws_across_navigation_modes": True,
            },
        )
        for nav_cfg in suite["monte_carlo_navigation_modes"]:
            condition = root / "cases" / mode / nav_cfg["id"] / CONDITION
            (condition / "trials").mkdir(parents=True, exist_ok=True)
            (condition / "manual_review.yaml").write_text(
                "status: pending\naccuracy_judged: false\nreviewer: null\nnotes: null\n",
                encoding="utf-8",
            )
            for trial in range(1, runs + 1):
                trial_dir = condition / "trials" / f"trial_{trial:03d}"
                trial_dir.mkdir(exist_ok=True)
                imu, gnss, master, draw = draws[trial]
                manifest = {
                    "status": "running",
                    "trial_id": trial,
                    "draw_manifest": os.path.relpath(
                        shared / "draws" / f"trial_{trial:03d}.json", trial_dir
                    ),
                    "navigation_mode": nav_cfg,
                    "stages": stages,
                    "algorithm_hashes": algorithm_hashes(),
                    "accuracy_judged": False,
                }
                gnss_consumed = nav_cfg["id"] != "sins"
                manifest["error_activation"] = {
                    error_id: {
                        "enabled": bool(details["enabled"])
                        and (not error_id.startswith("gnss_") or gnss_consumed),
                        "reason": (
                            "navigation branch consumes no valid GNSS updates"
                            if error_id.startswith("gnss_") and not gnss_consumed
                            else details["reason"]
                        ),
                    }
                    for error_id, details in draw["errors"].items()
                }
                if nav_cfg.get("switch_navigation_s") is not None:
                    for error_id in ("gnss_position", "gnss_velocity"):
                        manifest["error_activation"][error_id]["active_navigation_interval_s"] = [
                            0,
                            float(nav_cfg["switch_navigation_s"]),
                        ]
                try:
                    with tempfile.TemporaryDirectory(
                        prefix="high_rate_", dir=trial_dir
                    ) as temp_name:
                        temp = Path(temp_name)
                        inputs = temp / "inputs"
                        (temp / "outputs").mkdir()
                        _save_inputs(inputs, ideal, truth, imu, gnss, master)
                        case = {
                            "alignment_mode": mode,
                            "alignment_enum": __import__(
                                "sins_feas.config", fromlist=["enum_value"]
                            ).enum_value("alignment", mode),
                            "navigation_mode": "sins" if nav_cfg["id"] == "sins" else "integrated",
                            "post_alignment_command": int(nav_cfg["post_alignment_command"]),
                        }
                        injection = {
                            "avp0_attitude_error_rad": [0.0, 0.0, 0.0],
                            "master_delay_updates": 0,
                        }
                        config = _driver_config(suite, case, temp, truth, injection)
                        switch = nav_cfg.get("switch_navigation_s")
                        if switch is not None:
                            config = config.replace(
                                "phase_schedule=none", f"phase_schedule={float(switch)}:3"
                            )
                            config = config.replace(
                                "phase_schedule_relative=0", "phase_schedule_relative=1"
                            )
                        (temp / "driver.conf").write_text(config, encoding="utf-8")
                        proc = subprocess.run(
                            [str(driver), str(temp / "driver.conf")],
                            text=True,
                            stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT,
                            check=False,
                        )
                        (trial_dir / "run.log").write_text(proc.stdout, encoding="utf-8")
                        if proc.returncode:
                            raise RuntimeError(f"driver exit {proc.returncode}")
                        shutil.move(
                            temp / "outputs" / "navigation.tsv", trial_dir / "navigation.tsv"
                        )
                        _reduce_trial(
                            trial_dir,
                            truth,
                            hz,
                            int(suite["durations"]["navigation_s"]),
                            draw,
                            nav_cfg["id"],
                        )
                        (trial_dir / "navigation.tsv").unlink()
                    manifest["status"] = "completed"
                except Exception as exc:  # noqa: BLE001 - failed trials must remain as evidence
                    manifest["status"] = "failed"
                    manifest["failure"] = str(exc)
                payload = {"manifest": manifest}
                for name in (
                    "trial_statistics",
                    "algorithm_health",
                    "alignment_endpoint",
                    "phase_transitions",
                    "bias_endpoint_errors",
                ):
                    source = trial_dir / f"{name}.json"
                    if source.is_file():
                        payload[name] = json.loads(source.read_text())
                        source.unlink()
                _dump(trial_dir / "trial.json", payload)
            summary = analyze_monte_carlo(condition)
            results.append({"alignment_mode": mode, "navigation_mode": nav_cfg["id"], **summary})
    return results
