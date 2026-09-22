from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

RE = 6_378_137.0
R2D = 180.0 / np.pi


def _wrap_angle(value: np.ndarray) -> np.ndarray:
    return (value + np.pi) % (2 * np.pi) - np.pi


def _metric_stats(values: np.ndarray) -> dict[str, float]:
    absolute = np.abs(values)
    return {
        "mean": float(np.mean(values)), "std": float(np.std(values)),
        "median": float(np.median(values)), "max_abs": float(np.max(absolute)),
        "p95_abs": float(np.percentile(absolute, 95)),
        "p99_abs": float(np.percentile(absolute, 99)),
    }


def analyze(nav_path: Path, truth_path: Path, config: dict[str, Any], output_dir: Path
            ) -> dict[str, Any]:
    nav = np.genfromtxt(nav_path, delimiter="\t", names=True, dtype=None, encoding="utf-8")
    truth = np.genfromtxt(truth_path, delimiter="\t", names=True)
    if nav.ndim == 0 or truth.ndim == 0:
        raise ValueError("navigation output or truth contains fewer than two samples")
    count = min(len(nav), len(truth))
    nav, truth = nav[:count], truth[:count]
    time_s = np.asarray(nav["time_s"], float)
    phase_code = np.asarray(nav["phase_code"], int)
    valid = np.isin(phase_code, [3, 5, 6, 8])
    if not np.any(valid):
        valid = time_s >= float(config["navigation"].get("alignment_duration_s", 0))
    attitude = np.column_stack([nav["pitch_rad"], nav["roll_rad"], nav["yaw_rad"]])
    truth_attitude = np.column_stack([truth["pitch_rad"], truth["roll_rad"], truth["yaw_rad"]])
    attitude_error = _wrap_angle(attitude - truth_attitude) * R2D
    velocity = np.column_stack([nav["ve"], nav["vn"], nav["vu"]])
    truth_velocity = np.column_stack([truth["ve"], truth["vn"], truth["vu"]])
    velocity_error = velocity - truth_velocity
    lat = truth["lat_rad"]
    position_error = np.column_stack([
        (nav["lon_rad"] - truth["lon_rad"]) * RE * np.cos(lat),
        (nav["lat_rad"] - truth["lat_rad"]) * RE,
        nav["alt_m"] - truth["alt_m"],
    ])
    errors = {
        "attitude_deg": np.c_[attitude_error, np.linalg.norm(attitude_error, axis=1)],
        "velocity_mps": np.c_[velocity_error, np.linalg.norm(velocity_error, axis=1)],
        "position_m": np.c_[position_error, np.linalg.norm(position_error, axis=1)],
    }
    component_names = {
        "attitude_deg": ["pitch", "roll", "yaw", "combined"],
        "velocity_mps": ["east", "north", "up", "combined"],
        "position_m": ["east", "north", "up", "combined"],
    }
    statistics: dict[str, Any] = {}
    for metric, values in errors.items():
        statistics[metric] = {name: _metric_stats(values[valid, index])
                              for index, name in enumerate(component_names[metric])}
    limits = config["acceptance"]
    threshold_map = {"attitude_deg": float(limits["attitude_deg"]),
                     "velocity_mps": float(limits["velocity_mps"]),
                     "position_m": float(limits["position_m"])}
    violations = []
    for metric, threshold in threshold_map.items():
        values = np.abs(errors[metric][:, 3])
        indices = np.flatnonzero(valid & (values > threshold))
        if len(indices):
            idx = int(indices[0])
            parts = np.abs(errors[metric][idx, :3])
            violations.append({"metric": metric, "time_s": float(time_s[idx]),
                               "segment_id": int(truth["segment_id"][idx]),
                               "component": component_names[metric][int(np.argmax(parts))],
                               "value": float(values[idx]), "limit": threshold})
    result = {
        "passed": not violations,
        "evaluated_samples": int(np.count_nonzero(valid)),
        "start_time_s": float(time_s[valid][0]),
        "end_time_s": float(time_s[valid][-1]),
        "statistics": statistics,
        "violations": violations,
        "error_codes": sorted({int(value) for value in np.asarray(nav["error_code"])[valid]}),
    }
    output_dir.mkdir(parents=True, exist_ok=True)
    with (output_dir / "statistics.json").open("w", encoding="utf-8") as stream:
        json.dump(result, stream, ensure_ascii=False, indent=2)
    np.savetxt(output_dir / "errors.tsv",
               np.c_[time_s, errors["attitude_deg"], errors["velocity_mps"],
                     errors["position_m"], phase_code], delimiter="\t", fmt="%.12g",
               header="time_s\tatt_pitch_deg\tatt_roll_deg\tatt_yaw_deg\tatt_combined_deg\t"
                      "vel_e\tvel_n\tvel_u\tvel_combined\tpos_e\tpos_n\tpos_u\t"
                      "pos_combined\tphase_code", comments="")
    create_reports(result, time_s, errors, valid, output_dir, config)
    return result


def create_reports(result: dict[str, Any], time_s: np.ndarray, errors: dict[str, np.ndarray],
                   valid: np.ndarray, output_dir: Path, config: dict[str, Any]) -> None:
    labels = {"attitude_deg": ("Attitude error", "deg"),
              "velocity_mps": ("Velocity error", "m/s"),
              "position_m": ("Position error", "m")}
    for metric, values in errors.items():
        fig, axis = plt.subplots(figsize=(10, 4.8), constrained_layout=True)
        for index, name in enumerate(("x/east", "y/north", "z/up", "combined")):
            axis.plot(time_s[valid], values[valid, index], label=name, linewidth=0.8)
        axis.axhline(float(config["acceptance"][metric.replace("attitude_deg", "attitude_deg")
                                                   .replace("velocity_mps", "velocity_mps")
                                                   .replace("position_m", "position_m")]),
                     color="red", linestyle="--", linewidth=0.8, label="limit")
        axis.set(title=labels[metric][0], xlabel="Time (s)", ylabel=labels[metric][1])
        axis.grid(True, alpha=0.25); axis.legend(ncol=5, fontsize=8)
        fig.savefig(output_dir / f"{metric}.png", dpi=150)
        plt.close(fig)
    lines = [
        f"# SINS/GNSS experiment: {config['experiment']['name']}",
        "",
        f"**Result:** {'PASS' if result['passed'] else 'FAIL'}",
        "",
        (f"Evaluated {result['evaluated_samples']} samples from "
         f"{result['start_time_s']:.3f} s to {result['end_time_s']:.3f} s."),
        "",
        "## Statistics",
        "",
        "| Metric | Component | Mean | Std | Median | Max absolute | P95 absolute | P99 absolute |",
        "| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for metric, components in result["statistics"].items():
        for component, stats in components.items():
            lines.append(
                f"| {metric} | {component} | {stats['mean']:.6g} | {stats['std']:.6g} | "
                f"{stats['median']:.6g} | {stats['max_abs']:.6g} | "
                f"{stats['p95_abs']:.6g} | {stats['p99_abs']:.6g} |"
            )
    lines.extend(("", "## First threshold crossings", ""))
    if result["violations"]:
        lines.extend(("```json", json.dumps(result["violations"], ensure_ascii=False, indent=2),
                      "```", ""))
    else:
        lines.extend(("None.", ""))
    lines.extend(("## Error histories", ""))
    for metric, (label, _) in labels.items():
        lines.extend((f"### {label}", "", f"![{label}]({metric}.png)", ""))
    (output_dir / "report.md").write_text("\n".join(lines).rstrip() + "\n", encoding="utf-8")
