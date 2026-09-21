from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.backends.backend_pdf import PdfPages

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
    figures = []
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
        figures.append(fig)
    rows = []
    for metric, components in result["statistics"].items():
        for component, stats in components.items():
            rows.append(f"<tr><td>{metric}</td><td>{component}</td><td>{stats['mean']:.6g}</td>"
                        f"<td>{stats['std']:.6g}</td><td>{stats['median']:.6g}</td>"
                        f"<td>{stats['max_abs']:.6g}</td><td>{stats['p95_abs']:.6g}</td>"
                        f"<td>{stats['p99_abs']:.6g}</td></tr>")
    violation_html = "<p>None.</p>" if not result["violations"] else "<pre>" + \
        json.dumps(result["violations"], ensure_ascii=False, indent=2) + "</pre>"
    html = f"""<!doctype html><html><head><meta charset='utf-8'><title>SINS/GNSS report</title>
<style>body{{font:14px system-ui;margin:2rem;max-width:1100px}}table{{border-collapse:collapse}}
th,td{{border:1px solid #bbb;padding:.35rem;text-align:right}}th:first-child,td:first-child,
th:nth-child(2),td:nth-child(2){{text-align:left}}img{{max-width:100%}}</style></head><body>
<h1>SINS/GNSS experiment report</h1><p><strong>Result: {'PASS' if result['passed'] else 'FAIL'}</strong>
 · evaluated {result['evaluated_samples']} samples from {result['start_time_s']:.3f}s to
 {result['end_time_s']:.3f}s.</p><h2>Statistics</h2><table><thead><tr><th>Metric</th>
<th>Component</th><th>Mean</th><th>Std</th><th>Median</th><th>Max |x|</th>
<th>P95 |x|</th><th>P99 |x|</th></tr></thead><tbody>{''.join(rows)}</tbody></table>
<h2>First threshold crossings</h2>{violation_html}
<h2>Error histories</h2>{''.join(f"<img src='{name}.png'>" for name in labels)}</body></html>"""
    (output_dir / "report.html").write_text(html, encoding="utf-8")
    with PdfPages(output_dir / "report.pdf", metadata={"Title": "SINS/GNSS report"}) as pdf:
        cover, axis = plt.subplots(figsize=(8.27, 11.69))
        axis.axis("off")
        axis.text(0.05, 0.95, "SINS/GNSS experiment report", fontsize=22, va="top")
        axis.text(0.05, 0.89, config["experiment"]["name"], fontsize=12, color="#444")
        axis.text(0.05, 0.83, "PASS" if result["passed"] else "FAIL", fontsize=28,
                  color="green" if result["passed"] else "red")
        axis.text(0.05, 0.77,
                  f"Evaluation window: {result['start_time_s']:.3f} to "
                  f"{result['end_time_s']:.3f} s\nSamples: {result['evaluated_samples']:,}",
                  va="top", fontsize=11, linespacing=1.5)
        summary_rows = []
        units = {"attitude_deg": "deg", "velocity_mps": "m/s", "position_m": "m"}
        for metric, limit in (("attitude_deg", config["acceptance"]["attitude_deg"]),
                              ("velocity_mps", config["acceptance"]["velocity_mps"]),
                              ("position_m", config["acceptance"]["position_m"])):
            maximum = result["statistics"][metric]["combined"]["max_abs"]
            summary_rows.append([metric, f"{maximum:.6g}", f"{float(limit):.6g}", units[metric]])
        table = axis.table(cellText=summary_rows, colLabels=["Metric", "Max |error|", "Limit", "Unit"],
                           cellLoc="left", colLoc="left", bbox=[0.05, 0.48, 0.9, 0.19])
        table.auto_set_font_size(False); table.set_fontsize(10)
        axis.text(0.05, 0.42, "First threshold crossings", fontsize=13, weight="bold")
        violation_text = ("None" if not result["violations"]
                          else json.dumps(result["violations"], ensure_ascii=False, indent=2))
        axis.text(0.05, 0.39, violation_text, va="top", family="monospace", fontsize=8)
        axis.text(0.5, 0.025, "Page 1 of 4", ha="center", fontsize=8, color="#666")
        pdf.savefig(cover)
        plt.close(cover)
        for page, figure in enumerate(figures, start=2):
            figure.text(0.99, 0.01, f"Page {page} of 4", ha="right", fontsize=7, color="#666")
            pdf.savefig(figure)
            plt.close(figure)
