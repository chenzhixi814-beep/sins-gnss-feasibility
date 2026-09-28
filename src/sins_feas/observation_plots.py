"""Per-variable views of saved observations, using saved trajectory coordinates."""

from __future__ import annotations

import json
import re
from html import escape
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import plotly.graph_objects as go

from .truth_plots import _stage_boundaries, enu_displacement, imu_rates

PLOT_LABELS = {
    **{f"imu_gyro_{axis}": f"IMU angular rate {axis.upper()} (deg/s)" for axis in "rfu"},
    **{f"imu_accel_{axis}": f"IMU specific force {axis.upper()} (g₀)" for axis in "rfu"},
    **{f"master_attitude_{axis}": f"Master {axis} (deg)"
       for axis in ("pitch", "roll", "yaw")},
    **{f"master_velocity_{axis}": f"Master {axis} velocity (m/s)"
       for axis in ("east", "north", "up")},
    **{f"master_position_{axis}": f"Master {axis} displacement from truth start (m)"
       for axis in ("east", "north", "up")},
    **{f"gnss_velocity_{axis}": f"GNSS {axis} velocity (m/s)"
       for axis in ("east", "north", "up")},
    **{f"gnss_position_{axis}": f"GNSS {axis} displacement from truth start (m)"
       for axis in ("east", "north", "up")},
}

PLOTLY_CONFIG = {"scrollZoom": True, "displaylogo": False, "responsive": True}


def interactive_line_style(label: str) -> dict[str, str | float]:
    """Keep observation and navigation trial colors and weights identical."""
    if label.startswith("monte_carlo"):
        return {"color": "rgba(44,160,44,0.45)", "width": 1}
    if label.startswith("zero") or label == "truth":
        return {"color": "#1f77b4", "width": 2.2, "dash": "solid"}
    return {"color": "#ff7f0e", "width": 2.2, "dash": "dash"}


def style_interactive_figure(figure: go.Figure, y_title: str, final_time: float,
                             x_title: str) -> None:
    """Apply the same typography, axes, spacing, legend and interaction defaults."""
    figure.update_layout(
        height=610, template="plotly_white", hovermode="closest", dragmode="zoom",
        margin={"t": 28, "r": 32, "b": 90, "l": 76},
        paper_bgcolor="white", plot_bgcolor="white",
        font={"family": "system-ui, sans-serif", "color": "#334155", "size": 12},
        xaxis={"title": x_title, "range": [0, final_time],
               "gridcolor": "#e8edf5", "zerolinecolor": "#d7deea",
               "showspikes": True, "spikecolor": "#94a3b8", "spikedash": "dot"},
        yaxis={"title": y_title, "gridcolor": "#e8edf5", "zerolinecolor": "#d7deea"},
        legend={"orientation": "h", "y": -0.2, "x": 0, "font": {"size": 12}},
        hoverlabel={"bgcolor": "white", "font": {"color": "#172033"}})


def observation_series(path: Path, origin: np.ndarray) -> dict[str, tuple[np.ndarray, np.ndarray]]:
    """Return time and value vectors, filtering invalid AVP and GNSS samples."""
    with np.load(path) as saved:
        imu = saved["imu"]
        master = saved["master"][saved["master_valid"]]
        gnss = saved["gnss"][saved["gnss_valid"]]
    gyro, accel = imu_rates(imu)
    result = {}
    for group, values in (("gyro", gyro), ("accel", accel)):
        for index, axis in enumerate("rfu"):
            result[f"imu_{group}_{axis}"] = (imu[:, 6], values[:, index])
    for group, values, time in (("master", master, master[:, 9]),
                                ("gnss", gnss, gnss[:, 6])):
        if group == "master":
            for index, axis in enumerate(("pitch", "roll", "yaw")):
                result[f"master_attitude_{axis}"] = (time, np.rad2deg(values[:, index]))
            velocity = values[:, 3:6]
            position = values[:, 6:9]
        else:
            velocity = values[:, :3]
            position = values[:, 3:6]
        # Include the actual trajectory origin before the first sparse observation.
        displacement = enu_displacement(np.vstack((origin, position)))[1:]
        for index, axis in enumerate(("east", "north", "up")):
            result[f"{group}_velocity_{axis}"] = (time, velocity[:, index])
            result[f"{group}_position_{axis}"] = (time, displacement[:, index])
    return result


def render_observation_plot(kind: str, series: list[tuple[str, dict]],
                            segments_path: Path, final_time: float,
                            output_path: Path) -> None:
    """Render one variable from all successfully saved trials in a case."""
    if kind not in PLOT_LABELS:
        raise ValueError(f"unknown observation plot: {kind}")
    figure, axis = plt.subplots(figsize=(11, 5), layout="constrained")
    try:
        for label, values in series:
            time, samples = values[kind]
            if label.startswith("monte_carlo"):
                style = {"color": "C2", "linewidth": 0.85, "alpha": 0.45}
            elif label.startswith("zero"):
                style = {"color": "C0", "linewidth": 1.8, "linestyle": "-"}
            else:
                style = {"color": "C1", "linewidth": 1.8, "linestyle": "--"}
            axis.plot(time, samples, label=label, **style)
        for boundary, _ in _stage_boundaries(segments_path):
            axis.axvline(boundary, color="0.35", linestyle=":", linewidth=0.8)
        axis.set_xlim(0, final_time)
        axis.set_xlabel("Time (s); IMU sample time" if kind.startswith("imu_")
                        else "Time (s); observation send time")
        axis.set_ylabel(PLOT_LABELS[kind])
        axis.set_title(PLOT_LABELS[kind])
        if kind.startswith("master_"):
            axis.text(0.01, 0.98, "AVP values may come from a delayed read time",
                      transform=axis.transAxes, va="top", fontsize=9)
        axis.grid(alpha=0.25)
        axis.legend(loc="best", fontsize=8, ncol=3)
        output_path.parent.mkdir(parents=True, exist_ok=True)
        figure.savefig(output_path, dpi=130, format="png")
    finally:
        plt.close(figure)


def render_observation_browser(case_id: str, series: list[tuple[str, dict]],
                               segments_path: Path, final_time: float,
                               output_path: Path, *,
                               labels: dict[str, str] | None = None,
                               groups: tuple | None = None,
                               truth_track_time: np.ndarray | None = None,
                               track_markers: list[int] | None = None,
                               navigation_section: str = "") -> None:
    """Write one self-contained, offline viewer for all 21 saved observation series."""
    figure = go.Figure()
    labels = PLOT_LABELS if labels is None else labels
    kinds = list(labels)
    for kind in kinds:
        for label, values in series:
            time, samples = values[kind]
            line = interactive_line_style(label)
            track = kind == "track_east_north"
            markers = None
            if track:
                sizes = np.zeros(len(time), dtype=int)
                sizes[track_markers or [0]] = 8
                markers = {"size": sizes, "color": "#c2410c"}
            figure.add_trace(go.Scatter(
                x=time, y=samples, name=label, mode="lines+markers" if track else "lines",
                line=line, marker=markers, visible=kind == kinds[0],
                customdata=truth_track_time if track else None,
                hovertemplate=("t=%{customdata:.12g} s<br>East=%{x:.15g} m"
                               "<br>North=%{y:.15g} m<extra></extra>" if track else
                               "t=%{x:.12g} s<br>value=%{y:.15g}<extra>%{fullData.name}</extra>")))
    for boundary, _ in _stage_boundaries(segments_path):
        figure.add_vline(x=boundary, line_color="#777", line_dash="dot", line_width=1)
    style_interactive_figure(figure, labels[kinds[0]], final_time,
                             "Time (s); IMU sample time")
    chart = figure.to_html(full_html=False, include_plotlyjs=True,
                           config=PLOTLY_CONFIG, div_id="observation-chart")
    # Plotly's bundled calendar code contains Han literals; keep the offline script
    # equivalent while ensuring the generated HTML contains no Chinese characters.
    chart = re.sub(r"[\u3400-\u9fff\uf900-\ufaff]",
                   lambda match: f"\\u{ord(match.group()):04x}", chart)
    groups = groups or (
        ("IMU", (("Angular rate R", "imu_gyro_r"), ("Angular rate F", "imu_gyro_f"),
                 ("Angular rate U", "imu_gyro_u"), ("Specific force R", "imu_accel_r"),
                 ("Specific force F", "imu_accel_f"), ("Specific force U", "imu_accel_u"))),
        ("Master AVP", (("Attitude Pitch", "master_attitude_pitch"),
                        ("Attitude Roll", "master_attitude_roll"),
                        ("Attitude Yaw", "master_attitude_yaw"),
                        ("Velocity East", "master_velocity_east"),
                        ("Velocity North", "master_velocity_north"),
                        ("Velocity Up", "master_velocity_up"),
                        ("Position East", "master_position_east"),
                        ("Position North", "master_position_north"),
                        ("Position Up", "master_position_up"))),
        ("GNSS", (("Velocity East", "gnss_velocity_east"),
                  ("Velocity North", "gnss_velocity_north"),
                  ("Velocity Up", "gnss_velocity_up"),
                  ("Position East", "gnss_position_east"),
                  ("Position North", "gnss_position_north"),
                  ("Position Up", "gnss_position_up"))),
    )
    navigation = []
    for heading, entries in groups:
        navigation.append(f'<div class="nav-group"><h3>{heading}</h3>')
        for label, kind in entries:
            selected = kind == kinds[0]
            navigation.append(
                f'<button type="button" class="variable-button{" active" if selected else ""}" '
                f'data-kind="{kind}" aria-pressed="{str(selected).lower()}">{label}</button>')
        navigation.append("</div>")
    styles = """
        :root { color-scheme: light; font-family: system-ui, -apple-system, BlinkMacSystemFont,
            "Segoe UI", sans-serif; color: #172033; background: #f3f6fb; }
        * { box-sizing: border-box; }
        body { margin: 0; }
        button { font: inherit; }
        .shell { max-width: 1760px; margin: auto; padding: 28px 32px 36px; }
        .topline { display: flex; align-items: flex-start; justify-content: space-between;
            gap: 24px; margin-bottom: 24px; }
        .eyebrow { color: #5265a4; font-size: 11px; font-weight: 750; letter-spacing: .13em;
            text-transform: uppercase; }
        h1 { margin: 7px 0 4px; font-size: clamp(25px, 2.3vw, 34px); letter-spacing: -.035em; }
        .subtitle { margin: 0; color: #64748b; font-size: 14px; }
        .stats { display: flex; flex-wrap: wrap; justify-content: flex-end; gap: 8px; }
        .stat { border: 1px solid #dce5f0; border-radius: 999px; background: #fff;
            padding: 8px 12px; color: #42516a; font-size: 12px; white-space: nowrap; }
        .stat strong { color: #18243a; font-weight: 700; }
        .workspace { display: grid; grid-template-columns: 238px minmax(0, 1fr);
            align-items: start; gap: 18px; }
        .navigation-workspace { margin-top: 18px; }
        .sidebar, .panel { background: #fff; border: 1px solid #dfe7f1;
            border-radius: 16px; box-shadow: 0 7px 26px rgba(28, 47, 84, .045); }
        .sidebar { padding: 20px 12px 18px; max-height: calc(100vh - 175px);
            min-height: 520px; overflow-y: auto; }
        .sidebar-title { padding: 0 10px 12px; font-weight: 700; font-size: 15px; }
        .nav-group { margin: 8px 0 16px; }
        .nav-group h3 { margin: 0 0 6px; padding: 0 10px; color: #8290a5;
            font-size: 11px; font-weight: 750; letter-spacing: .1em; text-transform: uppercase; }
        .variable-button, .error-button { display: block; width: 100%; margin: 2px 0;
            padding: 9px 11px;
            border: 0; border-radius: 9px; background: transparent; color: #42516a;
            text-align: left; font-size: 13px; cursor: pointer; }
        .variable-button:hover, .error-button:hover { background: #f2f5fb; color: #223b75; }
        .variable-button.active, .error-button.active { background: #eaf0ff;
            color: #284eb8; font-weight: 700; }
        .variable-button:focus-visible, .error-button:focus-visible,
        .reset:focus-visible { outline: 2px solid #4169d8;
            outline-offset: 2px; }
        .panel { min-width: 0; overflow: hidden; }
        .panel-head { display: flex; justify-content: space-between; align-items: flex-start;
            gap: 12px; padding: 24px 28px 0; }
        .panel h2 { margin: 5px 0 0; font-size: 22px; letter-spacing: -.025em; }
        .reset { padding: 8px 12px; background: #fff; border: 1px solid #d9e2ef;
            border-radius: 9px; color: #344563; cursor: pointer; font-size: 12px; white-space: nowrap; }
        .reset:hover { background: #f4f7fc; }
        .hint { color: #64748b; font-size: 12px; padding: 9px 28px 0; }
        .delay-note { margin: 12px 28px 0; padding: 10px 12px; border-radius: 9px;
            background: #fff7e9; color: #765719; font-size: 12px; }
        .delay-note[hidden] { display: none; }
        .chart { padding: 0 14px 8px; }
        .footer { display: flex; flex-wrap: wrap; justify-content: space-between; gap: 8px;
            padding: 2px 28px 22px; color: #718096; font-size: 11px; }
        .panel section { padding: 18px 28px 28px; border-top: 1px solid #e2e8f0; }
        .panel section table { width: 100%; border-collapse: collapse; margin: 12px 0 16px;
            font-size: 12px; }
        .panel section th, .panel section td { border-bottom: 1px solid #e2e8f0;
            padding: 8px; text-align: left; }
        .navigation-panel #navigation-empty { margin: 8px 28px 18px; color: #765719;
            font-size: 12px; }
        @media (max-width: 850px) {
            .shell { padding: 18px 12px; }
            .topline { flex-direction: column; }
            .stats { justify-content: flex-start; }
            .workspace { grid-template-columns: 1fr; }
            .sidebar { min-height: 0; max-height: 210px; }
            .panel-head { padding: 18px 16px 0; }
            .hint, .footer { padding-left: 16px; padding-right: 16px; }
        }
    """
    behavior = """
        const plot = document.getElementById("observation-chart");
        const kinds = __KINDS__;
        const labels = __LABELS__;
        const count = __COUNT__;
        const finalTime = __FINAL_TIME__;
        const truth = __TRUTH__;
        const stageShapes = plot.layout.shapes || [];
        document.querySelectorAll(".variable-button").forEach(button => {
            button.addEventListener("click", () => {
                const kind = button.dataset.kind;
                const index = kinds.indexOf(kind);
                const visible = Array.from({length: kinds.length * count},
                    (_, trace) => Math.floor(trace / count) === index);
                Plotly.update(plot, {visible}, {
                    "yaxis.title.text": kind === "track_east_north"
                        ? "North displacement (m)" : labels[kind],
                    "yaxis.autorange": true,
                    "yaxis.scaleanchor": kind === "track_east_north" ? "x" : null,
                    "xaxis.autorange": kind === "track_east_north",
                    "xaxis.range": kind === "track_east_north" ? null : [0, finalTime],
                    "xaxis.title.text": kind === "track_east_north"
                        ? "East displacement (m)" : kind.startsWith("imu_")
                        ? "Time (s); IMU sample time" : truth
                        ? "Time (s); truth sample time" : "Time (s); observation send time",
                    "shapes": kind === "track_east_north" ? [] : stageShapes
                });
                document.getElementById("current-variable").textContent = labels[kind];
                document.getElementById("delay-note").hidden = !kind.startsWith("master_");
                document.getElementById("reset-view").dataset.track =
                    String(kind === "track_east_north");
                document.querySelectorAll(".variable-button").forEach(item => {
                    const active = item === button;
                    item.classList.toggle("active", active);
                    item.setAttribute("aria-pressed", String(active));
                });
            });
        });
        document.getElementById("reset-view").addEventListener("click", () => {
            Plotly.relayout(plot, document.getElementById("reset-view").dataset.track === "true"
                ? {"xaxis.autorange": true, "yaxis.autorange": true}
                : {"xaxis.range": [0, finalTime], "yaxis.autorange": true});
        });
    """
    behavior = (behavior.replace("__KINDS__", json.dumps(kinds))
                .replace("__LABELS__", json.dumps(labels, ensure_ascii=False))
                .replace("__COUNT__", str(len(series)))
                .replace("__FINAL_TIME__", repr(final_time))
                .replace("__TRUTH__", "true" if truth_track_time is not None else "false"))
    html = ("<!doctype html><html lang=\"en\"><head><meta charset=\"utf-8\">"
            "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">"
            "<title>" + ("Trajectory truth" if truth_track_time is not None else
            "Observation curves") +
            " · " + escape(case_id) + "</title><style>" + styles + "</style>"
            "</head><body><div class=\"shell\"><header class=\"topline\"><div>"
            "<div class=\"eyebrow\">Offline explorer</div>"
            "<h1>" + ("Trajectory truth" if truth_track_time is not None else
            "Observation curves") +
            "</h1><p class=\"subtitle\">" + escape(case_id) + "</p>"
            "</div><div class=\"stats\"><span class=\"stat\"><strong>" +
            str(len(series)) + "</strong> " + ("truth series" if truth_track_time is not None else
            "successful trials") + "</span><span class=\"stat\"><strong>" + str(len(kinds)) +
            "</strong> variables</span><span class=\"stat\">Trajectory <strong>" +
            f"{final_time:g}" + " s</strong></span></div></header><div class=\"workspace\">"
            "<aside class=\"sidebar\"><div class=\"sidebar-title\">Select variable</div>" +
            "".join(navigation) + "</aside><main class=\"panel\"><div class=\"panel-head\">"
            "<div><div class=\"eyebrow\">Current variable</div><h2 id=\"current-variable\">" +
            escape(labels[kinds[0]]) + "</h2></div>"
            "<button class=\"reset\" id=\"reset-view\" type=\"button\">Reset view</button>"
            "</div><p class=\"hint\">Hover for values · Drag or scroll to zoom · "
            "Use the toolbar to pan · Click legend entries to toggle trials</p>"
            "<p class=\"delay-note\" id=\"delay-note\" hidden>Master AVP may come from a "
            "delayed read time; the horizontal axis is the observation send time.</p>"
            "<div class=\"chart\">" + chart + "</div>"
            "<div class=\"footer\"><span>Stage boundaries: dashed lines on time plots, "
            "dots on the trajectory plot</span>"
            "<span>Values come from saved " + ("truth" if truth_track_time is not None else
            "observation") + " samples; navigation health and engineering accuracy are not "
            "assessed</span>"
            "</div></main></div>" + navigation_section + "</div><script>" + behavior +
            "</script></body></html>")
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(html, encoding="utf-8")
