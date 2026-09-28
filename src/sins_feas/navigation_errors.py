"""Sample-aligned navigation residuals for analysis, without pass/fail judgments."""

from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import plotly.graph_objects as go

from .geodesy import blh_to_ecef, enu_to_ecef_matrix
from .observation_plots import PLOTLY_CONFIG, interactive_line_style, style_interactive_figure
from .truth_plots import _stage_boundaries

ERROR_LABELS = {
    **{f"attitude_{axis}": f"{axis.title()} error (deg)"
       for axis in ("pitch", "roll", "yaw")},
    **{f"velocity_{axis}": f"{axis.title()} velocity error (m/s)"
       for axis in ("east", "north", "up")},
    **{f"position_{axis}": f"{axis.title()} position error (m)"
       for axis in ("east", "north", "up")},
}


def _angle_error(actual: np.ndarray, truth: np.ndarray) -> np.ndarray:
    return np.rad2deg((actual - truth + np.pi) % (2 * np.pi) - np.pi)


def calculate_errors(truth: np.ndarray, navigation: dict[str, np.ndarray],
                     alignment: dict[str, np.ndarray]) -> dict[str, np.ndarray]:
    """Match navigation row k to truth row sample_index[k], never truth row k."""
    samples = navigation["sample_index"]
    if np.any(samples < 1) or np.any(samples >= len(truth)):
        raise ValueError("navigation sample index outside truth")
    n = len(samples)
    end = int(alignment["alignment_end_sample"])
    seen = bool(alignment["alignment_end_seen"]) and 1 <= end < len(truth)
    attitude = np.full(3, np.nan)
    if seen:
        attitude = _angle_error(alignment["alignment_attitude_rad"], truth[end, :3])
    valid = navigation["output_written"].astype(bool) & (samples > end) if seen else (
        np.zeros(n, dtype=bool))
    error = np.full((n, 9), np.nan)
    output = navigation["output_avp"]
    reference = truth[samples, :9]
    error[valid, :3] = _angle_error(output[valid, :3], reference[valid, :3])
    error[valid, 3:6] = output[valid, 3:6] - reference[valid, 3:6]
    for row in np.flatnonzero(valid):
        position = reference[row, 6:9]
        error[row, 6:9] = (enu_to_ecef_matrix(position).T @
                            (blh_to_ecef(output[row, 6:9]) - blh_to_ecef(position)))
    return {"sample_index": samples, "time_s": navigation["time_s"],
            "alignment_valid": np.array(seen, dtype=np.bool_),
            "alignment_sample": np.array(end, dtype=np.int64),
            "alignment_attitude_error_deg": attitude,
            "output_valid": valid, "avp_error": error}


def series_from_file(path: Path) -> dict[str, np.ndarray]:
    with np.load(path, allow_pickle=False) as saved:
        return {key: saved[key] for key in saved.files}


def render_error_plot(kind: str, series: list[tuple[str, dict[str, np.ndarray]]],
                      output: Path) -> None:
    column = list(ERROR_LABELS).index(kind)
    figure, axis = plt.subplots(figsize=(11, 5), layout="constrained")
    try:
        count = 0
        for label, data in series:
            valid = data["output_valid"] & np.isfinite(data["avp_error"][:, column])
            if valid.any():
                values = np.where(valid, data["avp_error"][:, column], np.nan)
                axis.plot(data["time_s"], values, label=label)
                count += 1
        if count:
            axis.legend(fontsize=8, ncol=3)
        else:
            axis.text(0.5, 0.5, "No valid navigation output after alignment",
                      ha="center", va="center", transform=axis.transAxes)
        axis.set(xlabel="Global time (s)", ylabel=ERROR_LABELS[kind], title=ERROR_LABELS[kind])
        axis.grid(alpha=0.25)
        output.parent.mkdir(parents=True, exist_ok=True)
        figure.savefig(output, dpi=130, format="png")
    finally:
        plt.close(figure)


def render_alignment_table(series: list[tuple[str, dict[str, np.ndarray]]],
                           output: Path) -> None:
    rows = alignment_rows(series) or [["—", "—", "—", "—", "—", "no navigation trials"]]
    figure, axis = plt.subplots(figsize=(11, max(2, 0.4 * len(rows) + 1.3)),
                                layout="constrained")
    try:
        axis.axis("off")
        axis.table(cellText=rows, colLabels=["Trial", "Sample", "Pitch (deg)",
                                                "Roll (deg)", "Yaw (deg)", "Status"],
                   loc="center", cellLoc="center")
        output.parent.mkdir(parents=True, exist_ok=True)
        figure.savefig(output, dpi=130, format="png")
    finally:
        plt.close(figure)


def alignment_rows(series: list[tuple[str, dict[str, np.ndarray]]]) -> list[list[str]]:
    rows = []
    for label, data in series:
        valid = bool(data["alignment_valid"])
        values = data["alignment_attitude_error_deg"]
        rows.append([label, str(int(data["alignment_sample"])) if valid else "—",
                     *([f"{value:.6g}" for value in values] if valid else ["—"] * 3),
                     "complete" if valid else data.get("trial_status", "alignment not completed")])
    return rows


def navigation_html(series: list[tuple[str, dict[str, np.ndarray]]],
                    final_time: float | None = None,
                    segments_path: Path | None = None) -> str:
    """Self-contained second Plotly chart and table for a case browser."""
    import json
    from html import escape

    if final_time is None:
        final_time = max((float(np.max(data["time_s"])) for _, data in series
                          if len(data["time_s"])), default=1.0)
    figure = go.Figure()
    for kind_index, kind in enumerate(ERROR_LABELS):
        for label, data in series:
            column = list(ERROR_LABELS).index(kind)
            values = np.where(data["output_valid"], data["avp_error"][:, column], np.nan)
            figure.add_trace(go.Scatter(x=data["time_s"], y=values, name=label,
                                        mode="lines", line=interactive_line_style(label),
                                        visible=kind_index == 0,
                                        hovertemplate="t=%{x:.12g} s<br>value=%{y:.15g}"
                                                      "<extra>%{fullData.name}</extra>"))
    if segments_path is not None:
        for boundary, _ in _stage_boundaries(segments_path):
            figure.add_vline(x=boundary, line_color="#777", line_dash="dot", line_width=1)
    style_interactive_figure(figure, next(iter(ERROR_LABELS.values())), final_time,
                             "Time (s); navigation output time")
    chart = figure.to_html(full_html=False, include_plotlyjs=False, config=PLOTLY_CONFIG,
                           div_id="navigation-chart")
    rows = "".join("<tr>" + "".join(f"<td>{escape(cell)}</td>" for cell in row) + "</tr>"
                   for row in alignment_rows(series))
    groups = (("Attitude", list(ERROR_LABELS.items())[:3]),
              ("Velocity", list(ERROR_LABELS.items())[3:6]),
              ("Position", list(ERROR_LABELS.items())[6:]))
    sidebar = []
    for heading, entries in groups:
        sidebar.append(f'<div class="nav-group"><h3>{heading}</h3>')
        for kind, label in entries:
            active = kind == next(iter(ERROR_LABELS))
            sidebar.append(
                f'<button type="button" class="error-button{" active" if active else ""}" '
                f'data-error="{kind}" aria-pressed="{str(active).lower()}">'
                f'{escape(label)}</button>')
        sidebar.append("</div>")
    available = [any(np.isfinite(data["avp_error"][:, column]).any()
                     for _, data in series) for column in range(9)]
    script = ("<script>const errorKinds=" + json.dumps(list(ERROR_LABELS)) + ";"
              "const errorLabels=" + json.dumps(ERROR_LABELS) + ";"
              "const errorAvailable=" + json.dumps(available) + ";"
              f"const errorFinalTime={final_time!r};"
              f"const errorCount={len(series)};"
              "const navPlot=document.getElementById('navigation-chart');"
              "document.querySelectorAll('[data-error]').forEach(button=>{"
              "button.onclick=()=>{const kind=button.dataset.error;"
              "const index=errorKinds.indexOf(kind);"
              "Plotly.update(navPlot,{visible:Array.from("
              "{length:errorKinds.length*errorCount},(_,i)=>"
              "Math.floor(i/errorCount)===index)},{'yaxis.title.text':errorLabels[kind],"
              "'yaxis.autorange':true,'xaxis.range':[0,errorFinalTime]});"
              "document.getElementById('navigation-current-variable').textContent="
              "errorLabels[kind];"
              "document.getElementById('navigation-empty').hidden=errorAvailable[index];"
              "document.querySelectorAll('.error-button').forEach(item=>{"
              "const active=item===button;item.classList.toggle('active',active);"
              "item.setAttribute('aria-pressed',String(active));});"
              "};});"
              "document.getElementById('navigation-reset-view').onclick=()=>{"
              "Plotly.relayout(navPlot,{'xaxis.range':[0,errorFinalTime],"
              "'yaxis.autorange':true});};</script>")
    return ('<div class="workspace navigation-workspace">'
            '<aside class="sidebar" aria-label="Navigation error variables">'
            '<div class="sidebar-title">Select variable</div>' + "".join(sidebar) +
            '</aside><main class="panel navigation-panel"><div class="panel-head">'
            '<div><div class="eyebrow">Navigation AVP error · Current variable</div>'
            '<h2 id="navigation-current-variable">' +
            escape(next(iter(ERROR_LABELS.values()))) + '</h2></div>'
            '<button class="reset" id="navigation-reset-view" type="button">Reset view'
            '</button></div><p class="hint">Hover for values · Drag or scroll to zoom · '
            'Use the toolbar to pan · Click legend entries to toggle trials</p>'
            '<div class="chart">' + chart + '</div><p id="navigation-empty"' +
            (" hidden" if available[0] else "") +
            ">No valid data: alignment did not complete, navigation failed, or no output "
            "was refreshed after alignment.</p>"
            '<div class="footer"><span>Stage boundaries: dashed lines on time plots</span>'
            '<span>Values come from saved navigation outputs; navigation health and '
            'engineering accuracy are not assessed</span></div>'
            '<section><h2>Alignment attitude error</h2><table><thead><tr><th>Trial</th>'
            '<th>Sample</th><th>Pitch (deg)</th><th>Roll (deg)</th><th>Yaw (deg)</th>'
            '<th>Status</th></tr></thead><tbody>' + rows +
            '</tbody></table></section></main></div>' + script)
