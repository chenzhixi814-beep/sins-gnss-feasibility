"""Notebook for comparing continuous navigation output against its full truth."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any


def write_navigation_notebook(run_dir: Path) -> Path:
    def cell(source: str, kind: str = "code") -> dict[str, Any]:
        result: dict[str, Any] = {"cell_type": kind, "metadata": {},
                                  "source": source.splitlines(keepends=True)}
        if kind == "code":
            result.update(execution_count=None, outputs=[])
        return result

    cells = [
        cell("# Navigation output versus complete truth\n\n"
             "Each comparison panel shows the navigation and truth trajectories, "
             "then navigation minus truth below. Attitude errors are arcminutes, "
             "velocity errors are m/s, and position errors are meters. Latitude and "
             "longitude traces are degrees. Uninitialized zero position outputs are "
             "omitted from position traces and errors.\n",
             "markdown"),
        cell(f"""from pathlib import Path
import json
import numpy as np
import matplotlib.pyplot as plt
from IPython.display import display

run_dir = Path({str(run_dir.resolve())!r})
truth = np.genfromtxt(run_dir / 'inputs' / 'truth_avp.tsv', delimiter='\\t', names=True)
nav = np.genfromtxt(run_dir / 'outputs' / 'navigation.tsv', delimiter='\\t',
                    names=True, dtype=None, encoding='utf-8')
transitions = json.loads((run_dir / 'phase_transitions.json').read_text())
assert len(nav) == len(truth) == transitions['input_samples']
assert np.allclose(nav['time_s'], truth['time_s'], rtol=0, atol=1e-10)
time = truth['time_s']
alignment_end = transitions['alignment_end']['time_s']
switch_time = transitions['integrated_start']['time_s']
print(json.dumps(transitions, ensure_ascii=False, indent=2))
"""),
        cell("""# Latitude/longitude traces are degrees; their errors use the requested radius.
earth_radius = 6371004.0
fields = (
    ('pitch', 'pitch_rad', 'deg', 'arcmin', 180 / np.pi, 180 * 60 / np.pi, 0.0),
    ('roll', 'roll_rad', 'deg', 'arcmin', 180 / np.pi, 180 * 60 / np.pi, 0.0),
    ('yaw', 'yaw_rad', 'deg', 'arcmin', 180 / np.pi, 180 * 60 / np.pi, 0.0),
    ('east velocity', 've', 'm/s', 'm/s', 1.0, 1.0, 0.0),
    ('north velocity', 'vn', 'm/s', 'm/s', 1.0, 1.0, 0.0),
    ('up velocity', 'vu', 'm/s', 'm/s', 1.0, 1.0, 0.0),
    ('longitude', 'lon_rad', 'deg', 'm', 180 / np.pi, earth_radius, 0.0),
    ('latitude', 'lat_rad', 'deg', 'm', 180 / np.pi, earth_radius, 0.0),
    ('altitude', 'alt_m', 'm', 'm', 1.0, 1.0, 0.0),
)

def compare(start_s, end_s, stride=1):
    selected = np.flatnonzero((time >= start_s) & (time <= end_s))[::stride]
    fig = plt.figure(figsize=(18, 17), layout='constrained')
    panels = fig.add_gridspec(3, 3)
    for panel, spec in zip(panels, fields):
        label, column, trace_unit, error_unit, trace_scale, error_scale, origin = spec
        inner = panel.subgridspec(2, 1, height_ratios=(2, 1), hspace=0.05)
        trace_ax = fig.add_subplot(inner[0])
        error_ax = fig.add_subplot(inner[1], sharex=trace_ax)
        computed = np.asarray(nav[column][selected], dtype=float)
        if column in ('lon_rad', 'lat_rad', 'alt_m'):
            computed = np.where(computed == 0.0, np.nan, computed)
        trace_ax.plot(time[selected], (truth[column][selected] - origin) * trace_scale,
                      label='truth', lw=1.4)
        trace_ax.plot(time[selected], (computed - origin) * trace_scale,
                      label='navigation', lw=0.9, alpha=0.8)
        error = (computed - truth[column][selected]) * error_scale
        error_ax.plot(time[selected], error, color='tab:purple', lw=0.8)
        for ax in (trace_ax, error_ax):
            ax.axvline(alignment_end, color='tab:red', ls='--', lw=0.8)
            ax.grid(alpha=0.25)
            ax.set_xlim(start_s, end_s)
        trace_ax.set_title(label)
        trace_ax.set_ylabel(trace_unit)
        if column in ('lon_rad', 'lat_rad', 'alt_m'):
            shown = np.r_[truth[column][selected], computed[np.isfinite(computed)]] * trace_scale
            lower, upper = float(shown.min()), float(shown.max())
            minimum_span = 1e-6 if column != 'alt_m' else 1e-3
            margin = max((upper - lower) * 0.05, minimum_span / 2)
            trace_ax.set_ylim(lower - margin, upper + margin)
            trace_ax.ticklabel_format(axis='y', style='plain', useOffset=False)
            # Scale each position error panel to its finite values in this time window.
            finite_error = error[np.isfinite(error)]
            if len(finite_error):
                lower, upper = float(finite_error.min()), float(finite_error.max())
                margin = max((upper - lower) * 0.05, 0.001)
                error_ax.set_ylim(lower - margin, upper + margin)
        error_ax.set_ylabel('error (' + error_unit + ')')
        error_ax.set_xlabel('global time (s)')
        if label == 'pitch':
            trace_ax.legend(fontsize=8)
    display(fig)
    plt.close(fig)

compare(float(time[0]), float(time[-1]), stride=20)
"""),
        cell("""# Full-rate view around the actual alignment response and command switch.
compare(alignment_end - 1.0, switch_time + 1.0)
"""),
        cell("""# Error overview only after integrated navigation begins.
selected = time >= switch_time
fig, axes = plt.subplots(3, 3, figsize=(18, 10), sharex=True,
                         layout='constrained')
for ax, spec in zip(axes.flat, fields):
    label, column, _, error_unit, _, error_scale, _ = spec
    error = (nav[column][selected] - truth[column][selected]) * error_scale
    ax.plot(time[selected], error, color='tab:purple', lw=0.7)
    ax.set_title(label + ' error')
    ax.set_ylabel(error_unit)
    ax.grid(alpha=0.25)
    ax.set_xlim(switch_time, float(time[-1]))
for ax in axes[-1]:
    ax.set_xlabel('global time (s)')
display(fig)
plt.close(fig)
"""),
    ]
    notebook = {"cells": cells, "metadata": {"kernelspec": {
        "display_name": "Python 3", "language": "python", "name": "python3"}},
        "nbformat": 4, "nbformat_minor": 5}
    path = run_dir / "outputs" / "inspect_navigation.ipynb"
    path.write_text(json.dumps(notebook, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    return path
