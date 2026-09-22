"""Save and inspect complete, error-free study trajectories."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import numpy as np

from .study_model import complete_truth

HEADERS = {
    "truth_imu.tsv": "dtheta_x\tdtheta_y\tdtheta_z\tdv_x\tdv_y\tdv_z\ttime_s",
    "truth_avp.tsv": "pitch_rad\troll_rad\tyaw_rad\tve\tvn\tvu\tlat_rad\tlon_rad\talt_m\ttime_s",
    "truth_gnss.tsv": "lat_rad\tlon_rad\talt_m\tve\tvn\tvu\ttime_s",
    "truth_master.tsv": "pitch_rad\troll_rad\tyaw_rad\tve\tvn\tvu\tlat_rad\tlon_rad\talt_m\ttime_s",
}


def _notebook(directory: Path) -> None:
    def cell(source: str, kind: str = "code") -> dict[str, Any]:
        result: dict[str, Any] = {"cell_type": kind, "metadata": {},
                                  "source": source.splitlines(keepends=True)}
        if kind == "code":
            result.update(execution_count=None, outputs=[])
        return result

    cells = [
        cell("# Complete truth trajectory\n\nAVP angles and positions are radians; velocity is ENU m/s. "
             "IMU files store per-sample increments (rad, m/s); plots convert them to "
             "angular rate (°/s) and acceleration (m/s²).\n", "markdown"),
        cell("from pathlib import Path\nimport json\nimport numpy as np\n"
             "import matplotlib.pyplot as plt\n"
             f"folder = Path({str(directory.resolve())!r})\n"
             "metadata = json.loads((folder / 'metadata.json').read_text())\n"
             "tables = {name: np.genfromtxt(folder / name, delimiter='\\t', names=True) "
             "for name in ('truth_avp.tsv', 'truth_imu.tsv', 'truth_gnss.tsv', "
             "'truth_master.tsv')}\n"
             "boundary = metadata['alignment_end_s']\n"
             "imu_hz = float(metadata['imu_hz'])\n"
             "def plot_series(name, data, field):\n"
             "    values = np.asarray(data[field], dtype=float)\n"
             "    if name == 'truth_imu.tsv' and field.startswith('dtheta_'):\n"
             "        return np.degrees(values * imu_hz), field.replace('dtheta_', 'omg_') + ' (°/s)'\n"
             "    if name == 'truth_imu.tsv' and field.startswith('dv_'):\n"
             "        return values * imu_hz, field.replace('dv_', 'acc_') + ' (m/s²)'\n"
             "    return values, field\n"
             "print(json.dumps(metadata, ensure_ascii=False, indent=2))\n"),
        cell("for name, data in tables.items():\n"
             "    print(f'\\n{name}: {len(data):,} rows')\n"
             "    for field in data.dtype.names:\n"
             "        values = np.asarray(data[field], dtype=float)\n"
             "        print(f'  {field:14s} [{values.min():.9g}, {values.max():.9g}]')\n"
             "    for index in (0, metadata['alignment_samples'] - 1, "
             "metadata['alignment_samples'], len(data) - 1):\n"
             "        print('  key row', index, {field: float(data[field][index]) "
             "for field in data.dtype.names})\n"),
        cell("for name, data in tables.items():\n"
             "    fields = [field for field in data.dtype.names if field != 'time_s']\n"
             "    fig, axes = plt.subplots(len(fields), 1, figsize=(13, 2.0*len(fields)), "
             "sharex=True, constrained_layout=True)\n"
             "    for ax, field in zip(np.atleast_1d(axes), fields):\n"
             "        values, label = plot_series(name, data, field)\n"
             "        ax.plot(data['time_s'], values, lw=0.65)\n"
             "        ax.axvline(boundary, color='red', lw=0.8)\n"
             "        ax.set_ylabel(label); ax.grid(alpha=0.25)\n"
             "    np.atleast_1d(axes)[-1].set_xlabel('global time (s)')\n"
             "    fig.suptitle(name); plt.show(); plt.close(fig)\n"),
        cell("for name, data in tables.items():\n"
             "    near = (data['time_s'] >= boundary - 0.1) & "
             "(data['time_s'] <= boundary + 0.1)\n"
             "    fields = [field for field in data.dtype.names if field != 'time_s']\n"
             "    fig, axes = plt.subplots(len(fields), 1, figsize=(12, 1.8*len(fields)), "
             "sharex=True, constrained_layout=True)\n"
             "    for ax, field in zip(np.atleast_1d(axes), fields):\n"
             "        values, label = plot_series(name, data, field)\n"
             "        ax.plot(data['time_s'][near], values[near], '.-')\n"
             "        ax.axvline(boundary, color='red', lw=0.8)\n"
             "        ax.set_ylabel(label); ax.grid(alpha=0.25)\n"
             "    np.atleast_1d(axes)[-1].set_xlabel('global time (s)')\n"
             "    fig.suptitle(name + ' boundary zoom'); plt.show(); plt.close(fig)\n"),
    ]
    notebook = {"cells": cells, "metadata": {"kernelspec": {
        "display_name": "Python 3", "language": "python", "name": "python3"}},
        "nbformat": 4, "nbformat_minor": 5}
    (directory / "inspect_truth.ipynb").write_text(
        json.dumps(notebook, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")


def save_complete_truth(directory: Path, cfg: dict[str, Any], maneuver: str,
                        imu: np.ndarray, truth: np.ndarray, alignment_samples: int) -> None:
    directory.mkdir(parents=True, exist_ok=True)
    values = {
        "truth_imu.tsv": imu,
        "truth_avp.tsv": truth,
        "truth_gnss.tsv": np.c_[truth[:, 6:9], truth[:, 3:6], truth[:, 9]],
        "truth_master.tsv": truth,
    }
    for name, data in values.items():
        np.savetxt(directory / name, data, delimiter="\t", fmt="%.15g",
                   header=HEADERS[name], comments="")
    metadata = {
        "alignment_method": "transfer", "maneuver": maneuver,
        "alignment_end_s": float(truth[alignment_samples - 1, 9]),
        "navigation_end_s": float(truth[-1, 9]),
        "alignment_samples": alignment_samples,
        "navigation_samples": len(truth) - alignment_samples,
        "imu_hz": int(cfg["sampling"]["imu_hz"]),
        "config_source": cfg.get("_source", "unknown"),
        "columns": {name: header.split("\t") for name, header in HEADERS.items()},
    }
    (directory / "metadata.json").write_text(
        json.dumps(metadata, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    _notebook(directory)


def generate_study_truths(cfg: dict[str, Any], root: Path
                          ) -> dict[str, tuple[np.ndarray, np.ndarray, int]]:
    result = {}
    for maneuver in cfg["transfer_alignment"]["maneuvers"]:
        imu, truth, boundary = complete_truth(cfg, maneuver)
        save_complete_truth(root / "truth" / maneuver, cfg, maneuver, imu, truth, boundary)
        result[maneuver] = (imu, truth, boundary)
    return result
