from __future__ import annotations

import csv
import json
from pathlib import Path
from typing import Any

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from .trajectory import RE

R2D = 180.0 / np.pi

# The driver writes a few ``waiting_master`` samples before it has received the
# data needed to initialise the navigation state.  They are useful diagnostic
# evidence, but an AVP error against truth is not meaningful at that point.
_INITIALIZED_ERROR_PHASES = ("alignment", "alignment_end", "integrated", "sins")


def navigation_errors(navigation_path: Path, truth_path: Path, output_path: Path) -> np.ndarray:
    nav = np.genfromtxt(navigation_path, delimiter="\t", names=True, encoding="utf-8")
    truth = np.genfromtxt(truth_path, delimiter="\t", names=True)
    nav, truth = np.atleast_1d(nav), np.atleast_1d(truth)
    if len(nav) != len(truth) or not len(nav):
        raise ValueError("navigation and truth must have equal, nonzero sample counts")
    nav_time = np.asarray(nav["time_s"], dtype=float)
    truth_time = np.asarray(truth["time_s"], dtype=float)
    if not np.all(np.isfinite(nav_time)) or not np.all(np.isfinite(truth_time)):
        raise ValueError("navigation and truth timestamps must be finite")
    if np.any(np.diff(nav_time) <= 0) or np.any(np.diff(truth_time) <= 0):
        raise ValueError("navigation and truth timestamps must be strictly increasing")
    if not np.allclose(nav_time, truth_time, rtol=0, atol=1e-8):
        raise ValueError("navigation and truth timestamps do not match sample by sample")
    for table, columns, label in (
        (nav, ("pitch_rad", "roll_rad", "yaw_rad", "ve", "vn", "vu", "lat_rad",
               "lon_rad", "alt_m"), "navigation"),
        (truth, ("pitch_rad", "roll_rad", "yaw_rad", "ve", "vn", "vu", "lat_rad",
                 "lon_rad", "alt_m"), "truth"),
    ):
        if not all(np.all(np.isfinite(table[name])) for name in columns):
            raise ValueError(f"{label} contains non-finite AVP values")
    attitude = np.column_stack([nav[name] for name in ("pitch_rad", "roll_rad", "yaw_rad")])
    truth_attitude = np.column_stack([truth[name] for name in ("pitch_rad", "roll_rad", "yaw_rad")])
    attitude_error = (attitude - truth_attitude + np.pi) % (2 * np.pi) - np.pi
    attitude_error *= R2D * 60.0
    velocity_error = np.column_stack([nav[name] - truth[name] for name in ("ve", "vn", "vu")])
    position_error = np.column_stack([
        (nav["lon_rad"] - truth["lon_rad"]) * RE * np.cos(truth["lat_rad"]),
        (nav["lat_rad"] - truth["lat_rad"]) * RE,
        nav["alt_m"] - truth["alt_m"],
    ])
    result = np.c_[nav["time_s"], attitude_error, velocity_error, position_error]
    np.savetxt(output_path, result, delimiter="\t", fmt="%.12g",
               header="time_s\tatt_pitch_arcmin\tatt_roll_arcmin\tatt_yaw_arcmin\t"
                      "vel_e_mps\tvel_n_mps\tvel_u_mps\tpos_e_m\tpos_n_m\tpos_u_m",
               comments="")
    return result


def initialized_error_history(run_dir: Path, errors: np.ndarray) -> np.ndarray:
    """Return error samples produced after the navigation state is initialised.

    ``errors.tsv`` intentionally retains every driver output row.  This helper
    is solely for figures, and validates the phase record before removing the
    pre-initialisation rows.
    """
    navigation = np.atleast_1d(np.genfromtxt(
        run_dir / "outputs" / "navigation.tsv", delimiter="\t", names=True,
        dtype=None, encoding="utf-8",
    ))
    errors = np.atleast_1d(errors)
    if len(navigation) != len(errors) or not len(errors):
        raise ValueError("navigation phases and error history must have equal, nonzero sample counts")
    error_time = (np.asarray(errors["time_s"], dtype=float) if errors.dtype.names
                  else np.asarray(errors[:, 0], dtype=float))
    if not np.allclose(np.asarray(navigation["time_s"], dtype=float), error_time,
                       rtol=0, atol=1e-8):
        raise ValueError("navigation phases and error history timestamps do not match")
    valid = np.isin(navigation["phase"], _INITIALIZED_ERROR_PHASES)
    if not np.any(valid):
        raise ValueError("navigation output contains no initialized error samples")
    return errors[valid]


def checkpoint_records(errors: list[np.ndarray], checkpoints: list[float]) -> list[dict[str, Any]]:
    names = ["att_pitch_arcmin", "att_roll_arcmin", "att_yaw_arcmin", "vel_e_mps",
             "vel_n_mps", "vel_u_mps", "pos_e_m", "pos_n_m", "pos_u_m"]
    records: list[dict[str, Any]] = []
    if not errors:
        raise ValueError("checkpoint statistics require at least one trial")
    for checkpoint in checkpoints:
        rows = []
        for trial in errors:
            if len(trial) == 0 or not np.all(np.isfinite(trial)):
                raise ValueError("checkpoint statistics require finite, nonempty trials")
            if not trial[0, 0] <= checkpoint <= trial[-1, 0]:
                raise ValueError(f"checkpoint {checkpoint:g} s is outside a trial")
            spacing = np.diff(trial[:, 0])
            if np.any(spacing <= 0):
                raise ValueError("trial timestamps must be strictly increasing")
            index = int(np.argmin(np.abs(trial[:, 0] - checkpoint)))
            if abs(trial[index, 0] - checkpoint) > (np.min(spacing) / 2 + 1e-8):
                raise ValueError(f"checkpoint {checkpoint:g} s does not map to a sample")
            rows.append(trial[index, 1:])
        samples = np.asarray(rows)
        for component, values in zip(names, samples.T, strict=True):
            absolute = np.abs(values)
            records.append({
                "time_s": checkpoint,
                "component": component,
                "abs_mean": float(absolute.mean()),
                "abs_std": float(absolute.std()),
                "abs_median": float(np.median(absolute)),
                "abs_max": float(absolute.max()),
                "abs_p95": float(np.percentile(absolute, 95)),
                "abs_p99": float(np.percentile(absolute, 99)),
            })
    return records


def write_summary(directory: Path, records: list[dict[str, Any]]) -> None:
    directory.mkdir(parents=True, exist_ok=True)
    (directory / "summary.json").write_text(
        json.dumps(records, ensure_ascii=False, indent=2), encoding="utf-8")
    with (directory / "summary.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(records[0]))
        writer.writeheader()
        writer.writerows(records)


def plot_nine_panel(trials: list[np.ndarray], output: Path, title: str) -> None:
    labels = [["Pitch", "Roll", "Yaw"], ["East", "North", "Up"], ["East", "North", "Up"]]
    units = ["arcmin", "m/s", "m"]
    figure, axes = plt.subplots(3, 3, figsize=(15, 11), sharex=True, constrained_layout=True)
    for row in range(3):
        for column in range(3):
            axis = axes[row, column]
            data_column = 1 + row * 3 + column
            for trial in trials:
                axis.plot(trial[:, 0], trial[:, data_column], linewidth=0.45, alpha=0.65)
            axis.set(title=f"{labels[row][column]} error", ylabel=units[row])
            axis.grid(alpha=0.22)
            if row == 2:
                axis.set_xlabel("Time (s)")
    figure.suptitle(f"{title}\nPre-initialization samples omitted", fontsize=16)
    figure.savefig(output, dpi=240)
    plt.close(figure)


def plot_complete_run(run_dir: Path, title: str) -> None:
    inputs = run_dir / "inputs"
    truth = np.genfromtxt(inputs / "truth_avp.tsv", delimiter="\t", names=True)
    imu = np.genfromtxt(inputs / "input_imu.tsv", delimiter="\t", names=True)
    gnss = np.genfromtxt(inputs / "input_gnss.tsv", delimiter="\t", names=True)
    errors = np.genfromtxt(run_dir / "errors.tsv", delimiter="\t", names=True)
    errors = initialized_error_history(run_dir, errors)
    figure, axes = plt.subplots(5, 3, figsize=(15, 17), constrained_layout=True)
    groups = [
        (truth["time_s"], [truth[name] * R2D for name in ("pitch_rad", "roll_rad", "yaw_rad")],
         ["Pitch", "Roll", "Yaw"], "Truth attitude (deg)"),
        (truth["time_s"], [truth[name] for name in ("ve", "vn", "vu")],
         ["East", "North", "Up"], "Truth velocity (m/s)"),
        (imu["time_s"], [imu[name] for name in ("dtheta_x", "dtheta_y", "dtheta_z")],
         ["X", "Y", "Z"], "IMU angle increments (rad)"),
        (gnss["time_s"], [gnss[name] for name in ("h_dop", "satellites", "data_flag")],
         ["H-DOP", "Satellites", "Data flag"], "GNSS health"),
        (errors["time_s"], [errors[name] for name in ("att_pitch_arcmin", "vel_n_mps", "pos_n_m")],
         ["Pitch arcmin", "North m/s", "North m"], "Representative output errors"),
    ]
    for row, (time_s, series, names, heading) in enumerate(groups):
        for column, (values, name) in enumerate(zip(series, names, strict=True)):
            axes[row, column].plot(time_s, values, linewidth=0.7)
            axes[row, column].set(title=f"{heading}: {name}", xlabel="Time (s)")
            axes[row, column].grid(alpha=0.22)
    figure.suptitle(f"{title}\nRepresentative errors omit pre-initialization samples", fontsize=16)
    figure.savefig(run_dir / "all_inputs_outputs_errors.png", dpi=220)
    plt.close(figure)


def copy_report_asset(source: Path, assets: Path, name: str) -> Path:
    assets.mkdir(parents=True, exist_ok=True)
    destination = assets / name
    destination.write_bytes(source.read_bytes())
    return destination
