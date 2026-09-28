"""Views of saved trajectory truth; NPZ remains the full precision artifact."""

from __future__ import annotations

import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from .trajectory import E2, EARTH_G0, RE


def enu_displacement(position: np.ndarray) -> np.ndarray:
    """Match PSINS pos2dxyz: use each destination sample's radii, then accumulate."""
    latitude = position[:, 0]
    height = position[:, 2]
    sin_latitude = np.sin(latitude)
    square = 1 - E2 * sin_latitude**2
    root = np.sqrt(square)
    meridian = RE * (1 - E2) / (square * root) + height
    prime_vertical = RE / root + height
    delta = np.diff(position, axis=0, prepend=position[:1])
    increments = np.column_stack((delta[:, 1] * np.cos(latitude) * prime_vertical,
                                  delta[:, 0] * meridian, delta[:, 2]))
    return np.cumsum(increments, axis=0)


def _stage_boundaries(path: Path) -> list[tuple[float, int]]:
    with path.open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    boundaries = []
    last_sample = 0
    for index, row in enumerate(rows):
        if row["last_sample"]:
            last_sample = int(row["last_sample"])
        if index + 1 < len(rows) and row["stage_id"] != rows[index + 1]["stage_id"]:
            boundaries.append((float(row["end_s"]), last_sample))
    return boundaries


def imu_rates(imu: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Convert each saved RFU increment using its own t=0 based sample interval."""
    intervals = np.diff(np.r_[0.0, imu[:, 6]])
    if np.any(intervals <= 0):
        raise ValueError("IMU sample times must increase from t=0")
    return (np.rad2deg(imu[:, :3] / intervals[:, None]),
            imu[:, 3:6] / intervals[:, None] / EARTH_G0)


def _decorate_time_axes(axes: list[plt.Axes], start: float, end: float,
                        boundaries: list[tuple[float, int]]) -> None:
    for axis in axes:
        for time, _ in boundaries:
            axis.axvline(time, color="0.35", linestyle="--", linewidth=0.8)
        axis.set_xlim(start, end)
        axis.set_xlabel("Time (s)")
        axis.grid(alpha=0.25)


def render_truth_plot(truth_path: Path, segments_path: Path, kind: str,
                      output_path: Path) -> None:
    """Render one PNG using only the saved truth and segment table."""
    with np.load(truth_path) as saved:
        avp = saved["avp"]
        imu = saved["imu"]
    boundaries = _stage_boundaries(segments_path)
    if kind == "avp_overview":
        time = avp[:, 9]
        displacement = enu_displacement(avp[:, 6:9])
        figure = plt.figure(figsize=(15, 10), layout="constrained")
        grid = figure.add_gridspec(3, 2)
        pitch_roll = figure.add_subplot(grid[0, 0])
        yaw = figure.add_subplot(grid[0, 1])
        velocity = figure.add_subplot(grid[1, 0])
        position = figure.add_subplot(grid[2, 0])
        track = figure.add_subplot(grid[1:, 1])
        pitch_roll.plot(time, np.rad2deg(avp[:, :2]), label=["Pitch", "Roll"])
        pitch_roll.set_ylabel("Pitch / roll (deg)")
        pitch_roll.legend()
        yaw.plot(time, np.rad2deg(avp[:, 2]), label="Yaw")
        yaw.set_ylabel("Yaw (deg)")
        velocity.plot(time, np.column_stack((avp[:, 3:6],
                                             np.hypot(avp[:, 3], avp[:, 4]))),
                      label=["East", "North", "Up", "Horizontal"])
        velocity.set_ylabel("Velocity (m/s)")
        velocity.legend()
        position.plot(time, displacement, label=["East", "North", "Up"])
        position.set_ylabel("Displacement from start (m)")
        position.legend()
        _decorate_time_axes([pitch_roll, yaw, velocity, position], time[0], time[-1],
                            boundaries)
        track.plot(displacement[:, 0], displacement[:, 1], color="C0")
        track.plot(0, 0, "ro", markersize=4, label="Start")
        for _, index in boundaries:
            track.plot(displacement[index, 0], displacement[index, 1], "ko", markersize=4)
        track.set_xlabel("East displacement (m)")
        track.set_ylabel("North displacement (m)")
        track.set_title("East–North track (dots: stage boundaries)")
        track.grid(alpha=0.25)
        track.set_aspect("equal", adjustable="datalim")
        figure.suptitle("Trajectory truth: AVP")
    elif kind == "imu_overview":
        time = imu[:, 6]
        gyro, force = imu_rates(imu)
        figure, axes = plt.subplots(3, 2, figsize=(15, 10), layout="constrained")
        for component, axis_name in enumerate("RFU"):
            axes[component, 0].plot(time, gyro[:, component])
            axes[component, 0].set_ylabel(f"Angular rate {axis_name} (deg/s)")
            axes[component, 1].plot(time, force[:, component])
            axes[component, 1].set_ylabel(f"Specific force {axis_name} (g₀)")
        _decorate_time_axes(list(axes.flat), 0.0, time[-1], boundaries)
        figure.suptitle("Trajectory truth: IMU rates converted from per-sample increments")
    else:
        raise ValueError(f"unknown truth plot: {kind}")
    try:
        output_path.parent.mkdir(parents=True, exist_ok=True)
        figure.savefig(output_path, dpi=130, format="png")
    finally:
        plt.close(figure)


def render_truth_browser(trajectory_id: str, truth_path: Path, segments_path: Path,
                         output_path: Path) -> None:
    """Write an offline interactive view from the saved full precision truth."""
    from .observation_plots import render_observation_browser

    with np.load(truth_path) as saved:
        imu = saved["imu"]
        avp = saved["avp"]
    gyro, accel = imu_rates(imu)
    displacement = enu_displacement(avp[:, 6:9])
    labels = {
        **{f"imu_gyro_{axis}": f"IMU angular rate {axis.upper()} (deg/s)"
           for axis in "rfu"},
        **{f"imu_accel_{axis}": f"IMU specific force {axis.upper()} (g₀)"
           for axis in "rfu"},
        **{f"avp_attitude_{axis}": f"Truth {axis} (deg)"
           for axis in ("pitch", "roll", "yaw")},
        **{f"avp_velocity_{axis}": f"Truth {axis} velocity (m/s)"
           for axis in ("east", "north", "up")},
        **{f"avp_position_{axis}": f"Truth {axis} displacement from start (m)"
           for axis in ("east", "north", "up")},
        "track_east_north": "East–North trajectory (m)",
    }
    values = {}
    for group, samples in (("gyro", gyro), ("accel", accel)):
        for index, axis in enumerate("rfu"):
            values[f"imu_{group}_{axis}"] = (imu[:, 6], samples[:, index])
    for index, axis in enumerate(("pitch", "roll", "yaw")):
        values[f"avp_attitude_{axis}"] = (avp[:, 9], np.rad2deg(avp[:, index]))
    for index, axis in enumerate(("east", "north", "up")):
        values[f"avp_velocity_{axis}"] = (avp[:, 9], avp[:, index + 3])
        values[f"avp_position_{axis}"] = (avp[:, 9], displacement[:, index])
    values["track_east_north"] = (displacement[:, 0], displacement[:, 1])
    groups = (
        ("IMU", tuple((f"Angular rate {axis.upper()}", f"imu_gyro_{axis}") for axis in "rfu") +
         tuple((f"Specific force {axis.upper()}", f"imu_accel_{axis}") for axis in "rfu")),
        ("Truth AVP", tuple((f"Attitude {axis.title()}", f"avp_attitude_{axis}")
                          for axis in ("pitch", "roll", "yaw")) +
         tuple((f"Velocity {axis.title()}", f"avp_velocity_{axis}")
               for axis in ("east", "north", "up")) +
         tuple((f"Position {axis.title()}", f"avp_position_{axis}")
               for axis in ("east", "north", "up"))),
        ("Trajectory", (("East–North", "track_east_north"),)),
    )
    markers = [0] + [index for _, index in _stage_boundaries(segments_path)]
    render_observation_browser(trajectory_id, [("truth", values)], segments_path,
                               float(avp[-1, 9]), output_path, labels=labels,
                               groups=groups, truth_track_time=avp[:, 9],
                               track_markers=markers)
