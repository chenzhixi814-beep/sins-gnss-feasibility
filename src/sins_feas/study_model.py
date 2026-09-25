from __future__ import annotations

import os
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

from .trajectory import D2R, G0, RE, _matrix_to_rotvec, _rotvec_to_matrix, attitude_matrix, earth


@dataclass(frozen=True)
class GeneratedInputs:
    truth_imu: np.ndarray
    truth_avp: np.ndarray
    truth_gnss: np.ndarray
    truth_master: np.ndarray
    input_imu: np.ndarray
    input_gnss: np.ndarray
    input_master: np.ndarray
    metadata: dict[str, Any]


def _truth_to_imu(truth: np.ndarray, hz: int) -> np.ndarray:
    """Inverse mechanization for an AVP history using the project's ENU/312 convention."""
    dt = 1.0 / hz
    result = np.zeros((len(truth), 7))
    previous_cnb = attitude_matrix(truth[0, :3]).T
    previous_wm = np.zeros(3)
    for index, row in enumerate(truth):
        current_cnb = attitude_matrix(row[:3]).T
        previous = truth[max(index - 1, 0)]
        vn_mid = (previous[3:6] + row[3:6]) / 2.0
        pos_mid = (previous[6:9] + row[6:9]) / 2.0
        eth = earth(pos_mid, vn_mid)
        phim = _matrix_to_rotvec(previous_cnb @ current_cnb.T)
        phim += (previous_cnb + current_cnb.T) @ (eth["wnin"] * dt / 2.0)
        wm = np.linalg.solve(np.eye(3) + _skew(previous_wm / 12.0), phim)
        acceleration = (row[3:6] - previous[3:6]) / dt
        dvbm = previous_cnb @ (
            _rotvec_to_matrix(eth["wnin"] * dt / 2.0) @ ((acceleration - eth["gcc"]) * dt)
        )
        vm = np.linalg.solve(np.eye(3) + _skew(wm / 2.0), dvbm)
        result[index] = np.r_[wm, vm, row[9]]
        previous_cnb, previous_wm = current_cnb, wm
    return result


def _skew(vector: np.ndarray) -> np.ndarray:
    return np.array(
        [[0.0, -vector[2], vector[1]], [vector[2], 0.0, -vector[0]], [-vector[1], vector[0], 0.0]]
    )


def transfer_truth(cfg: dict[str, Any], maneuver: str) -> tuple[np.ndarray, np.ndarray]:
    truth = alignment_avp(cfg, maneuver)
    return _truth_to_imu(truth, int(cfg["sampling"]["imu_hz"])), truth


def alignment_avp(cfg: dict[str, Any], maneuver: str) -> np.ndarray:
    """Generate one transfer-alignment AVP stage; other methods can be added here."""
    allowed = {"uniform", "wing_rock", "accel_decel", "accel_decel_wing_rock"}
    if maneuver not in allowed:
        raise ValueError(f"unsupported transfer-alignment maneuver: {maneuver}")
    hz = int(cfg["sampling"]["imu_hz"])
    ta = cfg["transfer_alignment"]
    count = round(float(ta["duration_s"]) * hz)
    time_s = np.arange(1, count + 1, dtype=float) / hz
    speed = np.full(count, float(ta["speed_mps"]))
    roll = np.zeros(count)
    accel = ta["accel_decel"]
    start, duration = float(accel["start_s"]), float(accel["duration_s"])
    acceleration = float(accel["acceleration_mps2"])
    if "accel_decel" in maneuver:
        speed += np.where(
            (time_s >= start) & (time_s < start + duration), -acceleration * (time_s - start), 0.0
        )
        speed += np.where(time_s >= start + duration, -acceleration * duration, 0.0)
        speed += np.where(
            (time_s >= start + duration) & (time_s < start + 2 * duration),
            acceleration * (time_s - start - duration),
            0.0,
        )
        speed += np.where(time_s >= start + 2 * duration, acceleration * duration, 0.0)
    if "wing_rock" in maneuver:
        wing = ta["wing_rock"]
        rock_start = 20.0 if maneuver == "wing_rock" else 40.0
        rock_end = rock_start + 3.0 / float(wing["frequency_hz"])
        active = (time_s >= rock_start) & (time_s <= rock_end)
        phase = 2.0 * np.pi * float(wing["frequency_hz"]) * (time_s[active] - rock_start)
        roll[active] = float(wing["amplitude_deg"]) * D2R * np.sin(phase)
    site = cfg["site"]
    lat0, lon0 = float(site["latitude_deg"]) * D2R, float(site["longitude_deg"]) * D2R
    altitude = float(site["altitude_m"])
    north = np.cumsum(speed) / hz
    lat = lat0 + north / RE
    truth = np.column_stack(
        [
            np.zeros(count),
            roll,
            np.zeros(count),
            np.zeros(count),
            speed,
            np.zeros(count),
            lat,
            np.full(count, lon0),
            np.full(count, altitude),
            time_s,
        ]
    )
    return truth


def navigation_avp(cfg: dict[str, Any], alignment_end: np.ndarray) -> np.ndarray:
    """Continue the shared relative navigation profile from an alignment endpoint."""
    hz = int(cfg["sampling"]["imu_hz"])
    nodes = cfg["ballistic"]["nodes"]
    duration = float(cfg["ballistic"]["duration_s"])
    local_time = np.arange(1, round(duration * hz) + 1, dtype=float) / hz
    node_t = np.array([float(node["time_s"]) for node in nodes])
    speed = np.interp(local_time, node_t, [float(node["speed_mps"]) for node in nodes])
    node_altitude = np.array([float(node["altitude_m"]) for node in nodes])
    changing = np.flatnonzero(np.diff(node_altitude))
    if len(changing) != 1:
        raise ValueError("ballistic profile must contain one continuous climb interval")
    climb_index = int(changing[0])
    start, end = node_t[climb_index : climb_index + 2]
    delta_height = node_altitude[climb_index + 1] - node_altitude[climb_index]
    phase = np.clip((local_time - start) / (end - start), 0.0, 1.0)
    altitude = alignment_end[8] + delta_height * (1.0 - np.cos(np.pi * phase)) / 2.0
    vertical = np.zeros_like(local_time)
    climbing = (local_time > start) & (local_time < end)
    vertical[climbing] = (
        delta_height * np.pi / (2.0 * (end - start)) * np.sin(np.pi * phase[climbing])
    )
    north = np.sqrt(np.maximum(speed**2 - vertical**2, 0.0))
    pitch = np.arctan2(vertical, north)
    latitude = alignment_end[6] + np.cumsum(north) / (hz * RE)
    return np.column_stack(
        [
            pitch,
            np.zeros_like(local_time),
            np.zeros_like(local_time),
            np.zeros_like(local_time),
            north,
            vertical,
            latitude,
            np.full_like(local_time, alignment_end[7]),
            altitude,
            alignment_end[9] + local_time,
        ]
    )


def complete_truth(cfg: dict[str, Any], maneuver: str) -> tuple[np.ndarray, np.ndarray, int]:
    """Join AVP stages first, then invert the whole history to ideal IMU once."""
    alignment = alignment_avp(cfg, maneuver)
    navigation = navigation_avp(cfg, alignment[-1])
    truth = np.vstack((alignment, navigation))
    return _truth_to_imu(truth, int(cfg["sampling"]["imu_hz"])), truth, len(alignment)


def fixed_continuous_truth(
    *,
    hz: int,
    alignment_mode: str,
    alignment_duration_s: float,
    latitude_deg: float,
    longitude_deg: float,
    altitude_m: float,
    initial_velocity_enu_mps: list[float] | tuple[float, float, float],
    tail_padding_samples: int = 0,
) -> tuple[np.ndarray, np.ndarray, dict[str, Any]]:
    """Generate the deterministic alignment + five-stage 300 s navigation truth.

    This task-specific generator constructs the complete AVP history first and performs one
    inverse mechanization pass, so the alignment/navigation boundary cannot reset state.  The
    transfer profile contains the prescribed 1 g acceleration pair and ten-cycle wing rock;
    every other alignment is stationary. Navigation applies its relative 10 g profile from
    the alignment endpoint and uses half-cosine altitude transitions.
    """
    if alignment_mode not in {
        "all_external",
        "yaw_external",
        "coarse",
        "coarse_fine",
        "external_fine",
        "transfer",
    }:
        raise ValueError(f"unsupported alignment mode: {alignment_mode}")
    if hz <= 0 or alignment_duration_s <= 0:
        raise ValueError("hz and alignment duration must be positive")
    initial_velocity = np.asarray(initial_velocity_enu_mps, dtype=float)
    if initial_velocity.shape != (3,) or not np.all(np.isfinite(initial_velocity)):
        raise ValueError("initial_velocity_enu_mps must be a finite ENU three-vector")
    dt = 1.0 / hz
    alignment_count = round(alignment_duration_s * hz)
    if tail_padding_samples < 0:
        raise ValueError("tail_padding_samples must be non-negative")
    navigation_count = 300 * hz + tail_padding_samples
    total = alignment_count + navigation_count
    time_s = np.arange(1, total + 1, dtype=float) * dt
    local = time_s - alignment_duration_s
    north_speed = np.full(total, initial_velocity[1], dtype=float)
    roll = np.zeros(total)

    if alignment_mode == "transfer":
        ta = time_s[:alignment_count]
        g = G0
        north_speed[:alignment_count] += np.where((ta > 40) & (ta <= 50), g * (ta - 40), 0.0)
        north_speed[:alignment_count] += np.where(ta > 50, 10 * g, 0.0)
        north_speed[:alignment_count] -= np.where((ta > 50) & (ta <= 60), g * (ta - 50), 0.0)
        north_speed[:alignment_count] -= np.where(ta > 60, 10 * g, 0.0)
        active = (ta > 80) & (ta <= 100)
        roll[:alignment_count][active] = np.radians(10.0) * np.sin(
            2 * np.pi * 0.5 * (ta[active] - 80.0)
        )

    nav = local > 0
    tau = local[nav]
    nav_speed = np.full(len(tau), initial_velocity[1])
    a10 = 10.0 * G0
    nav_speed += np.where(tau <= 10, a10 * tau, 10 * a10)
    nav_speed -= np.where(tau > 290, a10 * (tau - 290), 0.0)
    north_speed[nav] = nav_speed

    height = np.full(total, altitude_m)
    vertical = np.zeros(total)
    climb_phase = np.clip((tau - 10.0) / 30.0, 0.0, 1.0)
    descent_phase = np.clip((tau - 260.0) / 30.0, 0.0, 1.0)
    nav_height = altitude_m + 5000.0 * (1.0 - np.cos(np.pi * climb_phase))
    nav_height -= 5000.0 * (1.0 - np.cos(np.pi * descent_phase))
    climbing = (tau > 10) & (tau < 40)
    descending = (tau > 260) & (tau < 290)
    nav_vertical = np.zeros(len(tau))
    nav_vertical[climbing] = 5000.0 * np.pi / 30.0 * np.sin(np.pi * climb_phase[climbing])
    nav_vertical[descending] = -5000.0 * np.pi / 30.0 * np.sin(np.pi * descent_phase[descending])
    height[nav], vertical[nav] = nav_height, nav_vertical
    horizontal_speed = np.sqrt(np.maximum(north_speed**2 - vertical**2, 0.0))
    east = np.full(total, initial_velocity[0])
    north = horizontal_speed
    pitch = np.arctan2(vertical, north)
    lat0, lon0 = latitude_deg * D2R, longitude_deg * D2R
    latitude = lat0 + np.cumsum(north) * dt / RE
    truth = np.column_stack(
        (
            pitch,
            roll,
            np.zeros(total),
            east,
            north,
            vertical,
            latitude,
            np.full(total, lon0),
            height,
            time_s,
        )
    )
    stages = {
        "alignment_end_s": alignment_duration_s,
        "alignment_motion_assumption": (
            "moving_transfer_alignment" if alignment_mode == "transfer" else "stationary_base"
        ),
        "initial_velocity_enu_mps": initial_velocity.tolist(),
        "alignment_boundary_velocity_enu_mps": truth[alignment_count - 1, 3:6].tolist(),
        "navigation_final_velocity_enu_mps": truth[-1, 3:6].tolist(),
        "transfer": [
            [0, 40, "uniform"],
            [40, 50, "+1g"],
            [50, 60, "-1g"],
            [60, 80, "uniform"],
            [80, 100, "wing_rock"],
            [100, 180, "uniform"],
        ]
        if alignment_mode == "transfer"
        else [[0, alignment_duration_s, "uniform"]],
        "navigation": [
            [0, 10, "+10g"],
            [10, 40, "climb"],
            [40, 260, "uniform"],
            [260, 290, "descent"],
            [290, 300, "-10g"],
        ],
    }
    return _truth_to_imu(truth, hz), truth, stages


def ballistic_truth(cfg: dict[str, Any]) -> tuple[np.ndarray, np.ndarray]:
    hz = int(cfg["sampling"]["imu_hz"])
    nodes = cfg["ballistic"]["nodes"]
    duration = float(cfg["ballistic"]["duration_s"])
    time_s = np.arange(1, round(duration * hz) + 1, dtype=float) / hz
    node_t = np.array([float(node["time_s"]) for node in nodes])
    speed = np.interp(time_s, node_t, [float(node["speed_mps"]) for node in nodes])
    node_altitude = np.array([float(node["altitude_m"]) for node in nodes])
    changing = np.flatnonzero(np.diff(node_altitude))
    if len(changing) != 1:
        raise ValueError("ballistic profile must contain one continuous climb interval")
    climb_index = int(changing[0])
    climb_start, climb_end = node_t[climb_index], node_t[climb_index + 1]
    altitude_start, altitude_end = node_altitude[climb_index], node_altitude[climb_index + 1]
    phase = np.clip((time_s - climb_start) / (climb_end - climb_start), 0.0, 1.0)
    altitude = (
        altitude_start + (altitude_end - altitude_start) * (1.0 - np.cos(np.pi * phase)) / 2.0
    )
    vertical = np.zeros_like(time_s)
    climbing = (time_s > climb_start) & (time_s < climb_end)
    vertical[climbing] = (
        (altitude_end - altitude_start)
        * np.pi
        / (2.0 * (climb_end - climb_start))
        * np.sin(np.pi * phase[climbing])
    )
    north = np.sqrt(np.maximum(speed**2 - vertical**2, 0.0))
    pitch = np.arctan2(vertical, north)
    site = cfg["site"]
    lat0, lon0 = float(site["latitude_deg"]) * D2R, float(site["longitude_deg"]) * D2R
    latitude = lat0 + np.cumsum(north) / (hz * RE)
    truth = np.column_stack(
        [
            pitch,
            np.zeros_like(time_s),
            np.zeros_like(time_s),
            np.zeros_like(time_s),
            north,
            vertical,
            latitude,
            np.full_like(time_s, lon0),
            altitude,
            time_s,
        ]
    )
    return _truth_to_imu(truth, hz), truth


def first_order_markov(
    count: int, sigma: float, tau: float, dt: float, normal: Callable[..., np.ndarray]
) -> np.ndarray:
    alpha = np.exp(-dt / tau)
    drive = sigma * np.sqrt(1.0 - alpha * alpha)
    values = np.zeros((count, 3))
    values[0] = normal(size=3) * sigma
    for index in range(1, count):
        values[index] = alpha * values[index - 1] + drive * normal(size=3)
    return values


def second_order_markov(
    count: int, sigma: float, tau: np.ndarray, dt: float, normal: Callable[..., np.ndarray]
) -> tuple[np.ndarray, np.ndarray]:
    """Critically damped second-order Markov flexure with stationary angle variance."""
    theta = np.zeros((count, 3))
    omega = np.zeros((count, 3))
    theta[0] = normal(size=3) * sigma
    omega[0] = normal(size=3) * sigma / tau
    spectral = np.sqrt(4.0 * sigma**2 / tau**3)
    for index in range(1, count):
        noise = normal(size=3) * spectral / np.sqrt(dt)
        omega[index] = (
            omega[index - 1]
            + (-2.0 * omega[index - 1] / tau - theta[index - 1] / tau**2 + noise) * dt
        )
        theta[index] = theta[index - 1] + omega[index] * dt
    return theta, omega


def _apply_health_events(gnss: np.ndarray, cfg: dict[str, Any]) -> None:
    for event in cfg["gnss_health"].get("events", []):
        active = (gnss[:, 6] >= float(event["start_s"])) & (gnss[:, 6] < float(event["end_s"]))
        kind = event["type"]
        if kind == "loss_of_lock":
            gnss[active, 11] = 0
        elif kind == "drop_pulse":
            gnss[active, 12] = 0
        elif kind == "drop_data":
            gnss[active, 13] = 0
        elif kind == "dop_exceeded":
            gnss[active, 7:10] = float(event.get("value", 9.0))
        else:
            raise ValueError(f"unsupported GNSS health event: {kind}")


def gnss_is_valid(
    row: np.ndarray, dop_threshold: float = 6.0, satellite_threshold: int = 4, clock_ok: bool = True
) -> bool:
    return bool(
        np.all(row[7:10] < dop_threshold)
        and row[10] >= satellite_threshold
        and np.all(row[11:14] != 0)
        and clock_ok
    )


def generate_inputs(
    ideal_imu: np.ndarray,
    truth: np.ndarray,
    cfg: dict[str, Any],
    seed: int,
    mode: str,
    *,
    use_inertial: bool = True,
    random_delay: bool = False,
    fixed_delay: bool = False,
    flexure: bool = False,
    gnss_errors: bool = False,
) -> GeneratedInputs:
    """Create truth and actual streams. Fixed/zero modes never instantiate an RNG."""
    hz = int(cfg["sampling"]["imu_hz"])
    dt, count = 1.0 / hz, len(truth)
    errors = cfg["errors"]
    random = mode == "random"
    rng = np.random.default_rng(seed) if random else None

    def normal(*, size: Any) -> np.ndarray:
        if rng is None:
            raise RuntimeError("random generator used in deterministic mode")
        return rng.normal(size=size)

    input_imu = ideal_imu.copy()
    mounting = np.asarray(cfg["transfer_alignment"]["mounting_arcmin"], float) * D2R / 60.0
    mount_rotation = _rotvec_to_matrix(mounting)
    input_imu[:, :3] = input_imu[:, :3] @ mount_rotation
    input_imu[:, 3:6] = input_imu[:, 3:6] @ mount_rotation
    sampled: dict[str, Any] = {"mode": mode, "seed": seed, "mounting_arcmin": mounting / D2R * 60}

    if use_inertial:
        imu_cfg = errors["slave_imu"]
        gyro_sigma = np.radians(float(imu_cfg["gyro_bias_sigma_dph"])) / 3600.0
        accel_sigma = float(imu_cfg["accel_bias_sigma_ug"]) * G0 * 1e-6
        gyro_bias = normal(size=3) * gyro_sigma if random else np.full(3, gyro_sigma)
        accel_bias = normal(size=3) * accel_sigma if random else np.full(3, accel_sigma)
        input_imu[:, :3] += gyro_bias * dt
        input_imu[:, 3:6] += accel_bias * dt
        if random:
            arw = np.radians(float(imu_cfg["gyro_arw_deg_sqrt_h"])) / 60.0
            vrw = float(imu_cfg["accel_vrw_ug_sqrt_hz"]) * G0 * 1e-6
            input_imu[:, :3] += normal(size=(count, 3)) * arw * np.sqrt(dt)
            input_imu[:, 3:6] += normal(size=(count, 3)) * vrw * np.sqrt(dt)
        sampled.update(gyro_bias_rps=gyro_bias, accel_bias_mps2=accel_bias)

    if flexure and random:
        flex_cfg = errors["flexure"]
        theta, omega = second_order_markov(
            count,
            float(flex_cfg["sigma_arcmin"]) * D2R / 60.0,
            np.asarray(flex_cfg["tau_s"], float),
            dt,
            normal,
        )
        for index in range(count):
            rotation = _rotvec_to_matrix(theta[index])
            input_imu[index, :3] = rotation.T @ input_imu[index, :3] + omega[index] * dt
            input_imu[index, 3:6] = rotation.T @ input_imu[index, 3:6]
        sampled["flexure_rms_arcmin"] = np.sqrt(np.mean(theta**2, axis=0)) / D2R * 60.0

    truth_gnss = np.c_[truth[:, 6:9], truth[:, 3:6], truth[:, 9]]
    input_gnss = truth_gnss.copy()
    health = cfg["gnss_health"]["baseline"]
    health_columns = np.tile(
        [health["h_dop"], health["v_dop"], health["p_dop"], health["satellites"], 1, 1, 1],
        (count, 1),
    )
    input_gnss = np.c_[input_gnss, health_columns]
    if gnss_errors and random:
        gnss_cfg = errors["gnss"]
        meters = first_order_markov(
            count,
            float(gnss_cfg["position_sigma_m"]),
            float(gnss_cfg["position_correlation_s"]),
            dt,
            normal,
        )
        input_gnss[:, 0] += meters[:, 1] / RE
        input_gnss[:, 1] += meters[:, 0] / (RE * np.cos(truth[:, 6]))
        input_gnss[:, 2] += meters[:, 2]
        input_gnss[:, 3:6] += normal(size=(count, 3)) * float(gnss_cfg["velocity_sigma_mps"])
    _apply_health_events(input_gnss, cfg)

    truth_master = truth.copy()
    input_master = truth.copy()
    if use_inertial:
        master = errors["master"]
        attitude_sigma = (
            np.array(
                [
                    master["horizontal_attitude_sigma_deg"],
                    master["horizontal_attitude_sigma_deg"],
                    master["heading_sigma_deg"],
                ],
                float,
            )
            * D2R
        )
        velocity_sigma = float(master["velocity_sigma_mps"])
        attitude_error = normal(size=3) * attitude_sigma if random else attitude_sigma
        velocity_error = normal(size=3) * velocity_sigma if random else np.full(3, velocity_sigma)
        input_master[:, :3] += attitude_error
        input_master[:, 3:6] += velocity_error
        sampled.update(
            master_attitude_error_rad=attitude_error, master_velocity_error_mps=velocity_error
        )
    delay_ms = 0.0
    if random_delay:
        low, high = errors["master"]["random_delay_ms"]
        delay_ms = float(rng.uniform(low, high)) if rng is not None else 0.0
    elif fixed_delay:
        delay_ms = float(errors["master"]["fixed_delay_ms"])
    if delay_ms:
        delayed_time = np.clip(truth[:, 9] - delay_ms / 1000.0, truth[0, 9], truth[-1, 9])
        for column in range(9):
            input_master[:, column] = np.interp(delayed_time, truth[:, 9], input_master[:, column])
    sampled["master_delay_ms"] = delay_ms
    return GeneratedInputs(
        ideal_imu,
        truth,
        truth_gnss,
        truth_master,
        input_imu,
        input_gnss,
        input_master,
        _jsonable(sampled),
    )


def _jsonable(value: Any) -> Any:
    if isinstance(value, dict):
        return {key: _jsonable(item) for key, item in value.items()}
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    return value


def save_inputs(
    directory: Path, generated: GeneratedInputs, truth_directory: Path | None = None
) -> None:
    """Save actual inputs and optionally share one truth set across trial directories."""
    directory.mkdir(parents=True, exist_ok=True)
    if truth_directory is not None:
        truth_directory.mkdir(parents=True, exist_ok=True)
    formats = {
        "truth_imu.tsv": (
            generated.truth_imu,
            "dtheta_x\tdtheta_y\tdtheta_z\tdv_x\tdv_y\tdv_z\ttime_s",
        ),
        "truth_avp.tsv": (
            generated.truth_avp,
            "pitch_rad\troll_rad\tyaw_rad\tve\tvn\tvu\tlat_rad\tlon_rad\talt_m\ttime_s",
        ),
        "truth_gnss.tsv": (generated.truth_gnss, "lat_rad\tlon_rad\talt_m\tve\tvn\tvu\ttime_s"),
        "truth_master.tsv": (
            generated.truth_master,
            "pitch_rad\troll_rad\tyaw_rad\tve\tvn\tvu\tlat_rad\tlon_rad\talt_m\ttime_s",
        ),
        "input_imu.tsv": (
            generated.input_imu,
            "dtheta_x\tdtheta_y\tdtheta_z\tdv_x\tdv_y\tdv_z\ttime_s",
        ),
        "input_gnss.tsv": (
            generated.input_gnss,
            (
                "lat_rad\tlon_rad\talt_m\tve\tvn\tvu\ttime_s\th_dop\tv_dop\tp_dop\t"
                "satellites\tposition_flag\tpulse_flag\tdata_flag"
            ),
        ),
        "input_master.tsv": (
            generated.input_master,
            "pitch_rad\troll_rad\tyaw_rad\tve\tvn\tvu\tlat_rad\tlon_rad\talt_m\ttime_s",
        ),
    }
    for name, (values, header) in formats.items():
        if name.startswith("truth_") and truth_directory is not None:
            shared = truth_directory / name
            if not shared.exists():
                np.savetxt(shared, values, delimiter="\t", fmt="%.15g", header=header, comments="")
            (directory / name).symlink_to(os.path.relpath(shared, directory))
        else:
            np.savetxt(
                directory / name, values, delimiter="\t", fmt="%.15g", header=header, comments=""
            )
