"""PSINS-compatible IMU error compilation, injection and slave-frame conversion.

Arrays use ``[dtheta(3), dv(3), time_s]``; all internal angular values are radians.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np

_D2R = np.pi / 180.0
_ARCSEC = _D2R / 3600.0
_UG = 9.80665e-6


def _vector(value: Any, size: int, name: str, *, allow_pair: bool = False) -> np.ndarray:
    out = np.asarray(value, dtype=float).reshape(-1)
    if allow_pair and size == 3 and out.size == 2:
        out = np.array([out[0], out[0], out[1]])
    if out.size != size or not np.all(np.isfinite(out)):
        raise ValueError(f"{name} must contain {size} finite values")
    return out


@dataclass(frozen=True)
class ImuErrorModel:
    eb: np.ndarray
    db: np.ndarray
    web: np.ndarray
    wdb: np.ndarray
    gyro_markov_sigma: np.ndarray
    gyro_tau: np.ndarray
    accel_markov_sigma: np.ndarray
    accel_tau: np.ndarray
    dkg: np.ndarray
    dka: np.ndarray
    ka2: np.ndarray
    rx: np.ndarray
    ry: np.ndarray
    rz: np.ndarray
    dt_ga: float


def compile_imu_errors(
    errors: dict[str, Any], calibration: dict[str, Any], *, gravity: float = 9.80665
) -> ImuErrorModel:
    """Compile additive source ``typical`` values and explicit calibration fields.

    Calibration keys/units: gyro/accel_bias in deg/h and ug; gyro_arw in
    deg/sqrt(h), accel_vrw in ug/sqrt(Hz); drift_sigma_* in deg/h or ug with
    correlation_s; diagonal_*_ppm; gyro_cross_axis_arcsec (six entries in
    MATLAB dKGij order), accel_cross_axis_arcsec (three); accel_ka2_ug_per_g2,
    accel_lever_arm_cm (9 or 1 values), and gyro_accel_delay_ms.
    """
    g = float(gravity)
    if not np.isfinite(g) or g <= 0:
        raise ValueError("gravity must be positive and finite")
    additive = {"imu.gyro_additive": np.zeros(3), "imu.accel_additive": np.zeros(3)}
    for source in errors.values():
        if not source.get("enabled", False):
            continue
        target = source.get("target")
        if target not in additive:
            continue
        unit = source.get("unit")
        factor = {"deg/h": np.pi / (180 * 3600), "m/s^2": 1.0}.get(unit)
        if factor is None:
            raise ValueError(f"unsupported additive IMU unit: {unit}")
        additive[target] += _vector(source.get("typical"), 3, "typical") * factor
    c = calibration
    eb = _vector(c["gyro_bias_deg_h"], 3, "gyro_bias_deg_h", allow_pair=True) * np.pi / 648000
    db = _vector(c["accel_bias_ug"], 3, "accel_bias_ug", allow_pair=True) * _UG
    eb += additive["imu.gyro_additive"]
    db += additive["imu.accel_additive"]
    web = _vector(c["gyro_arw_deg_sqrt_h"], 3, "gyro_arw_deg_sqrt_h", allow_pair=True) * np.pi / 10800
    wdb = _vector(c["accel_vrw_ug_sqrt_hz"], 3, "accel_vrw_ug_sqrt_hz", allow_pair=True) * _UG
    for source in errors.values():
        if not source.get("enabled", False):
            continue
        for model in source.get("models", []):
            if "noise_density" not in model:
                continue
            density = _vector(model["noise_density"], 3, "noise_density")
            if source.get("target") == "imu.gyro_additive":
                if model.get("density_unit") != "deg/sqrt(h)":
                    raise ValueError("gyro noise density must use deg/sqrt(h)")
                web += density * np.pi / 10800
            elif source.get("target") == "imu.accel_additive":
                if model.get("density_unit") != "m/s/sqrt(h)":
                    raise ValueError("accelerometer noise density must use m/s/sqrt(h)")
                wdb += density / 60.0
    gs = _vector(c["gyro_drift_sigma_deg_h"], 3, "gyro_drift_sigma_deg_h") * np.pi / 648000
    gt = _vector(c["gyro_drift_correlation_s"], 3, "gyro_drift_correlation_s")
    aas = _vector(c["accel_drift_sigma_ug"], 3, "accel_drift_sigma_ug") * _UG
    at = _vector(c["accel_drift_correlation_s"], 3, "accel_drift_correlation_s")
    if np.any(gt <= 0) or np.any(at <= 0):
        raise ValueError("drift correlation times must be positive")
    dkg = np.diag(_vector(c["gyro_diagonal_ppm"], 3, "gyro_diagonal_ppm") * 1e-6)
    kg = _vector(c["gyro_cross_axis_arcsec"], 6, "gyro_cross_axis_arcsec") * _ARCSEC
    dkg[1, 0], dkg[2, 0], dkg[2, 1], dkg[0, 1], dkg[0, 2], dkg[1, 2] = kg
    dka = np.diag(_vector(c["accel_diagonal_ppm"], 3, "accel_diagonal_ppm") * 1e-6)
    ka = _vector(c["accel_cross_axis_arcsec"], 3, "accel_cross_axis_arcsec") * _ARCSEC
    dka[1, 0], dka[2, 0], dka[2, 1] = ka
    ka2 = _vector(c["accel_ka2_ug_per_g2"], 3, "accel_ka2_ug_per_g2") * _UG / (g * g)
    arm = _vector(c["accel_lever_arm_cm"], 9, "accel_lever_arm_cm") / 100
    delay = float(c["gyro_accel_delay_ms"]) / 1000
    if not np.isfinite(delay) or delay < 0:
        raise ValueError("gyro_accel_delay_ms must be nonnegative and finite")
    return ImuErrorModel(eb, db, web, wdb, gs, gt, aas, at, dkg, dka, ka2,
                         arm[:3], arm[3:6], arm[6:], delay)


def _markov(sigma: np.ndarray, tau: np.ndarray, dt: float, n: int,
            rng: np.random.Generator, order: int) -> np.ndarray:
    warm = int(np.ceil(np.max(tau) / dt))
    length = warm + n
    out = np.zeros((length, 3))
    for j in range(3):
        if order == 1:
            beta = 1.0 / tau[j]
            a = np.exp(-beta * dt)
            gain = np.sqrt(2 * sigma[j] ** 2 * beta * dt)
            noise = rng.standard_normal(length)
            for k in range(length):
                out[k, j] = (a * out[k - 1, j] if k else 0.0) + gain * noise[k]
        else:
            beta = 2.146 / tau[j]
            a1, a2 = 2 * (1 - beta * dt), -(1 - beta * dt) ** 2
            gain = np.sqrt(4 * beta**3 * sigma[j]**2 * dt**3)
            noise = rng.standard_normal(length)
            for k in range(length):
                out[k, j] = gain * noise[k] + (a1 * out[k - 1, j] if k else 0.0) + (
                    a2 * out[k - 2, j] if k > 1 else 0.0)
    return out[warm:]


def generate_markov2(sigma: np.ndarray, tau: np.ndarray, dt: float, n: int,
                     *, seed: int = 0) -> tuple[np.ndarray, np.ndarray]:
    """Return PSINS markov2 angle-like state and its finite-difference rate."""
    sig = _vector(sigma, 3, "sigma")
    corr = _vector(tau, 3, "tau")
    if np.any(sig < 0) or np.any(corr <= 0) or dt <= 0 or n < 1:
        raise ValueError("sigma, tau, dt and n are outside valid ranges")
    rng = np.random.default_rng(seed)
    warm = int(np.ceil(np.max(corr) / dt))
    length = warm + n
    raw = np.zeros((length, 3))
    for j in range(3):
        beta = 2.146 / corr[j]
        a1, a2 = 2 * (1 - beta * dt), -(1 - beta * dt) ** 2
        gain = np.sqrt(4 * beta**3 * sig[j]**2 * dt**3)
        noise = rng.standard_normal(length)
        for k in range(length):
            raw[k, j] = gain * noise[k] + (a1 * raw[k-1, j] if k else 0) + (
                a2 * raw[k-2, j] if k > 1 else 0)
    rate = np.diff(raw, axis=0) / dt
    return raw[-n:], rate[-n:]


def inject_imu_errors(imu: np.ndarray, model: ImuErrorModel, *, seed: int = 0) -> np.ndarray:
    """Apply PSINS imuadderr operations to an N×7 increment array."""
    data = np.asarray(imu, dtype=float).copy()
    if data.ndim != 2 or data.shape[1] != 7 or len(data) < 2 or not np.all(np.isfinite(data)):
        raise ValueError("imu must be a finite N×7 array with at least two rows")
    dt_values = np.diff(data[:, 6])
    dt = float(dt_values[0])
    if dt <= 0 or not np.allclose(dt_values, dt, rtol=1e-8, atol=1e-12):
        raise ValueError("IMU time column must have uniform positive spacing")
    rng = np.random.default_rng(seed)
    n = len(data)
    wb = data[:, :3] / dt
    # PSINS imudot edge/central derivative, expressed as angular acceleration.
    rate = wb
    dot = np.gradient(rate, dt, axis=0, edge_order=1)
    rx, ry, rz = model.rx, model.ry, model.rz
    f_l = np.column_stack((-(wb[:, 1]**2 + wb[:, 2]**2)*rx[0] +
        (wb[:, 0]*wb[:, 1]-dot[:, 2])*rx[1] + (wb[:, 0]*wb[:, 2]+dot[:, 1])*rx[2],
        (wb[:, 0]*wb[:, 1]+dot[:, 2])*ry[0] -(wb[:, 0]**2+wb[:, 2]**2)*ry[1] +
        (wb[:, 1]*wb[:, 2]-dot[:, 0])*ry[2],
        (wb[:, 0]*wb[:, 2]-dot[:, 1])*rz[0] +(wb[:, 1]*wb[:, 2]+dot[:, 0])*rz[1] -
        (wb[:, 0]**2+wb[:, 1]**2)*rz[2]))
    data[:, 3:6] += f_l * dt
    if model.dt_ga:
        if model.dt_ga >= (n - 1) * dt:
            raise ValueError("gyro-accel delay exceeds available IMU history")
        # Interpolate cumulative delta-v on the PSINS extended time grid.
        times = np.r_[data[0, 6] - dt, data[:, 6], data[-1, 6] + dt * np.arange(1, 11)]
        increments = np.vstack((data[0, 3:6], data[:, 3:6], np.tile(data[-1, 3:6], (10, 1))))
        cumulative = np.cumsum(increments, axis=0)
        queries = np.r_[data[0, 6] - dt, data[:, 6]] + model.dt_ga
        for axis in range(3):
            sampled = np.interp(queries, times, cumulative[:, axis])
            data[:, 3 + axis] = np.diff(sampled)
    drift = np.column_stack((dt*model.eb + np.sqrt(dt)*model.web*rng.standard_normal((n, 3)),
        dt*model.db + np.sqrt(dt)*model.wdb*rng.standard_normal((n, 3))))
    drift[:, :3] += _markov(model.gyro_markov_sigma, model.gyro_tau, dt, n, rng, 1) * dt
    drift[:, 3:] += _markov(model.accel_markov_sigma, model.accel_tau, dt, n, rng, 1) * dt
    data[:, 3:6] += model.ka2 * data[:, 3:6]**2 / dt
    data[:, :3] = data[:, :3] @ (np.eye(3) + model.dkg).T
    data[:, 3:6] = data[:, 3:6] @ (np.eye(3) + model.dka).T
    data[:, :6] += drift
    return data


def _quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    aw, av = a[0], a[1:]
    bw, bv = b[0], b[1:]
    return np.r_[aw*bw - av@bv, aw*bv + bw*av + np.cross(av, bv)]


def _rotvec_quat(v: np.ndarray) -> np.ndarray:
    angle = np.linalg.norm(v)
    return np.r_[np.cos(angle/2), v * (0.5 if angle < 1e-15 else np.sin(angle/2)/angle)]


def _quat_rotate(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    conjugate = np.r_[q[0], -q[1:]]
    return _quat_mul(_quat_mul(q, np.r_[0.0, v]), conjugate)[1:]


def _attitude_quat(att: np.ndarray) -> np.ndarray:
    # PSINS a2qua: 3-1-2 Euler sequence.
    q3 = _rotvec_quat(np.array([0., 0., att[2]]))
    q1 = _rotvec_quat(np.array([att[0], 0., 0.]))
    q2 = _rotvec_quat(np.array([0., att[1], 0.]))
    return _quat_mul(_quat_mul(q3, q1), q2)


def transfer_slave_imu(imu: np.ndarray, master_attitude: np.ndarray, mounting_rad: np.ndarray,
                       flexure_rad: np.ndarray, flexure_rate_rad_s: np.ndarray,
                       *, active_until_s: float | None = None) -> tuple[np.ndarray, np.ndarray]:
    """Transform master increments to slave frame; return IMU and slave attitude quaternions."""
    data = np.asarray(imu, float)
    att = np.asarray(master_attitude, float)
    mount = _vector(mounting_rad, 3, "mounting_rad")
    flex = np.asarray(flexure_rad, float)
    rate = np.asarray(flexure_rate_rad_s, float)
    if data.ndim != 2 or data.shape[1] != 7 or len(data) < 2 or att.shape != (len(data), 3):
        raise ValueError("imu and master_attitude must have matching row counts")
    if flex.shape != (len(data), 3) or rate.shape != flex.shape:
        raise ValueError("flexure angle and rate must be N×3")
    if not all(np.all(np.isfinite(x)) for x in (data, att, flex, rate)):
        raise ValueError("transfer inputs must be finite")
    intervals = np.diff(data[:, 6])
    dt = float(intervals[0])
    if dt <= 0 or not np.allclose(intervals, dt, rtol=1e-8, atol=1e-12):
        raise ValueError("transfer IMU time column must have uniform positive spacing")
    if active_until_s is not None:
        if not np.isfinite(active_until_s) or active_until_s < 0:
            raise ValueError("active_until_s must be nonnegative and finite")
        inactive = data[:, 6] > active_until_s
        flex[inactive] = 0
        rate[inactive] = 0
    fixed = _rotvec_quat(mount)
    out = data.copy()
    quats = np.empty((len(data), 4))
    for k in range(len(data)):
        qflex = _rotvec_quat(flex[k])
        qbs = _quat_mul(fixed, qflex)
        quats[k] = _quat_mul(_attitude_quat(att[k]), qbs)
        conjugate = np.r_[qbs[0], -qbs[1:]]
        out[k, :3] = _quat_rotate(conjugate, data[k, :3]) + rate[k] * dt
        out[k, 3:6] = _quat_rotate(conjugate, data[k, 3:6])
    return out, quats
