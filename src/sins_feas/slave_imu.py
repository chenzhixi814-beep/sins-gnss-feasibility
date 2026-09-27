"""PSINS-compatible Markov flexure and slave-frame IMU conversion.

Arrays use ``[dtheta(3), dv(3), time_s]``; angular values are radians.
"""

from __future__ import annotations

from typing import Any

import numpy as np


def _vector(value: Any, size: int, name: str, *, allow_pair: bool = False) -> np.ndarray:
    out = np.asarray(value, dtype=float).reshape(-1)
    if allow_pair and size == 3 and out.size == 2:
        out = np.array([out[0], out[0], out[1]])
    if out.size != size or not np.all(np.isfinite(out)):
        raise ValueError(f"{name} must contain {size} finite values")
    return out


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
                       flexure_rad: np.ndarray, flexure_rate_rad_s: np.ndarray
                       ) -> tuple[np.ndarray, np.ndarray]:
    """Transform master increments to slave frame; return IMU and slave attitude quaternions."""
    data = np.asarray(imu, float)
    att = np.asarray(master_attitude, float)
    mount = np.asarray(mounting_rad, float)
    flex = np.asarray(flexure_rad, float)
    rate = np.asarray(flexure_rate_rad_s, float)
    if data.ndim != 2 or data.shape[1] != 7 or len(data) < 1 or att.shape != (len(data), 3):
        raise ValueError("imu and master_attitude must have matching row counts")
    if flex.shape != (len(data), 3) or rate.shape != flex.shape:
        raise ValueError("flexure angle and rate must be N×3")
    if mount.shape not in {(3,), (len(data), 3)}:
        raise ValueError("mounting_rad must be length 3 or N×3")
    if not all(np.all(np.isfinite(x)) for x in (data, att, mount, flex, rate)):
        raise ValueError("transfer inputs must be finite")
    intervals = np.diff(data[:, 6])
    dt = float(intervals[0]) if len(intervals) else float(data[0, 6])
    if dt <= 0 or not np.allclose(intervals, dt, rtol=1e-8, atol=1e-12):
        raise ValueError("transfer IMU time column must have uniform positive spacing")
    out = data.copy()
    quats = np.empty((len(data), 4))
    for k in range(len(data)):
        fixed = _rotvec_quat(mount if mount.shape == (3,) else mount[k])
        qflex = _rotvec_quat(flex[k])
        qbs = _quat_mul(fixed, qflex)
        quats[k] = _quat_mul(_attitude_quat(att[k]), qbs)
        conjugate = np.r_[qbs[0], -qbs[1:]]
        out[k, :3] = _quat_rotate(conjugate, data[k, :3]) + rate[k] * dt
        out[k, 3:6] = _quat_rotate(conjugate, data[k, 3:6])
    return out, quats
