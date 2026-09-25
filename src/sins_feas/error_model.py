"""Versioned stochastic error model shared by fixed and Monte Carlo studies."""

from __future__ import annotations

import hashlib
import math
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from .trajectory import G0

D2R = np.pi / 180.0
VERSION = "error-model-v1"


def _vector(section: dict[str, Any], name: str, *, positive: bool = False) -> np.ndarray:
    value = np.asarray(section[name], dtype=float)
    if value.shape != (3,) or not np.isfinite(value).all():
        raise ValueError(f"{name} must contain three finite values")
    if np.any(value < 0) or (positive and np.any(value <= 0)):
        qualifier = "positive" if positive else "non-negative"
        raise ValueError(f"{name} must contain {qualifier} values")
    return value


def load_error_model(path: str | Path) -> tuple[dict[str, Any], Path]:
    source = Path(path).resolve()
    cfg = yaml.safe_load(source.read_text(encoding="utf-8"))
    required = {"version", "monte_carlo", "master", "mounting", "flexure", "imu", "gnss"}
    if not isinstance(cfg, dict) or set(cfg) != required:
        raise ValueError(f"error model must contain exactly {sorted(required)}")
    if cfg["version"] != VERSION:
        raise ValueError(f"error model version must be {VERSION}")
    mc = cfg["monte_carlo"]
    if int(mc["base_seed"]) < 0 or int(mc["default_runs"]) <= 0:
        raise ValueError("Monte Carlo seed/runs are invalid")
    if int(mc["output_hz"]) <= 0:
        raise ValueError("Monte Carlo output_hz must be positive")
    master = cfg["master"]
    for name in (
        "heading_sigma_deg",
        "level_sigma_deg",
        "velocity_sigma_mps",
        "fixed_reference_delay_ms",
    ):
        if not math.isfinite(float(master[name])) or float(master[name]) < 0:
            raise ValueError(f"master.{name} must be finite and non-negative")
    delay = np.asarray(master["delay_uniform_ms"], float)
    if delay.shape != (2,) or not np.isfinite(delay).all() or delay[0] < 0 or delay[1] < delay[0]:
        raise ValueError("master.delay_uniform_ms must be an ordered non-negative pair")
    _vector(cfg["mounting"], "mean_arcmin")
    _vector(cfg["mounting"], "sigma_arcmin")
    _vector(cfg["flexure"], "sigma_arcmin")
    _vector(cfg["flexure"], "tau_s", positive=True)
    for name in (
        "gyro_bias_repeatability_sigma_dph",
        "accelerometer_bias_repeatability_sigma_ug",
        "gyro_bias_stability_sigma_dph",
        "accelerometer_bias_stability_sigma_ug",
        "gyro_arw_deg_sqrt_h",
        "accelerometer_vrw_ug_sqrt_hz",
    ):
        _vector(cfg["imu"], name)
    for name in ("gyro_bias_stability_tau_s", "accelerometer_bias_stability_tau_s"):
        _vector(cfg["imu"], name, positive=True)
    for name in ("position_constant_bias_m", "velocity_constant_bias_mps"):
        value = np.asarray(cfg["gnss"][name], float)
        if value.shape != (3,) or not np.isfinite(value).all():
            raise ValueError(f"gnss.{name} must contain three finite values")
    for name in ("position_markov_sigma_m", "velocity_markov_sigma_mps"):
        _vector(cfg["gnss"], name)
    for name in ("position_markov_tau_s", "velocity_markov_tau_s"):
        _vector(cfg["gnss"], name, positive=True)
    return cfg, source


def child_seed(base_seed: int, alignment: str, trial_id: int, error_id: str) -> int:
    key = f"{base_seed}\0{alignment}\0{trial_id}\0{error_id}".encode()
    return int.from_bytes(hashlib.sha256(key).digest()[:8], "big")


def first_order_markov(
    count: int, sigma: np.ndarray, tau: np.ndarray, dt: float, rng: np.random.Generator
) -> np.ndarray:
    sigma, tau = np.asarray(sigma, float), np.asarray(tau, float)
    phi = np.exp(-dt / tau)
    drive = sigma * np.sqrt(1.0 - phi * phi)
    result = np.empty((count, 3))
    result[0] = rng.normal(size=3) * sigma
    for index in range(1, count):
        result[index] = phi * result[index - 1] + drive * rng.normal(size=3)
    return result


def psins_markov2(
    count: int, sigma: np.ndarray, tau: np.ndarray, dt: float, rng: np.random.Generator
) -> tuple[np.ndarray, np.ndarray]:
    """Literal vector equivalent of PSINS markov2.m, including its burn-in."""
    sigma, tau = np.asarray(sigma, float), np.asarray(tau, float)
    beta = 2.146 / tau
    q = 4.0 * beta**3 * sigma**2
    scale = np.sqrt(q * dt**3)
    a1, a2 = 2.0 * (1.0 - beta * dt), -((1.0 - beta * dt) ** 2)
    burn = int(np.ceil(np.max(tau) / dt))
    raw = np.zeros((burn + count, 3))
    for index in range(burn + count):
        previous = raw[index - 1] if index >= 1 else 0.0
        previous2 = raw[index - 2] if index >= 2 else 0.0
        raw[index] = a1 * previous + a2 * previous2 + scale * rng.normal(size=3)
    rate = np.diff(raw, axis=0) / dt
    return raw[-count:], rate[-count:]


def fixed_magnitudes(model: dict[str, Any]) -> dict[str, Any]:
    """Derive the deterministic positive all-maximum injection from the common model."""
    return {
        "gyro_bias_dph": model["imu"]["gyro_bias_repeatability_sigma_dph"],
        "accelerometer_bias_ug": model["imu"]["accelerometer_bias_repeatability_sigma_ug"],
        "master_heading_deg": model["master"]["heading_sigma_deg"],
        "master_level_deg": model["master"]["level_sigma_deg"],
        "master_velocity_mps": model["master"]["velocity_sigma_mps"],
        "master_delay_ms": model["master"]["fixed_reference_delay_ms"],
        "mounting_arcmin": model["mounting"]["mean_arcmin"],
    }


def internal_sigmas(model: dict[str, Any]) -> dict[str, np.ndarray]:
    imu = model["imu"]
    return {
        "gyro_repeatability": np.asarray(imu["gyro_bias_repeatability_sigma_dph"]) * D2R / 3600,
        "accel_repeatability": np.asarray(imu["accelerometer_bias_repeatability_sigma_ug"])
        * 1e-6
        * G0,
        "gyro_stability": np.asarray(imu["gyro_bias_stability_sigma_dph"]) * D2R / 3600,
        "accel_stability": np.asarray(imu["accelerometer_bias_stability_sigma_ug"]) * 1e-6 * G0,
        "gyro_arw": np.asarray(imu["gyro_arw_deg_sqrt_h"]) * D2R / 60,
        "accel_vrw": np.asarray(imu["accelerometer_vrw_ug_sqrt_hz"]) * 1e-6 * G0,
    }
