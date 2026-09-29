"""Configuration-driven truth, error processes, and physical observations."""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass
from typing import Any

import numpy as np

from .geodesy import blh_to_ecef, ecef_to_blh, enu_to_ecef_matrix, perturb_position
from .slave_imu import _attitude_quat, transfer_slave_imu
from .trajectory import expand_segments, simulate_trajectory

TARGET_SIZE = {"imu.gyro_additive": 3, "imu.accel_additive": 3, "imu.mounting": 3,
               "imu.flexure": 3, "master.delay": 1, "master.velocity": 3,
               "gnss.velocity": 3, "gnss.position": 3}
TARGET_UNIT = {"imu.gyro_additive": "deg/h", "imu.accel_additive": "m/s^2",
               "imu.mounting": "arcmin", "imu.flexure": "arcmin", "master.delay": "s",
               "master.velocity": "m/s", "gnss.velocity": "m/s", "gnss.position": "m"}
TRANSFER_TARGETS = frozenset({"imu.mounting", "imu.flexure", "master.delay",
                              "master.velocity"})
SEED_VERSION = "sha256-json-v1"
MODEL_VERSION = "psins-discrete-v1"


class TrialFailure(ValueError):
    """A rejected draw with enough process evidence to retain its trial number."""

    def __init__(self, reason: str, n_models: dict[str, Any], n_sources: dict[str, Any],
                 n_targets: dict[str, Any]) -> None:
        super().__init__(reason)
        self.n_models = n_models
        self.n_sources = n_sources
        self.n_targets = n_targets


@dataclass(frozen=True)
class Truth:
    name: str
    imu_hz: int
    imu: np.ndarray  # N x 7, first sample at dt
    avp: np.ndarray  # (N+1) x 10, explicit initial at t=0
    stage_id: np.ndarray  # 0 at t=0, then one-based stage index
    segment_id: np.ndarray  # 0 at t=0, then one-based expanded row index
    stage_names: tuple[str, ...]


@dataclass
class Trial:
    instance: str
    experiment: str
    number: int
    truth: Truth
    imu: np.ndarray
    master: np.ndarray  # N x 10, [AVP(9), send time]; NaN when unavailable
    master_valid: np.ndarray
    master_read_time: np.ndarray
    gnss: np.ndarray  # N x 7, [ENU velocity, BLH position, send time]
    gnss_valid: np.ndarray
    target_values: dict[str, np.ndarray]
    source_values: dict[str, np.ndarray]
    flexure_rate: np.ndarray  # arcmin/s on t=0...T grid
    n_models: dict[str, Any]
    n_sources: dict[str, Any]
    n_targets: dict[str, Any]
    seeds: dict[str, int]


def _initial_avp(initial: dict[str, Any]) -> np.ndarray:
    return np.r_[np.radians(initial["attitude_deg"]), initial["velocity_enu_mps"],
                 np.radians(initial["latitude_deg"]), np.radians(initial["longitude_deg"]),
                 initial["altitude_m"], 0.0]


def generate_trajectories(config: dict[str, Any]) -> dict[str, Truth]:
    """Simulate each configured trajectory exactly once, across all stages."""
    result = {}
    for name, trajectory in config["trajectories"].items():
        hz = trajectory["sampling"]["imu_hz"]
        specs = [item for stage in trajectory["stages"] for item in stage["segments"]]
        imu, avp, segment_ids = simulate_trajectory(trajectory["initial"], specs, hz)
        stage_ids = []
        stage_names = tuple(stage["id"] for stage in trajectory["stages"])
        prefix: list[dict[str, Any]] = []
        before = 0
        initial_speed = np.linalg.norm(trajectory["initial"]["velocity_enu_mps"])
        for stage_index, stage in enumerate(trajectory["stages"], start=1):
            for spec in stage["segments"]:
                prefix.append(spec)
                after = sum(round(row.duration * hz) for row in
                            expand_segments(prefix, initial_speed))
                stage_ids.extend([stage_index] * (after - before))
                before = after
        if len(stage_ids) != len(imu) or len(segment_ids) != len(imu):
            raise ValueError(f"trajectory {name}: expansion count mismatch")
        full_avp = np.vstack([_initial_avp(trajectory["initial"]), avp])
        for array in (imu, full_avp, segment_ids):
            array.setflags(write=False)
        stage_array = np.asarray([0, *stage_ids], dtype=np.int64)
        segment_array = np.asarray([0, *segment_ids], dtype=np.int64)
        stage_array.setflags(write=False)
        segment_array.setflags(write=False)
        result[name] = Truth(name, hz, imu, full_avp, stage_array, segment_array,
                             stage_names)
    return result


def derive_seed(base: int, instance: str, source: str, model: str, component: int,
                axis: str, trial: int | None) -> int:
    """First 64 SHA-256 bits of a compact UTF-8 JSON tuple (big endian)."""
    payload = [SEED_VERSION, base, instance, source, model, component, axis, trial]
    data = json.dumps(payload, separators=(",", ":"), ensure_ascii=True).encode("utf-8")
    return int.from_bytes(hashlib.sha256(data).digest()[:8], "big")


def source_applies(instance: dict[str, Any], source: dict[str, Any]) -> bool:
    """Whether a configured source contributes for this instance's alignment mode."""
    return source["enabled"] and (source["target"] not in TRANSFER_TARGETS or
                                  instance["init_params"]["AlignMode"] == "transfer")


def _markov(model: dict[str, Any], component: int, axis: str, dt: float, size: int,
            rng: np.random.Generator) -> tuple[np.ndarray, np.ndarray]:
    tau_key = "correlation_trials" if axis == "n" else "correlation_s"
    tau = model[tau_key][component]
    sigma = model["sigma"][component]
    warm = int(np.ceil(tau / dt))
    length = warm + size
    z = rng.standard_normal(length)
    raw = np.zeros(length)
    if model["type"] == "markov1":
        a = np.exp(-dt / tau)
        gain = np.sqrt(2 * sigma**2 / tau * dt)
        for k in range(length):
            raw[k] = gain * z[k] + (a * raw[k - 1] if k else 0)
    else:
        beta = 2.146 / tau
        a1, a2 = 2 * (1 - beta * dt), -(1 - beta * dt) ** 2
        gain = np.sqrt(4 * beta**3 * sigma**2 * dt**3)
        for k in range(length):
            raw[k] = gain * z[k] + (a1 * raw[k - 1] if k else 0) + (
                a2 * raw[k - 2] if k > 1 else 0)
    rate = np.diff(raw[warm - 1:], axis=0) / dt
    return model["mean"][component] + raw[warm:], rate


def _model_values(model: dict[str, Any], target: str, axis: str, size: int, dt: float,
                  seeds: list[int]) -> tuple[np.ndarray, np.ndarray]:
    width = TARGET_SIZE[target]
    values = np.empty((size, width))
    rates = np.zeros_like(values)
    for component, seed in enumerate(seeds):
        rng = np.random.default_rng(seed)
        kind = model["type"]
        if kind == "uniform":
            low, high = model["low"][component], model["high"][component]
            values[:, component] = low + (high - low) * rng.random(size)
        elif kind == "gaussian":
            values[:, component] = (model["mean"][component] +
                                    model["sigma"][component] * rng.standard_normal(size))
        elif kind == "white_psd":
            scale = np.sqrt(model["psd"][component] / dt)
            if target == "imu.gyro_additive":
                scale *= 180 / np.pi * 3600
            values[:, component] = scale * rng.standard_normal(size)
        else:
            values[:, component], rates[:, component] = _markov(
                model, component, axis, dt, size, rng)
        if target == "imu.flexure" and kind not in {"markov1", "markov2"}:
            rates[1:, component] = np.diff(values[:, component]) / dt
    return values, rates


def _quat_to_attitude(quat: np.ndarray) -> np.ndarray:
    q = quat / np.linalg.norm(quat)
    w, x, y, z = q
    matrix = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])
    return np.array([np.arcsin(np.clip(matrix[2, 1], -1, 1)),
                     np.arctan2(-matrix[2, 0], matrix[2, 2]),
                     np.arctan2(-matrix[0, 1], matrix[1, 1])])


def interpolate_avp(truth: Truth, time_s: float) -> np.ndarray | None:
    """Exact grid lookup or quaternion/ECEF interpolation on the supported interval."""
    hz = truth.imu_hz
    index = time_s * hz
    if index < -1e-9 or index > len(truth.imu) + 1e-9:
        return None
    index = float(np.clip(index, 0, len(truth.imu)))
    nearest = round(index)
    if abs(index - nearest) < 1e-9:
        return truth.avp[nearest, :9].copy()
    lower = int(np.floor(index))
    alpha = index - lower
    left, right = truth.avp[lower], truth.avp[lower + 1]
    q0, q1 = _attitude_quat(left[:3]), _attitude_quat(right[:3])
    if np.dot(q0, q1) < 0:
        q1 = -q1
    dot = np.clip(np.dot(q0, q1), -1, 1)
    if dot > 0.9995:
        quat = (1 - alpha) * q0 + alpha * q1
    else:
        angle = np.arccos(dot)
        quat = (np.sin((1 - alpha) * angle) * q0 + np.sin(alpha * angle) * q1) / np.sin(angle)
    point = (1 - alpha) * blh_to_ecef(left[6:9]) + alpha * blh_to_ecef(right[6:9])
    velocity_ecef = ((1 - alpha) * enu_to_ecef_matrix(left[6:9]) @ left[3:6] +
                     alpha * enu_to_ecef_matrix(right[6:9]) @ right[3:6])
    position = ecef_to_blh(point)
    velocity = enu_to_ecef_matrix(position).T @ velocity_ecef
    return np.r_[_quat_to_attitude(quat), velocity, position]


def generate_trial(config: dict[str, Any], truths: dict[str, Truth], instance_id: str,
                   experiment: str, number: int = 1) -> Trial:
    """Produce one deterministic physical observation trial; raises on illegal draws."""
    instance = config["instances"][instance_id]
    if experiment not in {"zero", "typical", "monte_carlo"}:
        raise ValueError("unknown experiment")
    if not instance["experiments"][experiment]["enabled"]:
        raise ValueError("experiment is disabled")
    runs = instance["experiments"]["monte_carlo"].get("runs", 0)
    if number < 1 or (experiment == "monte_carlo" and number > runs):
        raise ValueError("trial number outside configured range")
    truth = truths[instance["trajectory"]]
    n = len(truth.imu)
    dt = 1 / truth.imu_hz
    target_values = {key: np.zeros((n + 1, width)) for key, width in TARGET_SIZE.items()}
    source_series: dict[str, np.ndarray] = {}
    flexure_rate = np.zeros((n + 1, 3))
    n_models: dict[str, Any] = {}
    n_sources: dict[str, Any] = {}
    n_targets: dict[str, Any] = {}
    seeds: dict[str, int] = {}
    sample_times = np.r_[0.0, truth.imu[:, 6]]
    for source_id, source in sorted(instance["errors"].items()):
        if not source_applies(instance, source):
            continue
        target = source["target"]
        width = TARGET_SIZE[target]
        source_values = np.zeros((n + 1, width))
        source_rate = np.zeros_like(source_values)
        n_value = None
        if experiment == "typical":
            source_values[:] = source["typical"]
        elif experiment == "monte_carlo":
            axis = source["axis"]
            for model in sorted(source["models"], key=lambda item: item["id"]):
                model_id = model["id"]
                model_seeds = [derive_seed(config["simulation"]["base_seed"], instance_id,
                                           source_id, model_id, j, axis,
                                           number if axis == "t" else None)
                               for j in range(width)]
                for j, seed in enumerate(model_seeds):
                    seeds[f"{source_id}/{model_id}/{axis}/{j}/"
                          f"{number if axis == 't' else 'all'}"] = seed
                count = runs if axis == "n" else n + 1
                values, rates = _model_values(model, target, axis, count,
                                               1.0 if axis == "n" else dt, model_seeds)
                if axis == "n":
                    model_value = values[number - 1]
                    n_models[f"{source_id}/{model_id}"] = model_value.tolist()
                    source_values += model_value
                else:
                    source_values += values
                    source_rate += rates
        if source["axis"] == "n":
            n_value = source_values[0].copy()
        activation = source["activation"]
        mode = activation["mode"]
        if mode == "full":
            active_mask = np.ones(n + 1, dtype=bool)
        elif mode == "stages":
            stage_numbers = {stage_id: index for index, stage_id in
                             enumerate(truth.stage_names, start=1)}
            active_mask = np.isin(truth.stage_id,
                                  [stage_numbers[item] for item in activation["stage_ids"]])
        else:
            active_mask = np.zeros(n + 1, dtype=bool)
            for interval in activation["intervals"]:
                active_mask |= ((sample_times >= interval["start_s"]) &
                                (sample_times < interval["end_s"]))
        source_values[~active_mask] = 0
        source_rate[~active_mask] = 0
        source_series[source_id] = source_values.copy()
        target_values[target] += source_values
        if target == "imu.flexure":
            flexure_rate += source_rate
        if n_value is not None:
            n_sources[source_id] = n_value.tolist()
    for target, width in TARGET_SIZE.items():
        n_targets[target] = sum((np.asarray(value) for key, value in n_sources.items()
                                 if instance["errors"][key]["target"] == target),
                                np.zeros(width)).tolist()
    if any(not np.all(np.isfinite(value)) for value in target_values.values()):
        raise TrialFailure("non-finite error draw or target sum", n_models, n_sources, n_targets)
    if np.any(target_values["master.delay"] < 0):
        raise TrialFailure("negative master.delay draw",
                           n_models, n_sources, n_targets)
    arcmin = np.pi / (180 * 60)
    mount = target_values["imu.mounting"][1:] * arcmin
    flex = target_values["imu.flexure"] * arcmin
    if np.any(np.linalg.norm(mount, axis=1) >= np.pi) or np.any(
        np.linalg.norm(flex, axis=1) >= np.pi
    ):
        raise TrialFailure("mounting or flexure rotation norm >= pi",
                           n_models, n_sources, n_targets)
    imu, _ = transfer_slave_imu(truth.imu, truth.avp[1:, :3], mount, flex[1:],
                                flexure_rate[1:] * arcmin)
    imu[:, :3] += target_values["imu.gyro_additive"][1:] * (np.pi / 180 / 3600 * dt)
    imu[:, 3:6] += target_values["imu.accel_additive"][1:] * dt
    master = np.full((n, 10), np.nan)
    gnss = np.full((n, 7), np.nan)
    master_valid = np.zeros(n, dtype=bool)
    gnss_valid = np.zeros(n, dtype=bool)
    read_time = np.full(n, np.nan)
    master_stride = truth.imu_hz // instance["init_params"]["Freq_master_update"]
    gnss_stride = truth.imu_hz // instance["init_params"]["Freq_meaupdate"]
    for k in range(master_stride - 1, n, master_stride):
        t = truth.imu[k, 6]
        delay = target_values["master.delay"][k + 1, 0]
        q = t - delay
        read_time[k] = q
        master[k, 9] = t
        ideal = interpolate_avp(truth, q)
        if ideal is not None:
            master[k, :9] = ideal
            master[k, 3:6] += target_values["master.velocity"][k + 1]
            master_valid[k] = True
    for k in range(gnss_stride - 1, n, gnss_stride):
        t = truth.imu[k, 6]
        ideal = truth.avp[k + 1]
        gnss[k, :3] = ideal[3:6] + target_values["gnss.velocity"][k + 1]
        gnss[k, 3:6] = perturb_position(ideal[6:9], target_values["gnss.position"][k + 1])
        gnss[k, 6] = t
        gnss_valid[k] = True
    if (not np.all(np.isfinite(imu)) or
            not np.all(np.isfinite(master[master_valid])) or
            not np.all(np.isfinite(gnss[gnss_valid])) or
            not np.all(np.isfinite(flexure_rate))):
        raise TrialFailure("non-finite physical observation or flexure rate",
                           n_models, n_sources, n_targets)
    return Trial(instance_id, experiment, number, truth, imu, master, master_valid,
                 read_time, gnss, gnss_valid, target_values, source_series, flexure_rate,
                 n_models, n_sources,
                 n_targets, seeds)
