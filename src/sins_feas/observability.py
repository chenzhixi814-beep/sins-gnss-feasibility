from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt

STATE_NAMES = [
    "att_pitch", "att_roll", "att_yaw", "vel_e", "vel_n", "vel_u",
    "acc_bias_x", "acc_bias_y", "acc_bias_z", "gyro_bias_x", "gyro_bias_y",
    "gyro_bias_z", "mount_pitch", "mount_roll", "mount_yaw",
]


def normalized_gramian(truth: np.ndarray, master_hz: int) -> dict[str, Any]:
    """Build a sampled 15-state velocity+yaw observability Gramian."""
    dt = 1.0 / master_hz
    source_hz = round(1.0 / np.median(np.diff(truth[:, 9])))
    sampled = truth[source_hz // master_hz - 1 :: source_hz // master_hz]
    phi = np.eye(15)
    gramian = np.zeros((15, 15))
    scales = np.array([1e-2] * 3 + [1.0] * 3 + [1e-3] * 3 + [1e-4] * 3 + [1e-2] * 3)
    for index, row in enumerate(sampled):
        previous = sampled[max(index - 1, 0)]
        acceleration = (row[3:6] - previous[3:6]) / dt
        angular_rate = (row[:3] - previous[:3]) / dt
        transition = np.eye(15)
        transition[0:3, 9:12] = -np.eye(3) * dt
        transition[3:6, 0:3] = _skew(acceleration) * dt
        transition[3:6, 6:9] = -np.eye(3) * dt
        transition[0:3, 12:15] = _skew(angular_rate) * dt
        phi = transition @ phi
        measurement = np.zeros((4, 15))
        measurement[:3, 3:6] = np.eye(3)
        measurement[3, 2] = 1.0
        measurement[3, 14] = 1.0
        gramian += phi.T @ measurement.T @ measurement @ phi
    normalized = np.diag(scales) @ gramian @ np.diag(scales)
    singular = np.linalg.svd(normalized, compute_uv=False)
    tolerance = singular[0] * max(normalized.shape) * np.finfo(float).eps
    rank = int(np.count_nonzero(singular > tolerance))
    positive = singular[singular > tolerance]
    condition = float(positive[0] / positive[-1]) if len(positive) else float("inf")
    covariance = np.linalg.pinv(normalized + np.eye(15) * max(tolerance, 1e-15))
    return {
        "rank": rank,
        "singular_values": singular.tolist(),
        "condition_number": condition,
        "normalized_gramian": normalized.tolist(),
        "final_covariance_diagonal": np.diag(covariance).tolist(),
        "state_names": STATE_NAMES,
    }


def _skew(vector: np.ndarray) -> np.ndarray:
    return np.array([[0.0, -vector[2], vector[1]], [vector[2], 0.0, -vector[0]],
                     [-vector[1], vector[0], 0.0]])


def save_observability(directory: Path, maneuver: str, truth: np.ndarray,
                       result: dict[str, Any]) -> None:
    directory = directory / maneuver
    directory.mkdir(parents=True, exist_ok=True)
    (directory / "gramian.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    singular = np.asarray(result["singular_values"])
    figure, axes = plt.subplots(2, 1, figsize=(9, 7), constrained_layout=True)
    axes[0].plot(truth[:, 9], np.degrees(truth[:, :3]))
    axes[0].set(title=maneuver.replace("_", " ").title(), ylabel="Attitude (deg)")
    axes[0].grid(alpha=0.25)
    axes[1].semilogy(np.arange(1, 16), np.maximum(singular, 1e-20), "o-")
    axes[1].set(xlabel="Singular-value index", ylabel="Normalized singular value",
                title=f"Rank {result['rank']}; condition {result['condition_number']:.3g}")
    axes[1].grid(alpha=0.25)
    figure.savefig(directory / "gramian.png", dpi=220)
    plt.close(figure)
