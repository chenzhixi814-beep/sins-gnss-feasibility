"""Independent, formula-level certification of PSINS trajectory output."""

from __future__ import annotations

from typing import Any

import numpy as np

from .trajectory import (
    _matrix_to_rotvec,
    _rotvec_to_matrix,
    _skew,
    attitude_matrix,
    earth,
    expand_segments,
    normalize_attitude,
    simulate_trajectory,
)


def reference_simulate(
    initial: dict[str, Any], segments: list[dict[str, Any]], imu_hz: int
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Literal, deliberately separate translation of ``trjsimu.m`` for certification."""
    hz = int(imu_hz)
    ts = 1.0 / hz
    att = np.radians(np.asarray(initial["attitude_deg"], dtype=float))
    vn = np.asarray(initial["velocity_enu_mps"], dtype=float).copy()
    pos = np.array(
        [
            np.radians(initial["latitude_deg"]),
            np.radians(initial["longitude_deg"]),
            float(initial["altitude_m"]),
        ]
    )
    segments = expand_segments(segments, np.linalg.norm(vn))
    damping = 1.0 - np.exp(-ts / 5.0)
    eth = earth(pos, vn)
    previous_cbn = attitude_matrix(att).T
    previous_wm = np.zeros(3)
    imu, avp, identifiers = [], [], []
    sample = 0
    for identifier, segment in enumerate(segments, start=1):
        wt, at = segment.angular_rate, segment.acceleration
        uniform = np.linalg.norm(wt) == 0.0 and np.linalg.norm(at) == 0.0
        reference_velocity = attitude_matrix(att) @ np.array([0.0, segment.initial_speed, 0.0])
        for _ in range(round(segment.duration / ts)):
            sine, cosine = np.sin(att), np.cos(att)
            si, sk, ci, ck = sine[0], sine[2], cosine[0], cosine[2]
            cnt = np.array(
                [[ck, -ci * sk, si * sk], [sk, ci * ck, -si * ck], [0.0, si, ci]]
            )
            att = att + wt * ts
            cnb = attitude_matrix(att).T
            old_vn = vn.copy()
            if uniform:
                scale = max(np.linalg.norm(vn - reference_velocity) / ts, 0.1)
                vn = vn - damping / scale * (vn - reference_velocity)
                an = (vn - old_vn) / ts
            else:
                an = cnt @ at
                vn = vn + an * ts
            vn_mid = (old_vn + vn) / 2.0
            half_position = np.array(
                [vn_mid[1] / eth["rmh"], vn_mid[0] / eth["cl_rnh"], vn_mid[2]]
            ) * (ts / 2.0)
            eth = earth(pos + half_position, vn_mid)
            pos = pos + 2.0 * half_position
            phi = _matrix_to_rotvec(previous_cbn @ cnb.T)
            phi += (previous_cbn + cnb) @ (eth["wnin"] * ts / 2.0)
            wm = np.linalg.solve(np.eye(3) + _skew(previous_wm / 12.0), phi)
            body_dv = previous_cbn @ (
                _rotvec_to_matrix(eth["wnin"] * ts / 2.0) @ ((an - eth["gcc"]) * ts)
            )
            vm = np.linalg.solve(np.eye(3) + _skew(wm / 2.0), body_dv)
            sample += 1
            time_s = sample * ts
            imu.append(np.r_[wm, vm, time_s])
            avp.append(np.r_[att, vn, pos, time_s])
            identifiers.append(identifier)
            previous_cbn, previous_wm = cnb, wm
    truth = np.asarray(avp)
    truth[:, :3] = normalize_attitude(truth[:, :3])
    return np.asarray(imu), truth, np.asarray(identifiers, dtype=int)


def certify_trajectory(
    initial: dict[str, Any], segments: list[dict[str, Any]], imu_hz: int,
    tolerance: float = 2e-12,
) -> dict[str, Any]:
    """Compare production output with the separate PSINS equation translation."""
    actual = simulate_trajectory(initial, segments, imu_hz)
    reference = reference_simulate(initial, segments, imu_hz)
    imu_error = float(np.max(np.abs(actual[0] - reference[0])))
    avp_error = float(np.max(np.abs(actual[1] - reference[1])))
    ids_equal = bool(np.array_equal(actual[2], reference[2]))
    return {
        "passed": imu_error <= tolerance and avp_error <= tolerance and ids_equal,
        "reference": "trjsegment.m + trjsimu.m + iatt2c.m literal translation",
        "sample_count": len(actual[0]),
        "tolerance": tolerance,
        "max_abs_imu_error": imu_error,
        "max_abs_avp_error": avp_error,
        "segment_ids_equal": ids_equal,
    }
