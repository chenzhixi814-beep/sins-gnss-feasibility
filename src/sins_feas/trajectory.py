from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

from .input_notebook import write_input_plot_notebook

RE = 6_378_137.0
FLATTENING = 1.0 / 298.257
E2 = 2 * FLATTENING - FLATTENING**2
WIE = 7.2921151467e-5
G0 = 9.7803267714
EARTH_G0 = 9.7803267715
D2R = np.pi / 180.0


@dataclass
class Segment:
    """One PSINS ``wat`` row, with its descriptive source kind retained."""

    kind: str
    duration: float
    initial_speed: float
    angular_rate: np.ndarray
    acceleration: np.ndarray

    @property
    def wat(self) -> np.ndarray:
        return np.r_[self.duration, self.initial_speed, self.angular_rate, self.acceleration]


def _skew(v: np.ndarray) -> np.ndarray:
    return np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])


def _rotvec_to_matrix(v: np.ndarray) -> np.ndarray:
    angle = np.linalg.norm(v)
    if angle < 1e-14:
        return np.eye(3) + _skew(v)
    axis = v / angle
    k = _skew(axis)
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * (k @ k)


def _matrix_to_rotvec(matrix: np.ndarray) -> np.ndarray:
    cos_angle = np.clip((np.trace(matrix) - 1.0) / 2.0, -1.0, 1.0)
    angle = np.arccos(cos_angle)
    if angle < 1e-12:
        return np.array([matrix[2, 1] - matrix[1, 2], matrix[0, 2] - matrix[2, 0],
                         matrix[1, 0] - matrix[0, 1]]) / 2.0
    return angle / (2.0 * np.sin(angle)) * np.array(
        [matrix[2, 1] - matrix[1, 2], matrix[0, 2] - matrix[2, 0],
         matrix[1, 0] - matrix[0, 1]])


def attitude_matrix(att: np.ndarray) -> np.ndarray:
    """PSINS 3-1-2 attitude matrix, body to ENU navigation frame."""
    si, sj, sk = np.sin(att)
    ci, cj, ck = np.cos(att)
    return np.array([
        [cj * ck - si * sj * sk, -ci * sk, sj * ck + si * cj * sk],
        [cj * sk + si * sj * ck, ci * ck, sj * sk - si * cj * ck],
        [-ci * sj, si, ci * cj],
    ])


def earth(position: np.ndarray, velocity: np.ndarray) -> dict[str, Any]:
    lat, _, height = position
    sl, cl = np.sin(lat), np.cos(lat)
    sq = 1.0 - E2 * sl * sl
    rmh = RE * (1.0 - E2) / (sq ** 1.5) + height
    rnh = RE / np.sqrt(sq) + height
    wnie = np.array([0.0, WIE * cl, WIE * sl])
    ve_rnh = velocity[0] / rnh
    wnen = np.array([-velocity[1] / rmh, ve_rnh, ve_rnh * sl / cl])
    wnin = wnie + wnen
    m = RE * WIE**2 / EARTH_G0
    beta = 2.5 * m - FLATTENING - 17.0 / 14.0 * m * FLATTENING
    beta1 = (5.0 * m * FLATTENING - FLATTENING**2) / 8.0
    gl = EARTH_G0 * (1 + beta * sl * sl - beta1 * (2 * sl * cl) ** 2)
    hr = height / (RE * (1 - FLATTENING * sl * sl))
    gravity = gl * (1 - 2 * hr - 5 * hr * hr)
    gn = np.array([0.0, 0.0, -gravity])
    gcc = gn - np.cross(wnie + wnin, velocity)
    return {"rmh": rmh, "rnh": rnh, "cl_rnh": cl * rnh, "wnin": wnin,
            "gcc": gcc, "gravity": gravity}


def expand_segments(specs: list[dict[str, Any]], initial_speed: float) -> list[Segment]:
    """Expand PSINS ``trjsegment`` calls into literal eight-column ``wat`` rows."""
    result: list[Segment] = []
    speed = initial_speed

    def add(kind: str, duration: float, rate: Any = 0.0, acceleration: Any = 0.0) -> None:
        nonlocal speed
        if kind == "user":
            wt = np.asarray(rate, dtype=float) * D2R
            at = np.asarray(acceleration, dtype=float)
        else:
            rate_rad = float(rate) * D2R
            accel = float(acceleration)
            wt, at = np.zeros(3), np.zeros(3)
            mapping = {
                "headup": (0, 1), "headdown": (0, -1),
                "rollleft": (1, -1), "rollright": (1, 1),
                "turnleft": (2, 1), "turnright": (2, -1),
            }
            if kind in mapping:
                axis, sign = mapping[kind]
                wt[axis] = sign * rate_rad
                centripetal = rate_rad * speed
                if kind in {"headup", "headdown"}:
                    at[2] = sign * centripetal
                elif kind in {"turnleft", "turnright"}:
                    at[0] = -sign * centripetal
            elif kind == "accelerate":
                at[1] = accel
            elif kind == "deaccelerate":
                at[1] = -accel
        result.append(Segment(kind, float(duration), speed, wt, at))
        speed += float(duration) * at[1]

    for raw in specs:
        kind = raw["type"].lower()
        duration = float(raw.get("duration_s", 0.0))
        rate = raw.get("rate_dps", 0.0)
        accel = raw.get("acceleration_mps2", 0.0)
        extra = float(raw.get("transition_s", raw.get("uniform_s", 0.0)))
        if kind in {"uniform", "accelerate", "deaccelerate", "headup", "headdown",
                    "turnleft", "turnright", "rollleft", "rollright", "user"}:
            add(kind, duration, rate, accel)
        elif kind == "static":
            stop_accel = float(raw["deceleration_mps2"])
            stop_time = speed / stop_accel
            add("deaccelerate", stop_time, 0.0, stop_accel)
            # MATLAB explicitly overwrites seg.vel because floating arithmetic may leave residue.
            speed = 0.0
            add("uniform", max(duration, stop_time) - stop_time)
        elif kind in {"coturnleft", "coturnright"}:
            bank_rate = np.degrees(np.arctan(float(rate) * D2R * speed / 9.8)) / extra
            first, last = (("rollleft", "rollright") if kind.endswith("left")
                           else ("rollright", "rollleft"))
            add(first, extra, bank_rate)
            add("turnleft" if kind.endswith("left") else "turnright", duration, rate)
            add(last, extra, bank_rate)
        elif kind == "8turn":
            turn_time = 360.0 / float(rate)
            for side in ("coturnleft", "coturnright"):
                bank_rate = np.degrees(np.arctan(float(rate) * D2R * speed / 9.8)) / extra
                first, last = (("rollleft", "rollright") if side.endswith("left")
                               else ("rollright", "rollleft"))
                add(first, extra, bank_rate)
                add("turnleft" if side.endswith("left") else "turnright", turn_time, rate)
                add(last, extra, bank_rate)
        elif kind == "sturn":
            r = float(rate)
            for side, angle in (("coturnright", 90), ("coturnleft", 180),
                                ("coturnright", 90), ("coturnleft", 90),
                                ("coturnright", 180), ("coturnleft", 90)):
                bank_rate = np.degrees(np.arctan(r * D2R * speed / 9.8)) / extra
                first, last = (("rollleft", "rollright") if side.endswith("left")
                               else ("rollright", "rollleft"))
                add(first, extra, bank_rate)
                add("turnleft" if side.endswith("left") else "turnright", angle / r, r)
                add(last, extra, bank_rate)
        elif kind in {"climb", "descent"}:
            first, last = (("headup", "headdown") if kind == "climb"
                           else ("headdown", "headup"))
            add(first, duration, rate)
            add("uniform", extra)
            add(last, duration, rate)
        else:
            raise ValueError(f"unsupported trjsegment type: {kind}")
    return result


def normalize_attitude(attitude: np.ndarray) -> np.ndarray:
    """Vectorized translation of PSINS ``iatt2c.m``."""
    sine, cosine = np.sin(attitude), np.cos(attitude)
    return np.column_stack((
        np.arcsin(sine[:, 0]),
        np.arctan2(cosine[:, 0] * sine[:, 1], cosine[:, 0] * cosine[:, 1]),
        np.arctan2(cosine[:, 0] * sine[:, 2], cosine[:, 0] * cosine[:, 2]),
    ))


def simulate_trajectory(config: dict[str, Any]) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return ideal IMU increments, AVP truth and integer segment IDs."""
    trajectory, hz = config["trajectory"], int(config["sampling"]["imu_hz"])
    dt = 1.0 / hz
    initial = trajectory["initial"]
    att = np.radians(np.asarray(initial["attitude_deg"], float))
    vn = np.asarray(initial["velocity_enu_mps"], float)
    pos = np.array([np.radians(initial["latitude_deg"]), np.radians(initial["longitude_deg"]),
                    float(initial["altitude_m"])])
    segments = expand_segments(trajectory["segments"], float(np.linalg.norm(vn)))
    imu_rows: list[np.ndarray] = []
    truth_rows: list[np.ndarray] = []
    segment_ids: list[int] = []
    cnb_prev = attitude_matrix(att).T
    wm_prev = np.zeros(3)
    sample = 0
    eth = earth(pos, vn)
    damping = 1.0 - np.exp(-dt / 5.0)
    for segment_id, segment in enumerate(segments, start=1):
        wt, at = segment.angular_rate, segment.acceleration
        uniform = not np.any(wt) and not np.any(at)
        velocity_reference = attitude_matrix(att) @ np.array([0.0, segment.initial_speed, 0.0])
        count = round(segment.duration * hz)
        for _ in range(count):
            c, s = np.cos(att), np.sin(att)
            cnt = np.array([[c[2], -c[0] * s[2], s[0] * s[2]],
                            [s[2], c[0] * c[2], -s[0] * c[2]], [0, s[0], c[0]]])
            old_vn = vn.copy()
            att = att + wt * dt
            cnb = attitude_matrix(att).T
            if uniform:
                na = max(np.linalg.norm(vn - velocity_reference) / dt, 0.1)
                vn = vn - damping / na * (vn - velocity_reference)
                an = (vn - old_vn) / dt
            else:
                an = cnt @ at
                vn = vn + an * dt
            vn_mid = (old_vn + vn) / 2.0
            dpos_half = np.array([vn_mid[1] / eth["rmh"], vn_mid[0] / eth["cl_rnh"],
                                  vn_mid[2]]) * dt / 2.0
            eth = earth(pos + dpos_half, vn_mid)
            pos = pos + dpos_half * 2.0
            phim = _matrix_to_rotvec(cnb_prev @ cnb.T) + (cnb_prev + cnb) @ (
                eth["wnin"] * dt / 2
            )
            wm = np.linalg.solve(np.eye(3) + _skew(wm_prev / 12.0), phim)
            dvbm = cnb_prev @ (_rotvec_to_matrix(eth["wnin"] * dt / 2)
                               @ ((an - eth["gcc"]) * dt))
            vm = np.linalg.solve(np.eye(3) + _skew(wm / 2.0), dvbm)
            sample += 1
            time_s = sample * dt
            imu_rows.append(np.r_[wm, vm, time_s])
            truth_rows.append(np.r_[att, vn, pos, time_s])
            segment_ids.append(segment_id)
            cnb_prev, wm_prev = cnb, wm
    truth = np.asarray(truth_rows)
    truth[:, :3] = normalize_attitude(truth[:, :3])
    return np.asarray(imu_rows), truth, np.asarray(segment_ids, dtype=int)


def inject_errors(imu: np.ndarray, truth: np.ndarray, config: dict[str, Any], seed: int
                  ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    errors = config.get("errors", {})
    rng = np.random.default_rng(seed)
    dt = 1.0 / int(config["sampling"]["imu_hz"])
    result = imu.copy()
    imu_cfg = errors.get("imu", {})
    gyro_bias = np.radians(np.asarray(imu_cfg.get("gyro_bias_dph", [0, 0, 0]), float)) / 3600
    accel_bias = np.asarray(imu_cfg.get("accel_bias_mg", [0, 0, 0]), float) * G0 * 1e-3
    gyro_sf = np.asarray(imu_cfg.get("gyro_scale_ppm", [0, 0, 0]), float) * 1e-6
    accel_sf = np.asarray(imu_cfg.get("accel_scale_ppm", [0, 0, 0]), float) * 1e-6
    gyro_arw = np.radians(np.asarray(imu_cfg.get("gyro_arw_deg_sqrt_h", [0, 0, 0]), float)) / 60
    accel_vrw = np.asarray(imu_cfg.get("accel_vrw_mps_sqrt_h", [0, 0, 0]), float) / 60
    result[:, :3] = result[:, :3] * (1 + gyro_sf) + gyro_bias * dt
    result[:, 3:6] = result[:, 3:6] * (1 + accel_sf) + accel_bias * dt
    result[:, :3] += rng.normal(size=(len(result), 3)) * gyro_arw * np.sqrt(dt)
    result[:, 3:6] += rng.normal(size=(len(result), 3)) * accel_vrw * np.sqrt(dt)
    flex_arcmin = np.asarray(imu_cfg.get("flexure_arcmin", [0, 0, 0]), float)
    if np.any(flex_arcmin):
        flex = np.radians(flex_arcmin / 60)
        rot = _rotvec_to_matrix(flex)
        result[:, :3] = result[:, :3] @ rot.T
        result[:, 3:6] = result[:, 3:6] @ rot.T
    imu_delay = round(float(imu_cfg.get("delay_s", 0)) / dt)
    if imu_delay > 0:
        result[imu_delay:, :6] = result[:-imu_delay, :6]
        result[:imu_delay, :6] = result[0, :6]
    gnss = np.c_[truth[:, 6:9], truth[:, 3:6], truth[:, 9]].copy()
    gnss_cfg = errors.get("gnss", {})
    pos_sigma = np.asarray(gnss_cfg.get("position_sigma_m", [0, 0, 0]), float)
    vel_sigma = np.asarray(gnss_cfg.get("velocity_sigma_mps", [0, 0, 0]), float)
    lat = truth[:, 6]
    meters = rng.normal(size=(len(gnss), 3)) * pos_sigma
    gnss[:, 0] += meters[:, 1] / RE
    gnss[:, 1] += meters[:, 0] / (RE * np.cos(lat))
    gnss[:, 2] += meters[:, 2]
    gnss[:, 3:6] += rng.normal(size=(len(gnss), 3)) * vel_sigma
    master = truth.copy()
    master_cfg = errors.get("master", {})
    master[:, :3] += np.radians(rng.normal(size=(len(master), 3)) * np.asarray(
        master_cfg.get("attitude_sigma_deg", [0, 0, 0]), float))
    master[:, 3:6] += rng.normal(size=(len(master), 3)) * np.asarray(
        master_cfg.get("velocity_sigma_mps", [0, 0, 0]), float)
    return result, gnss, master


def save_generated(directory: Path, imu: np.ndarray, truth: np.ndarray, gnss: np.ndarray,
                   master: np.ndarray, segment_ids: np.ndarray) -> None:
    directory.mkdir(parents=True, exist_ok=True)
    np.savetxt(directory / "imu.tsv", imu, delimiter="\t", fmt="%.15g",
               header="dtheta_x\tdtheta_y\tdtheta_z\tdv_x\tdv_y\tdv_z\ttime_s", comments="")
    np.savetxt(directory / "truth.tsv", np.c_[truth, segment_ids], delimiter="\t", fmt="%.15g",
               header="pitch_rad\troll_rad\tyaw_rad\tve\tvn\tvu\tlat_rad\tlon_rad\talt_m\ttime_s\tsegment_id", comments="")
    np.savetxt(directory / "gnss.tsv", gnss, delimiter="\t", fmt="%.15g",
               header="lat_rad\tlon_rad\talt_m\tve\tvn\tvu\ttime_s", comments="")
    np.savetxt(directory / "master.tsv", master, delimiter="\t", fmt="%.15g",
               header="pitch_rad\troll_rad\tyaw_rad\tve\tvn\tvu\tlat_rad\tlon_rad\talt_m\ttime_s", comments="")
    write_input_plot_notebook(directory)
