"""Closed-loop evidence suite for all six alignment interfaces and two navigation modes."""

from __future__ import annotations

import csv
import hashlib
import json
import platform
import subprocess
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

import matplotlib
import numpy as np
import yaml

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from .config import ENUMS, enum_value
from .pipeline import PROJECT_ROOT, algorithm_hashes, build_driver
from .study_model import GeneratedInputs, generate_inputs, save_inputs
from .trajectory import RE, simulate_trajectory
from .truth_certification import certify_trajectory
from .truth_inspection import save_complete_truth

VERSION = "navigation-interface-v2"
ALIGNMENTS = tuple(ENUMS["alignment"])
NAVIGATION = {"sins": 3, "integrated": 4}
ERROR_CODES = {
    0: "INIT_FINISHED",
    1: "ALIGNMENT_PROCESSING",
    2: "PRE_LAUNCH_PROCESSING",
    3: "SINS_PROCESSING",
    4: "SINS_GNSS_PROCESSING",
    5: "SINS_GNSS_CONVERGENT",
    6: "SINS_GNSS_DIVERGENT",
    7: "MATRIX_SINGULAR",
    8: "GPS_SHORT_TERM_LOSS",
    9: "GPS_LONG_TERM_LOSS",
    10: "SINS_GPS_RESET",
    11: "PULSE_CYCLE_UNDER_FRE",
    12: "DATA_CYCLE_UNDER_FRE",
    13: "PULSE_DATA_CYCLE_UNDER_FRE",
    14: "PULSE_CYCLE_OVER_FRE",
    15: "DATA_CYCLE_OVER_FRE",
    16: "PULSE_DATA_CYCLE_OVER_FRE",
    17: "LCT_CYCLE_UNDER_FRE",
    18: "LCT_CYCLE_OVER_FRE",
    19: "SINS_RESET",
    255: "INI_FAILURE",
}
FAULT_CODES = frozenset(range(6, 20)) | {255}


def _dump(path: Path, value: Any) -> None:
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def load_navigation_interface_config(path: str | Path) -> tuple[dict[str, Any], Path]:
    source = Path(path).resolve()
    cfg = yaml.safe_load(source.read_text(encoding="utf-8"))
    required = {
        "suite",
        "sampling",
        "site",
        "durations",
        "trajectories",
        "alignment_modes",
        "navigation_modes",
        "navigation",
        "errors",
    }
    if not isinstance(cfg, dict) or required - set(cfg):
        raise ValueError(
            f"navigation interface configuration missing {sorted(required - set(cfg or {}))}"
        )
    if tuple(cfg["alignment_modes"]) != ALIGNMENTS:
        raise ValueError(f"alignment_modes must be {list(ALIGNMENTS)}")
    if tuple(cfg["navigation_modes"]) != tuple(NAVIGATION):
        raise ValueError("navigation_modes must be [sins, integrated]")
    hz = cfg["sampling"]["imu_hz"]
    for key in ("time_update_hz", "gnss_hz", "master_hz"):
        if hz % cfg["sampling"][key]:
            raise ValueError(f"sampling.{key} must divide imu_hz")
    if cfg["errors"] != {"enabled": False, "mounting_arcmin": [0, 0, 0]}:
        raise ValueError("the first interface suite requires every error and mounting angle off")
    if set(cfg["trajectories"]) != {*ALIGNMENTS, "navigation"}:
        raise ValueError("trajectories must contain one entry per alignment mode and navigation")
    allowed = {
        "uniform", "accelerate", "deaccelerate", "headup", "headdown",
        "turnleft", "turnright", "rollleft", "rollright", "climb", "descent",
    }
    for mode in ALIGNMENTS:
        spec = cfg["trajectories"][mode]
        if len(spec.get("expected_alignment_window_s", [])) != 2:
            raise ValueError(f"{mode} requires an expected alignment window")
        if any(segment["type"] not in allowed for segment in spec["alignment_segments"]):
            raise ValueError(f"{mode} uses a non-basic trajectory segment")
    return cfg, source


def resolved_matrix(cfg: dict[str, Any]) -> list[dict[str, Any]]:
    result = []
    for alignment in ALIGNMENTS:
        for navigation, command in NAVIGATION.items():
            result.append(
                {
                    "case_id": f"{alignment}/{navigation}",
                    "alignment_mode": alignment,
                    "alignment_enum": enum_value("alignment", alignment),
                    "alignment_trajectory": alignment,
                    "navigation_mode": navigation,
                    "post_alignment_command": command,
                    "expected_sequence": [
                        "ALIGNMENT_ONE",
                        "ALIGNMENT_END",
                        "SINS_THR" if command == 3 else "INAV_FOU",
                    ],
                    "durations_s": cfg["durations"],
                    "expected_alignment_window_samples": list(
                        expected_alignment_window(cfg, alignment)
                    ),
                }
            )
    return result


def _truth(cfg: dict[str, Any], kind: str) -> tuple[np.ndarray, np.ndarray, int]:
    hz = int(cfg["sampling"]["imu_hz"])
    spec = cfg["trajectories"][kind]
    alignment_segments = spec["alignment_segments"]
    navigation_segments = cfg["trajectories"]["navigation"]["segments"]
    generator_config = {
        "sampling": cfg["sampling"],
        "trajectory": {
            "initial": {
                "attitude_deg": [0, 0, 0],
                "velocity_enu_mps": spec["initial_velocity_enu_mps"],
                "latitude_deg": cfg["site"]["latitude_deg"],
                "longitude_deg": cfg["site"]["longitude_deg"],
                "altitude_m": cfg["site"]["altitude_m"],
            },
            "segments": [*alignment_segments, *navigation_segments],
        },
    }
    imu, truth, segment_ids = simulate_trajectory(generator_config)
    boundary_segment = len(alignment_segments)
    boundary = int(np.count_nonzero(segment_ids <= boundary_segment))
    expected = sum(round(float(segment["duration_s"]) * hz) for segment in alignment_segments)
    if boundary != expected:
        raise ValueError(
            f"{kind} alignment segments produce {boundary} samples, expected {expected}"
        )
    return imu, truth, boundary


def boundary_continuity(truth: np.ndarray, boundary: int, hz: int) -> dict[str, float]:
    """Report the actual one-sample state evolution across the alignment boundary."""
    before, after = truth[boundary - 1], truth[boundary]
    return {
        "dt_s": float(after[9] - before[9]),
        "attitude_step_rad": float(np.linalg.norm(after[:3] - before[:3])),
        "velocity_step_mps": float(np.linalg.norm(after[3:6] - before[3:6])),
        "position_step_rad_rad_m": float(np.linalg.norm(after[6:9] - before[6:9])),
        "implied_acceleration_mps2": float(np.linalg.norm(after[3:6] - before[3:6]) * hz),
    }


def expected_alignment_window(cfg: dict[str, Any], mode: str) -> tuple[int, int]:
    """Return the inclusive, 1-based sample window derived from algorithm timing."""
    low_s, high_s = cfg["trajectories"][mode]["expected_alignment_window_s"]
    hz = int(cfg["sampling"]["imu_hz"])
    return round(float(low_s) * hz), round(float(high_s) * hz)


def _plot_truth(directory: Path) -> None:
    avp = np.genfromtxt(directory / "truth_avp.tsv", delimiter="\t", names=True)
    imu = np.genfromtxt(directory / "truth_imu.tsv", delimiter="\t", names=True)
    for name, data, fields in (
        (
            "avp_overview.png",
            avp,
            ("pitch_rad", "roll_rad", "yaw_rad", "ve", "vn", "vu", "lat_rad", "lon_rad", "alt_m"),
        ),
        ("imu_overview.png", imu, ("dtheta_x", "dtheta_y", "dtheta_z", "dv_x", "dv_y", "dv_z")),
    ):
        fig, axes = plt.subplots(
            3, 3 if len(fields) == 9 else 2, figsize=(13, 9), constrained_layout=True
        )
        for axis, field in zip(axes.flat, fields):
            axis.plot(data["time_s"], data[field], linewidth=0.6)
            axis.set_title(field)
            axis.grid(alpha=0.25)
        fig.savefig(directory / name, dpi=160)
        plt.close(fig)


def _driver_text(
    cfg: dict[str, Any], case: dict[str, Any], directory: Path, generated: GeneratedInputs
) -> str:
    nav, sampling, durations = cfg["navigation"], cfg["sampling"], cfg["durations"]
    first = generated.truth_avp[0]
    values = {
        "imu_path": directory / "inputs/input_imu.tsv",
        "truth_path": directory / "inputs/truth_avp.tsv",
        "gnss_path": directory / "inputs/input_gnss.tsv",
        "master_path": directory / "inputs/input_master.tsv",
        "output_path": directory / "outputs/navigation.tsv",
        "call_trace_path": directory / "outputs/call_trace.tsv",
        "imu_hz": sampling["imu_hz"],
        "time_update_hz": sampling["time_update_hz"],
        "gnss_hz": sampling["gnss_hz"],
        "master_hz": sampling["master_hz"],
        "coarse_duration_s": durations["coarse_s"],
        "fine_duration_s": durations["fine_s"],
        "transfer_duration_s": durations["transfer_s"],
        "alignment": case["alignment_enum"],
        "imu_axes": enum_value("imu_axes", nav["imu_axes"]),
        "fix_mode": enum_value("fix", nav["fix"]),
        "gnss_format": enum_value("gnss_format", nav["gnss_format"]),
        "trigger": enum_value("trigger", nav["trigger"]),
        "receiver_lever_arm_m": nav["receiver_lever_arm_m"],
        "master_lever_arm_m": nav["master_lever_arm_m"],
        "avp0_att_rad": first[:3],
        "avp0_velocity_mps": first[3:6],
        "avp0_position": first[6:9],
        "origin_blh": first[6:9],
        "origin_azimuth_rad": 0,
        "imu_is_increment": 1,
        "post_alignment_phase": case["post_alignment_command"],
        "phase_schedule": "none",
        "gnss_delay_samples": 0,
        "master_delay_samples": 0,
        "require_health_columns": 1,
        "require_alignment_end": 1,
        "require_post_response_next": 1,
        "expected_samples": len(generated.truth_avp),
    }
    render = lambda value: (
        ",".join(str(float(x)) for x in value)
        if isinstance(value, (list, tuple, np.ndarray))
        else str(value)
    )
    return "\n".join(f"{key}={render(value)}" for key, value in values.items()) + "\n"


def _mapping(cfg: dict[str, Any]) -> dict[str, Any]:
    return {
        "imu": {
            "source": "input_imu.tsv",
            "columns": {
                "dtheta_x/y/z": "NAVI_INPUT.Imu.OmgXYZ * imu_hz",
                "dv_x/y/z": "NAVI_INPUT.Imu.AccXYZ * imu_hz",
            },
            "file_values": "increments",
            "call_values": "rates",
            "axis_order": "RFU",
        },
        "gnss": {
            "source": "input_gnss.tsv",
            "target": "NAVI_INPUT.Gnss",
            "update_period_samples": cfg["sampling"]["imu_hz"] // cfg["sampling"]["gnss_hz"],
        },
        "master": {
            "source": "input_master.tsv",
            "target": "NAVI_INPUT.master",
            "generated_for_all_cases": True,
            "update_period_samples": cfg["sampling"]["imu_hz"] // cfg["sampling"]["master_hz"],
        },
    }


def _analyse(case: dict[str, Any], directory: Path, hz: int) -> dict[str, Any]:
    nav = np.atleast_1d(
        np.genfromtxt(
            directory / "outputs/navigation.tsv",
            delimiter="\t",
            names=True,
            dtype=None,
            encoding="utf-8",
        )
    )
    truth = np.atleast_1d(
        np.genfromtxt(directory / "inputs/truth_avp.tsv", delimiter="\t", names=True)
    )
    truth_values = np.column_stack(
        [
            truth[field]
            for field in (
                "pitch_rad",
                "roll_rad",
                "yaw_rad",
                "ve",
                "vn",
                "vu",
                "lat_rad",
                "lon_rad",
                "alt_m",
                "time_s",
            )
        ]
    )
    trace = np.atleast_1d(
        np.genfromtxt(
            directory / "outputs/call_trace.tsv",
            delimiter="\t",
            names=True,
            dtype=None,
            encoding="utf-8",
        )
    )
    ends = np.flatnonzero(nav["phase"] == "alignment_end")
    if len(ends) == 0:
        raise ValueError("ALIGNMENT_END was not returned")
    end = int(ends[0])
    start = end + 1
    window = tuple(case["expected_alignment_window_samples"])
    expected_phase = case["navigation_mode"]
    if start >= len(nav) or int(nav["command_code"][start]) != case["post_alignment_command"]:
        raise ValueError("navigation command did not switch on the sample after ALIGNMENT_END")
    attitude_delta = (
        np.array([nav[x][end] for x in ("pitch_rad", "roll_rad", "yaw_rad")])
        - truth_values[end, :3]
    )
    angle = np.arctan2(np.sin(attitude_delta), np.cos(attitude_delta))
    endpoint = {
        "alignment_mode": case["alignment_mode"],
        "navigation_mode": expected_phase,
        "sample": end + 1,
        "time_s": float(nav["time_s"][end]),
        "command_code": int(nav["command_code"][end]),
        "phase_response": str(nav["phase"][end]),
        "error_code": int(nav["error_code"][end]),
        "algorithm_attitude_rad": [
            float(nav[x][end]) for x in ("pitch_rad", "roll_rad", "yaw_rad")
        ],
        "truth_attitude_rad": truth_values[end, :3].tolist(),
        "attitude_error_rad": angle.tolist(),
        "attitude_error_deg": np.degrees(angle).tolist(),
        "attitude_error_arcmin": (np.degrees(angle) * 60).tolist(),
        "algorithm_velocity_enu_mps": [float(nav[x][end]) for x in ("ve", "vn", "vu")],
        "truth_velocity_enu_mps": truth_values[end, 3:6].tolist(),
        "algorithm_position": [float(nav[x][end]) for x in ("lat_rad", "lon_rad", "alt_m")],
        "truth_position": truth_values[end, 6:9].tolist(),
        "imu_updates": int(trace["imu_data_flag"].sum()),
        "gnss_updates": int(trace["gnss_update_flag"].sum()),
        "master_updates": int(trace["master_update_flag"].sum()),
        "Inseb_rad_s": [float(nav[f"inseb_{axis}"][end]) for axis in "xyz"],
        "Insdb_m_s2": [float(nav[f"insdb_{axis}"][end]) for axis in "xyz"],
    }
    _dump(directory / "analysis/alignment_endpoint.json", endpoint)
    att = np.column_stack([nav[x][start:] for x in ("pitch_rad", "roll_rad", "yaw_rad")])
    att = np.arctan2(np.sin(att - truth_values[start:, :3]), np.cos(att - truth_values[start:, :3]))
    vel = np.column_stack([nav[x][start:] for x in ("ve", "vn", "vu")]) - truth_values[start:, 3:6]
    lat = truth_values[start:, 6]
    pos = np.empty_like(vel)
    pos[:, 0] = (nav["lon_rad"][start:] - truth_values[start:, 7]) * RE * np.cos(lat)
    pos[:, 1] = (nav["lat_rad"][start:] - truth_values[start:, 6]) * RE
    pos[:, 2] = nav["alt_m"][start:] - truth_values[start:, 8]
    error_columns = np.column_stack((np.degrees(att) * 60, vel, pos))
    elapsed = np.asarray(nav["time_s"][start:], dtype=float)
    attitude_slopes = [
        float(np.polyfit(elapsed, values, 1)[0]) if len(elapsed) > 1 else 0.0
        for values in att.T
    ]
    compensation = {
        "alignment_endpoint_Inseb_rad_s": endpoint["Inseb_rad_s"],
        "alignment_endpoint_Insdb_m_s2": endpoint["Insdb_m_s2"],
        "post_alignment_attitude_error_slope_rad_s": attitude_slopes,
        "negative_Inseb_rad_s": (-np.asarray(endpoint["Inseb_rad_s"])).tolist(),
        "slope_minus_negative_Inseb_rad_s": (
            np.asarray(attitude_slopes) + np.asarray(endpoint["Inseb_rad_s"])
        ).tolist(),
        "interpretation": (
            "The comparison is diagnostic only: body-frame bias feedback, Earth rotation and "
            "navigation-frame coupling prevent a component-wise identity in general."
        ),
    }
    _dump(directory / "analysis/internal_compensation.json", compensation)
    with (directory / "analysis/navigation_errors.tsv").open(
        "w", newline="", encoding="utf-8"
    ) as stream:
        writer = csv.writer(stream, delimiter="\t", lineterminator="\n")
        writer.writerow(
            (
                "time_s",
                "att_pitch_arcmin",
                "att_roll_arcmin",
                "att_yaw_arcmin",
                "vel_e_mps",
                "vel_n_mps",
                "vel_u_mps",
                "pos_e_m",
                "pos_n_m",
                "pos_u_m",
                "phase",
                "command_code",
                "error_code",
            )
        )
        for index, values in enumerate(error_columns, start=start):
            writer.writerow(
                (
                    f"{float(nav['time_s'][index]):.15g}",
                    *(f"{float(value):.15g}" for value in values),
                    str(nav["phase"][index]),
                    int(nav["command_code"][index]),
                    int(nav["error_code"][index]),
                )
            )
    labels = (
        ("attitude_errors.png", np.degrees(att) * 60, "arcmin"),
        ("velocity_errors.png", vel, "m/s"),
        ("position_errors.png", pos, "m"),
    )
    for filename, values, unit in labels:
        fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True, constrained_layout=True)
        for axis, values_i, axis_name in zip(axes, values.T, "ENU"):
            axis.plot(nav["time_s"][start:], values_i, linewidth=0.65)
            axis.set_ylabel(f"{axis_name} ({unit})")
            axis.grid(alpha=0.25)
        fig.savefig(directory / "analysis" / filename, dpi=160)
        plt.close(fig)
    fig, axes = plt.subplots(3, 3, figsize=(13, 10), sharex=True, constrained_layout=True)
    for axis, values_i, title in zip(
        axes.flat,
        np.column_stack((np.degrees(att) * 60, vel, pos)).T,
        (
            "pitch arcmin",
            "roll arcmin",
            "yaw arcmin",
            "ve m/s",
            "vn m/s",
            "vu m/s",
            "east m",
            "north m",
            "up m",
        ),
    ):
        axis.plot(nav["time_s"][start:], values_i, linewidth=0.55)
        axis.set_title(title)
        axis.grid(alpha=0.2)
    fig.savefig(directory / "analysis/avp_errors_9panel.png", dpi=160)
    plt.close(fig)
    fig, axis = plt.subplots(figsize=(8, 5), constrained_layout=True)
    x = np.arange(3)
    axis.bar(x - 0.18, np.degrees(truth_values[end, :3]), 0.36, label="truth")
    axis.bar(
        x + 0.18, np.degrees(np.array(endpoint["algorithm_attitude_rad"])), 0.36, label="algorithm"
    )
    axis.set_xticks(x, ("pitch", "roll", "yaw"))
    axis.set_ylabel("deg")
    axis.legend()
    fig.savefig(directory / "analysis/alignment_attitude_comparison.png", dpi=160)
    plt.close(fig)
    expected_after = "sins" if case["navigation_mode"] == "sins" else "integrated"
    unexpected = [
        int(index + 1)
        for index in range(start, len(trace))
        if str(trace["phase_response"][index]) != expected_after
    ]
    codes, counts = np.unique(trace["error_code"], return_counts=True)
    fault_samples = [
        int(index + 1) for index, code in enumerate(trace["error_code"]) if int(code) in FAULT_CODES
    ]
    audit = {
        "algorithm_initializations": 1,
        "imu_calls": len(trace),
        "expected_samples": len(truth),
        "all_input_consumed": len(trace) == len(truth),
        "gnss_updates": endpoint["gnss_updates"],
        "gnss_update_samples": (np.flatnonzero(trace["gnss_update_flag"]) + 1).tolist(),
        "master_updates": endpoint["master_updates"],
        "master_update_samples": (np.flatnonzero(trace["master_update_flag"]) + 1).tolist(),
        "alignment_end": {"sample": end + 1, "time_s": float(nav["time_s"][end])},
        "expected_alignment_window_samples": list(window),
        "alignment_end_in_expected_window": window[0] <= end + 1 <= window[1],
        "navigation_start": {"sample": start + 1, "time_s": float(nav["time_s"][start])},
        "navigation_end": {"sample": len(nav), "time_s": float(nav["time_s"][-1])},
        "command_response_sequence": [
            {
                "sample": int(index + 1),
                "command_code": int(trace["command_code"][index]),
                "response": str(trace["phase_response"][index]),
            }
            for index in range(len(trace))
            if index == 0
            or trace["command_code"][index] != trace["command_code"][index - 1]
            or trace["phase_response"][index] != trace["phase_response"][index - 1]
        ],
        "unexpected_responses": unexpected,
        "error_code_counts": {
            f"{int(code)}:{ERROR_CODES.get(int(code), 'UNKNOWN')}": int(count)
            for code, count in zip(codes, counts)
        },
        "fault_code_samples": fault_samples,
        "fault_free": not fault_samples,
        "timeline_consistent": bool(
            len(nav) == len(trace) == len(truth)
            and np.allclose(nav["time_s"], trace["time_s"], rtol=0, atol=1e-10)
            and np.allclose(nav["time_s"], truth_values[:, 9], rtol=0, atol=1e-10)
        ),
    }
    _dump(directory / "call_audit.json", audit)
    _dump(
        directory / "phase_transitions.json",
        {"alignment_end": audit["alignment_end"], "navigation_start": audit["navigation_start"]},
    )
    return endpoint


def _schema() -> dict[str, Any]:
    return {
        "version": VERSION,
        "conventions": {
            "attitude": "pitch,roll,yaw radians",
            "velocity": "ENU m/s",
            "position": "lat(rad),lon(rad),alt(m)",
            "imu_file": "per-sample increments",
            "imu_call": "RFU rates",
        },
        "error_codes": {str(code): name for code, name in ERROR_CODES.items()},
        "fault_codes": sorted(FAULT_CODES),
        "tables": {
            "truth_avp.tsv": [
                "pitch_rad",
                "roll_rad",
                "yaw_rad",
                "ve",
                "vn",
                "vu",
                "lat_rad",
                "lon_rad",
                "alt_m",
                "time_s",
            ],
            "call_trace.tsv": "one row per main_navigation call",
            "navigation_errors.tsv": "post-alignment samples only",
        },
    }


def _hashes(root: Path) -> dict[str, str]:
    included = (
        "suite_config.yaml",
        "resolved_matrix.json",
        "interface_schema.json",
        "driver.conf",
        "input_imu.tsv",
        "input_gnss.tsv",
        "input_master.tsv",
        "call_trace.tsv",
        "navigation.tsv",
    )
    result = {}
    for path in sorted(p for p in root.rglob("*") if p.is_file() and p.name in included):
        result[str(path.relative_to(root))] = hashlib.sha256(path.read_bytes()).hexdigest()
    return result


def validate_navigation_interface(root: Path, matrix: list[dict[str, Any]]) -> dict[str, Any]:
    """Validate evidence shape and interface contracts, deliberately excluding accuracy."""
    from .study_contract import NAVIGATION_INTERFACE_FILES

    errors = []
    for case in matrix:
        directory = root / "cases" / case["case_id"]
        for relative in NAVIGATION_INTERFACE_FILES:
            if not (directory / relative).is_file():
                errors.append({"path": f"cases/{case['case_id']}/{relative}", "reason": "missing"})
        inputs = directory / "inputs"
        for name in ("truth_avp.tsv", "truth_imu.tsv", "truth_gnss.tsv", "truth_master.tsv"):
            path = inputs / name
            if not path.is_symlink():
                errors.append({"path": str(path.relative_to(root)), "reason": "not a symlink"})
        try:
            imu = np.loadtxt(inputs / "input_imu.tsv", delimiter="\t", skiprows=1, ndmin=2)
            trace = np.genfromtxt(directory / "outputs/call_trace.tsv", delimiter="\t", names=True)
            nav = np.genfromtxt(
                directory / "outputs/navigation.tsv",
                delimiter="\t",
                names=True,
                dtype=None,
                encoding="utf-8",
            )
            trace = np.atleast_1d(trace)
            nav = np.atleast_1d(nav)
            if not (len(imu) == len(trace) == len(nav)):
                raise ValueError("input, call trace and output row counts differ")
            driver_values = dict(
                line.split("=", 1)
                for line in (directory / "driver.conf").read_text(encoding="utf-8").splitlines()
            )
            hz = float(driver_values["imu_hz"])
            rates = np.column_stack(
                [
                    trace[name]
                    for name in (
                        "imu_omg_x",
                        "imu_omg_y",
                        "imu_omg_z",
                        "imu_acc_x",
                        "imu_acc_y",
                        "imu_acc_z",
                    )
                ]
            )
            if not np.allclose(rates, imu[:, :6] * hz, rtol=0, atol=1e-10):
                raise ValueError("IMU increment-to-rate mapping differs or was applied twice")
            end = np.flatnonzero(nav["phase"] == "alignment_end")
            if len(end) == 0 or end[0] + 1 >= len(nav):
                raise ValueError("missing usable ALIGNMENT_END")
            if int(nav["command_code"][end[0] + 1]) != case["post_alignment_command"]:
                raise ValueError("post-alignment command did not switch on the next sample")
            if np.any(nav["command_code"][: end[0] + 1] != 1):
                raise ValueError("alignment command changed before ALIGNMENT_END")
            fault_indices = [
                int(index + 1)
                for index, code in enumerate(nav["error_code"])
                if int(code) in FAULT_CODES
            ]
            if fault_indices:
                raise ValueError(f"algorithm fault codes at samples {fault_indices[:20]}")
            truth = np.loadtxt(inputs / "truth_avp.tsv", delimiter="\t", skiprows=1, ndmin=2)
            metadata = json.loads(
                (root / "truth" / case["alignment_trajectory"] / "metadata.json").read_text(
                    encoding="utf-8"
                )
            )
            audit = json.loads((directory / "call_audit.json").read_text(encoding="utf-8"))
            if audit["algorithm_initializations"] != 1:
                raise ValueError("algorithm was not initialized exactly once")
            if not audit["all_input_consumed"]:
                raise ValueError("input was not fully consumed")
            if not audit["timeline_consistent"]:
                raise ValueError("input, output and truth timestamps are not aligned")
            if audit["unexpected_responses"]:
                raise ValueError(
                    f"unexpected post-alignment responses: {audit['unexpected_responses'][:20]}"
                )
            if not audit["alignment_end_in_expected_window"]:
                raise ValueError(
                    "ALIGNMENT_END outside derived window: "
                    f"{audit['alignment_end']} vs {audit['expected_alignment_window_samples']}"
                )
            boundary = int(metadata["alignment_samples"])
            continuity = boundary_continuity(truth, boundary, int(hz))
            if continuity["implied_acceleration_mps2"] > 3.0 + 1e-9:
                raise ValueError(f"trajectory boundary velocity discontinuity: {continuity}")
            if continuity["attitude_step_rad"] > np.radians(2.0) / hz + 1e-12:
                raise ValueError(f"trajectory boundary attitude discontinuity: {continuity}")
        except (ValueError, OSError, IndexError) as exc:
            errors.append({"path": f"cases/{case['case_id']}", "reason": str(exc)})
    for alignment in ALIGNMENTS:
        branches = [root / "cases" / alignment / mode / "inputs" for mode in NAVIGATION]
        for name in ("input_imu.tsv", "input_gnss.tsv", "input_master.tsv"):
            try:
                payloads = [(directory / name).read_bytes() for directory in branches]
                if payloads[0] != payloads[1]:
                    raise ValueError(f"navigation branches do not share identical {name}")
            except (ValueError, OSError) as exc:
                errors.append({"path": f"cases/{alignment}", "reason": str(exc)})
        for name in ("truth_avp.tsv", "truth_imu.tsv", "truth_gnss.tsv", "truth_master.tsv"):
            try:
                targets = [(directory / name).resolve() for directory in branches]
                if targets[0] != targets[1]:
                    raise ValueError(f"navigation branches do not reference the same {name}")
            except (ValueError, OSError) as exc:
                errors.append({"path": f"cases/{alignment}", "reason": str(exc)})
    return {
        "passed": not errors,
        "scope": "evidence completeness and call contract only",
        "accuracy_judged": False,
        "case_count": len(matrix),
        "errors": errors,
    }


def _readmes(root: Path, matrix: list[dict[str, Any]]) -> None:
    (root / "README.md").write_text(
        "# 六种初始对准与导航接口闭环测试集\n\n"
        "本证据包含六种对准 × SINS/组合导航共 12 个零误差、零安装角工况。姿态顺序为"
        " pitch/roll/yaw，速度为 ENU，位置为纬度弧度/经度弧度/高度米。程序只验证数据、"
        "时间轴和调用契约；曲线数值必须人工复核。\n",
        encoding="utf-8",
    )
    (root / "truth/README.md").write_text(
        "# 模式真值\n\n六种对准各自一次性生成完整连续轨迹；对应两个导航分支共享。\n",
        encoding="utf-8",
    )
    (root / "cases/README.md").write_text(
        "# 工况\n\n每种对准含 sins 与 integrated 两个分支。\n", encoding="utf-8"
    )
    for case in matrix:
        parent = root / "cases" / case["alignment_mode"]
        parent.mkdir(parents=True, exist_ok=True)
        (parent / "README.md").write_text(
            f"# {case['alignment_mode']}\n\n两个导航分支共享该模式的同一条完整真值。\n",
            encoding="utf-8",
        )
    (root / "review/README.md").write_text(
        "# 人工复核\n\n只编辑 manual_review.yaml。\n", encoding="utf-8"
    )


def verify_navigation_interface(config_path: str | Path) -> Path:
    cfg, source = load_navigation_interface_config(config_path)
    stamp = datetime.now(UTC).strftime("%Y%m%dT%H%M%S.%fZ")
    root = PROJECT_ROOT / cfg["suite"]["output_root"] / f"navigation_interface_{stamp}"
    root.mkdir(parents=True, exist_ok=False)
    (root / "truth").mkdir()
    (root / "cases").mkdir()
    (root / "review").mkdir()
    (root / "suite_config.yaml").write_bytes(source.read_bytes())
    matrix = resolved_matrix(cfg)
    _dump(root / "resolved_matrix.json", matrix)
    _dump(root / "interface_schema.json", _schema())
    _dump(
        root / "run_status.json",
        {
            "execution_status": "running",
            "evidence_status": "incomplete",
            "manual_review_status": "pending",
        },
    )
    _readmes(root, matrix)
    truths = {}
    certifications = {}
    static_config = {
        "sampling": cfg["sampling"],
        "trajectory": {
            "initial": {
                "attitude_deg": [0, 0, 0],
                "velocity_enu_mps": [0, 0, 0],
                "latitude_deg": cfg["site"]["latitude_deg"],
                "longitude_deg": cfg["site"]["longitude_deg"],
                "altitude_m": cfg["site"]["altitude_m"],
            },
            "segments": [{"type": "uniform", "duration_s": 300}],
        },
    }
    certifications["static_300s"] = certify_trajectory(static_config)
    if not certifications["static_300s"]["passed"]:
        raise RuntimeError(
            f"300 s static truth certification failed: {certifications['static_300s']}"
        )
    for kind in ALIGNMENTS:
        spec = cfg["trajectories"][kind]
        certification_config = {
            "sampling": cfg["sampling"],
            "trajectory": {
                "initial": {
                    "attitude_deg": [0, 0, 0],
                    "velocity_enu_mps": spec["initial_velocity_enu_mps"],
                    "latitude_deg": cfg["site"]["latitude_deg"],
                    "longitude_deg": cfg["site"]["longitude_deg"],
                    "altitude_m": cfg["site"]["altitude_m"],
                },
                "segments": [
                    *spec["alignment_segments"],
                    *cfg["trajectories"]["navigation"]["segments"],
                ],
            },
        }
        certification = certify_trajectory(certification_config)
        certifications[kind] = certification
        if not certification["passed"]:
            raise RuntimeError(f"{kind} truth certification failed: {certification}")
        imu, avp, boundary = _truth(cfg, kind)
        directory = root / "truth" / kind
        save_complete_truth(directory, cfg, kind, imu, avp, boundary)
        _dump(directory / "formula_certification.json", certification)
        metadata_path = directory / "metadata.json"
        metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
        metadata.update(
            {
                "trajectory_name": kind,
                "alignment_sample_range_1_based": [1, boundary],
                "navigation_sample_range_1_based": [boundary + 1, len(avp)],
                "nominal_alignment_end_s": float(avp[boundary - 1, 9]),
                "sample_count": len(avp),
                "time_range_s": [float(avp[0, 9]), float(avp[-1, 9])],
                "units": {
                    "attitude": "rad",
                    "velocity": "m/s",
                    "position": "rad,rad,m",
                    "imu": "rad increment,m/s increment",
                },
                "coordinates": {
                    "attitude_order": "pitch,roll,yaw",
                    "velocity": "ENU",
                    "imu_axes": "RFU",
                },
                "generator": "sins_feas.trajectory.simulate_trajectory",
                "generator_calls": 1,
                "initial_avp_assignments": 1,
                "alignment_segments": cfg["trajectories"][kind]["alignment_segments"],
                "navigation_segments": cfg["trajectories"]["navigation"]["segments"],
                "boundary_continuity": boundary_continuity(
                    avp, boundary, int(cfg["sampling"]["imu_hz"])
                ),
            }
        )
        _dump(metadata_path, metadata)
        _plot_truth(directory)
        (directory / "README.md").write_text(
            f"# {kind}\n\n该对准模式的完整全局时间轴真值；两个导航分支共享。\n",
            encoding="utf-8",
        )
        truths[kind] = (imu, avp)
    _dump(
        root / "truth_certification.json",
        {"passed": all(item["passed"] for item in certifications.values()),
         "trajectories": certifications},
    )
    _dump(
        root / "model_difference_budget.json",
        {
            "scope": "theoretical model inventory; not a fitted correction",
            "psins_truth": {
                "ellipsoid": {"Re_m": 6378137.0, "flattening": 1 / 298.257222101},
                "earth_rate_rad_s": 7.292115e-5,
                "gravity": "PSINS earth.m latitude/height formula",
                "coning": "previous-sample 1/12 inverse compensation",
                "sculling": "current angular increment 1/2 inverse compensation",
            },
            "cpp_navigation": {
                "source": "cpp/navi_algorithm.cpp (unaltered)",
                "differences_must_be_interpreted_with": [
                    "Earth and gravity constants/formulas", "mechanization update ordering",
                    "coning/sculling approximation", "alignment-estimated Inseb/Insdb",
                ],
            },
            "cumulative_bound_method": (
                "Integrate the per-sample model acceleration/rate difference over the actual "
                "case duration; internal_compensation.json separately exposes sustained slopes."
            ),
        },
    )
    driver = build_driver()
    endpoints = []
    started = datetime.now(UTC)
    before = algorithm_hashes()
    try:
        for case in matrix:
            directory = root / "cases" / case["case_id"]
            (directory / "outputs").mkdir(parents=True)
            (directory / "analysis").mkdir()
            imu, avp = truths[case["alignment_trajectory"]]
            compat = {
                "sampling": cfg["sampling"],
                "errors": {},
                "gnss_health": {
                    "baseline": {"h_dop": 1, "v_dop": 1, "p_dop": 1, "satellites": 8},
                    "events": [],
                },
                "transfer_alignment": {"mounting_arcmin": [0, 0, 0]},
            }
            generated = generate_inputs(imu, avp, compat, 0, "zero", use_inertial=False)
            save_inputs(
                directory / "inputs", generated, root / "truth" / case["alignment_trajectory"]
            )
            _dump(directory / "resolved_case.json", case)
            (directory / "config_snapshot.yaml").write_text(
                yaml.safe_dump({"suite": cfg, "case": case}, allow_unicode=True, sort_keys=False),
                encoding="utf-8",
            )
            _dump(directory / "input_mapping.json", _mapping(cfg))
            (directory / "driver.conf").write_text(
                _driver_text(cfg, case, directory, generated), encoding="utf-8"
            )
            manifest = {
                "schema_version": VERSION,
                "case": case,
                "algorithm_hashes": before,
                "started_utc": datetime.now(UTC).isoformat(),
                "execution_status": "running",
            }
            _dump(directory / "manifest.json", manifest)
            process = subprocess.run(
                [str(driver), str(directory / "driver.conf")],
                capture_output=True,
                text=True,
                check=False,
            )
            (directory / "run.log").write_text(process.stdout + process.stderr, encoding="utf-8")
            if process.returncode:
                raise RuntimeError(
                    f"{case['case_id']} driver exit {process.returncode}: {process.stderr}"
                )
            endpoints.append(_analyse(case, directory, int(cfg["sampling"]["imu_hz"])))
            audit = json.loads((directory / "call_audit.json").read_text(encoding="utf-8"))
            manifest.update(
                execution_status="completed",
                interface_health="normal" if audit["fault_free"] else "fault",
                fault_code_samples=audit["fault_code_samples"],
                unexpected_response_samples=audit["unexpected_responses"],
                finished_utc=datetime.now(UTC).isoformat(),
            )
            _dump(directory / "manifest.json", manifest)
            (directory / "README.md").write_text(
                f"# {case['case_id']}\n\n零误差闭环；程序不作导航精度判定，查看 analysis/ 图表。\n",
                encoding="utf-8",
            )
        if algorithm_hashes() != before:
            raise RuntimeError("algorithm sources changed during suite")
    except Exception as exc:
        _dump(
            root / "run_status.json",
            {
                "execution_status": "failed",
                "evidence_status": "incomplete",
                "manual_review_status": "pending",
                "reason": str(exc),
            },
        )
        raise
    with (root / "review/alignment_endpoints.csv").open(
        "w", newline="", encoding="utf-8"
    ) as stream:
        writer = csv.writer(stream)
        writer.writerow(
            (
                "alignment_mode",
                "navigation_mode",
                "sample",
                "time_s",
                "pitch_arcmin",
                "roll_arcmin",
                "yaw_arcmin",
            )
        )
        for row in endpoints:
            writer.writerow(
                (
                    row["alignment_mode"],
                    row["navigation_mode"],
                    row["sample"],
                    row["time_s"],
                    *row["attitude_error_arcmin"],
                )
            )
    with (root / "review/phase_transition_summary.csv").open(
        "w", newline="", encoding="utf-8"
    ) as stream:
        writer = csv.writer(stream)
        writer.writerow(
            (
                "alignment_mode",
                "navigation_mode",
                "alignment_end_sample",
                "alignment_end_time_s",
                "navigation_start_sample",
            )
        )
        for row in endpoints:
            writer.writerow(
                (
                    row["alignment_mode"],
                    row["navigation_mode"],
                    row["sample"],
                    row["time_s"],
                    row["sample"] + 1,
                )
            )
    all_external_slopes = []
    for case in matrix:
        if case["alignment_mode"] == "all_external":
            diagnostic = json.loads(
                (root / "cases" / case["case_id"] / "analysis/internal_compensation.json")
                .read_text(encoding="utf-8")
            )
            all_external_slopes.append(
                {
                    "case_id": case["case_id"],
                    "slope_rad_s": diagnostic["post_alignment_attitude_error_slope_rad_s"],
                }
            )
    slope_limit = 1e-8
    unexplained = [
        row for row in all_external_slopes if max(abs(value) for value in row["slope_rad_s"])
        > slope_limit
    ]
    _dump(
        root / "algorithm_health.json",
        {
            "passed": not unexplained,
            "scope": "all_external zero-error sustained attitude-slope screen",
            "slope_limit_rad_s": slope_limit,
            "cases": all_external_slopes,
            "unexplained_sustained_slope": unexplained,
            "effect_on_interface_validation": "none; engineering accuracy is a separate conclusion",
        },
    )
    manual = {
        case["case_id"]: {
            "status": "pending",
            "reviewer": None,
            "reviewed_at": None,
            "conclusion": None,
            "notes": None,
        }
        for case in matrix
    }
    (root / "review/manual_review.yaml").write_text(
        yaml.safe_dump(manual, allow_unicode=True, sort_keys=False), encoding="utf-8"
    )
    lines = [
        "# 人工复核汇总",
        "",
        "| 工况 | 完成 | ALIGNMENT_END | 时间(s) | 姿态差(arcmin) | 状态 |",
        "| --- | --- | --- | ---: | --- | --- |",
    ]
    for row in endpoints:
        case_id = f"{row['alignment_mode']}/{row['navigation_mode']}"
        links = f"[数据](../cases/{case_id}/analysis/navigation_errors.tsv) / [图](../cases/{case_id}/analysis/avp_errors_9panel.png)"
        lines.append(
            f"| {case_id} | yes | yes | {row['time_s']:.6g} | "
            f"{', '.join(f'{x:.6g}' for x in row['attitude_error_arcmin'])}; {links} | pending |"
        )
    (root / "review/review_summary.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    _dump(
        root / "run_metadata.json",
        {
            "schema_version": VERSION,
            "started_utc": started.isoformat(),
            "finished_utc": datetime.now(UTC).isoformat(),
            "platform": platform.platform(),
            "python": platform.python_version(),
            "algorithm_hashes": before,
            "driver": str(driver),
            "git_status": subprocess.run(
                ["git", "status", "--short"],
                cwd=PROJECT_ROOT,
                capture_output=True,
                text=True,
                check=False,
            ).stdout.splitlines(),
        },
    )
    validation = validate_navigation_interface(root, matrix)
    validation["truth_sets"] = sorted(truths)
    _dump(root / "validation.json", validation)
    if not validation["passed"]:
        _dump(
            root / "run_status.json",
            {
                "execution_status": "completed",
                "evidence_status": "incomplete",
                "manual_review_status": "pending",
            },
        )
        raise RuntimeError(
            f"navigation interface evidence validation failed: {validation['errors']}"
        )
    _dump(root / "evidence_hashes.json", _hashes(root))
    _dump(
        root / "run_status.json",
        {
            "execution_status": "completed",
            "evidence_status": "complete",
            "manual_review_status": "pending",
        },
    )
    return root
