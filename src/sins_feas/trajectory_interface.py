"""Configuration-driven interface to the literal PSINS trajectory translation."""

from __future__ import annotations

import csv
import hashlib
import json
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from .pipeline import PROJECT_ROOT
from .trajectory import expand_segments, simulate_trajectory

VERSION = "psins-trajectory-v1"
SIMPLE_SEGMENTS = {
    "uniform",
    "accelerate",
    "deaccelerate",
    "headup",
    "headdown",
    "turnleft",
    "turnright",
    "rollleft",
    "rollright",
}
COMPOUND_SEGMENTS = {"static", "coturnleft", "coturnright", "8turn", "sturn", "climb", "descent"}
SEGMENT_TYPES = SIMPLE_SEGMENTS | COMPOUND_SEGMENTS | {"user"}


def _finite_scalar(value: Any, field: str, *, positive: bool = False) -> float:
    number = float(value)
    if not np.isfinite(number) or (positive and number <= 0):
        qualifier = "positive finite" if positive else "finite"
        raise ValueError(f"{field} must be {qualifier}")
    return number


def _vector(value: Any, field: str) -> np.ndarray:
    result = np.asarray(value, dtype=float)
    if result.shape != (3,) or not np.isfinite(result).all():
        raise ValueError(f"{field} must contain three finite values")
    return result


def _validate_segment(segment: dict[str, Any], index: int) -> None:
    prefix = f"trajectory.segments[{index}]"
    if not isinstance(segment, dict) or "type" not in segment:
        raise ValueError(f"{prefix} must be a mapping with type")
    kind = str(segment["type"]).lower()
    if kind not in SEGMENT_TYPES:
        raise ValueError(f"{prefix}.type is unsupported: {kind}")
    if kind not in {"8turn", "sturn"}:
        _finite_scalar(segment.get("duration_s"), f"{prefix}.duration_s", positive=True)
    if kind in {
        "headup",
        "headdown",
        "turnleft",
        "turnright",
        "rollleft",
        "rollright",
        "coturnleft",
        "coturnright",
        "8turn",
        "sturn",
        "climb",
        "descent",
    }:
        _finite_scalar(segment.get("rate_dps"), f"{prefix}.rate_dps", positive=True)
    if kind in {"accelerate", "deaccelerate"}:
        _finite_scalar(
            segment.get("acceleration_mps2"), f"{prefix}.acceleration_mps2", positive=True
        )
    if kind == "static":
        _finite_scalar(
            segment.get("deceleration_mps2"), f"{prefix}.deceleration_mps2", positive=True
        )
    if kind in {"coturnleft", "coturnright", "8turn", "sturn"}:
        _finite_scalar(segment.get("transition_s"), f"{prefix}.transition_s", positive=True)
    if kind in {"climb", "descent"}:
        uniform = _finite_scalar(segment.get("uniform_s", 0), f"{prefix}.uniform_s")
        if uniform < 0:
            raise ValueError(f"{prefix}.uniform_s must be non-negative")
    if kind == "user":
        _vector(segment.get("rate_dps"), f"{prefix}.rate_dps")
        _vector(segment.get("acceleration_mps2"), f"{prefix}.acceleration_mps2")


def load_trajectory_config(path: str | Path) -> tuple[dict[str, Any], Path]:
    source = Path(path).resolve()
    cfg = yaml.safe_load(source.read_text(encoding="utf-8"))
    required = {"version", "output", "sampling", "trajectory"}
    if not isinstance(cfg, dict) or set(cfg) != required:
        raise ValueError(f"trajectory configuration must contain exactly {sorted(required)}")
    if cfg["version"] != VERSION:
        raise ValueError(f"trajectory configuration version must be {VERSION}")
    output = cfg["output"]
    if not isinstance(output, dict) or set(output) != {"name", "root"}:
        raise ValueError("output must contain exactly name and root")
    if not str(output["name"]).strip() or not str(output["root"]).strip():
        raise ValueError("output.name and output.root must be non-empty")
    sampling = cfg["sampling"]
    if not isinstance(sampling, dict) or set(sampling) != {"imu_hz"}:
        raise ValueError("sampling must contain exactly imu_hz")
    hz = int(sampling["imu_hz"])
    if hz <= 0 or float(sampling["imu_hz"]) != hz:
        raise ValueError("sampling.imu_hz must be a positive integer")
    trajectory = cfg["trajectory"]
    if not isinstance(trajectory, dict) or set(trajectory) != {"initial", "segments"}:
        raise ValueError("trajectory must contain exactly initial and segments")
    initial = trajectory["initial"]
    initial_fields = {
        "attitude_deg",
        "velocity_enu_mps",
        "latitude_deg",
        "longitude_deg",
        "altitude_m",
    }
    if not isinstance(initial, dict) or set(initial) != initial_fields:
        raise ValueError(f"trajectory.initial must contain exactly {sorted(initial_fields)}")
    _vector(initial["attitude_deg"], "trajectory.initial.attitude_deg")
    _vector(initial["velocity_enu_mps"], "trajectory.initial.velocity_enu_mps")
    latitude = _finite_scalar(initial["latitude_deg"], "trajectory.initial.latitude_deg")
    _finite_scalar(initial["longitude_deg"], "trajectory.initial.longitude_deg")
    _finite_scalar(initial["altitude_m"], "trajectory.initial.altitude_m")
    if not -90 < latitude < 90:
        raise ValueError("trajectory.initial.latitude_deg must be strictly between -90 and 90")
    segments = trajectory["segments"]
    if not isinstance(segments, list) or not segments:
        raise ValueError("trajectory.segments must be a non-empty list")
    for index, segment in enumerate(segments):
        _validate_segment(segment, index)
    expanded = expand_segments(segments, float(np.linalg.norm(initial["velocity_enu_mps"])))
    if not expanded or sum(round(item.duration * hz) for item in expanded) <= 0:
        raise ValueError("expanded PSINS trajectory must contain at least one sample")
    return cfg, source


def _save_table(path: Path, data: np.ndarray, header: str) -> None:
    np.savetxt(path, data, delimiter="\t", fmt="%.15g", header=header, comments="")


def generate_trajectory(config_path: str | Path, output: str | Path | None = None) -> Path:
    cfg, source = load_trajectory_config(config_path)
    if output is None:
        stamp = datetime.now(UTC).strftime("%Y%m%dT%H%M%S.%fZ")
        root = Path(cfg["output"]["root"])
        if not root.is_absolute():
            root = PROJECT_ROOT / root
        destination = root / f"{cfg['output']['name']}_{stamp}"
    else:
        destination = Path(output).resolve()
    destination.mkdir(parents=True, exist_ok=False)
    imu, avp, segment_ids = simulate_trajectory(cfg)
    _save_table(
        destination / "truth_avp.tsv",
        avp,
        "pitch_rad\troll_rad\tyaw_rad\tve\tvn\tvu\tlat_rad\tlon_rad\talt_m\ttime_s",
    )
    _save_table(
        destination / "truth_imu.tsv",
        imu,
        "dtheta_x\tdtheta_y\tdtheta_z\tdv_x\tdv_y\tdv_z\ttime_s",
    )
    _save_table(destination / "segment_ids.tsv", segment_ids[:, None], "segment_id")
    expanded = expand_segments(
        cfg["trajectory"]["segments"],
        float(np.linalg.norm(cfg["trajectory"]["initial"]["velocity_enu_mps"])),
    )
    with (destination / "expanded_wat.tsv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream, delimiter="\t")
        writer.writerow(
            [
                "segment_id",
                "kind",
                "duration_s",
                "initial_speed_mps",
                "wt_x_rad_s",
                "wt_y_rad_s",
                "wt_z_rad_s",
                "at_x_m_s2",
                "at_y_m_s2",
                "at_z_m_s2",
            ]
        )
        for index, segment in enumerate(expanded, start=1):
            writer.writerow([index, segment.kind, *segment.wat])
    snapshot = yaml.safe_dump(cfg, allow_unicode=True, sort_keys=False)
    (destination / "trajectory_config.yaml").write_text(snapshot, encoding="utf-8")
    hashes = {
        name: hashlib.sha256((destination / name).read_bytes()).hexdigest()
        for name in ("truth_avp.tsv", "truth_imu.tsv", "segment_ids.tsv", "expanded_wat.tsv")
    }
    metadata = {
        "version": VERSION,
        "source_config": str(source),
        "reference": "PSINS trjsegment.m + trjsimu.m literal translation",
        "sample_count": len(avp),
        "expanded_segment_count": len(expanded),
        "start_time_s": float(avp[0, 9]),
        "end_time_s": float(avp[-1, 9]),
        "sha256": hashes,
    }
    (destination / "metadata.json").write_text(
        json.dumps(metadata, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    return destination
