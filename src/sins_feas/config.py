from __future__ import annotations

import copy
from pathlib import Path
from typing import Any

import yaml

ENUMS = {
    "alignment": {"all_external": 1, "yaw_external": 2, "coarse": 3,
                  "coarse_fine": 4, "external_fine": 5, "transfer": 6},
    "imu_axes": {"fur": 1, "rfu": 2, "frd": 3, "ubr": 4, "dfr": 5},
    "fix": {"vp": 1, "avp": 2, "avped": 3, "adaptive": 4},
    "gnss_format": {"enu": 1, "ecef": 2, "pxyz_venu": 3, "blh_vxyz": 4},
    "trigger": {"external": 1, "internal": 2},
}


def load_config(path: str | Path) -> tuple[dict[str, Any], Path]:
    source = Path(path).resolve()
    with source.open(encoding="utf-8") as stream:
        cfg = yaml.safe_load(stream)
    if not isinstance(cfg, dict):
        raise TypeError("configuration root must be a mapping")
    if "study" in cfg and "experiment" not in cfg:
        raise ValueError("study configuration requires 'sins-feas study', not run/zero/monte-carlo")
    cfg = copy.deepcopy(cfg)
    cfg["_source"] = str(source)
    cfg["_base"] = str(source.parent)
    validate_config(cfg)
    return cfg, source


def validate_config(cfg: dict[str, Any]) -> None:
    for section in ("experiment", "sampling", "navigation", "acceptance"):
        if section not in cfg:
            raise ValueError(f"missing required section: {section}")
    sampling = cfg["sampling"]
    for key in ("imu_hz", "time_update_hz", "gnss_hz", "master_hz"):
        value = int(sampling[key])
        if value <= 0 or int(sampling["imu_hz"]) % value:
            raise ValueError(f"sampling.{key} must be a positive divisor of imu_hz")
    nav = cfg["navigation"]
    for field, enum_name in (("alignment", "alignment"), ("imu_axes", "imu_axes"),
                             ("fix", "fix"), ("gnss_format", "gnss_format"),
                             ("trigger", "trigger")):
        value = nav[field]
        if isinstance(value, str) and value not in ENUMS[enum_name]:
            raise ValueError(f"unsupported navigation.{field}: {value}")
    if "recorded_input" not in cfg and "trajectory" not in cfg:
        raise ValueError("one of trajectory or recorded_input is required")


def enum_value(group: str, value: str | int) -> int:
    return int(value) if isinstance(value, int) else ENUMS[group][value]


def resolve_path(cfg: dict[str, Any], value: str) -> Path:
    path = Path(value)
    return path.resolve() if path.is_absolute() else (Path(cfg["_base"]) / path).resolve()


def public_config(cfg: dict[str, Any]) -> dict[str, Any]:
    return {key: value for key, value in cfg.items() if not key.startswith("_")}
