"""Strict simulation-config-v2 loading and generation semantics."""

from __future__ import annotations

import json
import math
import re
from pathlib import Path
from typing import Any

import yaml
from jsonschema import Draft202012Validator
from yaml.tokens import AliasToken, AnchorToken, TagToken

from .trajectory import expand_segments

SCHEMA_PATH = Path(__file__).resolve().parents[2] / "schemas/simulation.schema.json"
SCHEMA = json.loads(SCHEMA_PATH.read_text(encoding="utf-8"))
VALIDATOR = Draft202012Validator(SCHEMA)


class StrictLoader(yaml.SafeLoader):
    """Keep YAML source ambiguity visible before Schema validation."""


def _boolean(loader: StrictLoader, node: yaml.Node) -> bool:
    if node.value not in {"true", "false"}:
        raise ValueError("boolean must be lowercase true/false")
    return node.value == "true"


StrictLoader.add_constructor("tag:yaml.org,2002:bool", _boolean)
StrictLoader.add_implicit_resolver(
    "tag:yaml.org,2002:bool", re.compile(r"(?:true|false|yes|no|on|off)\Z", re.IGNORECASE),
    list("tTfFyYnNoO"),
)


def _mapping(loader: StrictLoader, node: yaml.MappingNode) -> dict[str, Any]:
    result: dict[str, Any] = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node)
        if not isinstance(key, str) or key == "<<" or key in result:
            raise ValueError("non-string, merge or duplicate YAML key")
        result[key] = loader.construct_object(value_node)
    return result


StrictLoader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _mapping)


def _finite(value: Any) -> None:
    if isinstance(value, float) and not math.isfinite(value):
        raise ValueError("non-finite YAML number")
    if isinstance(value, dict):
        for item in value.values():
            _finite(item)
    elif isinstance(value, list):
        for item in value:
            _finite(item)


def _resolve_initial_speed(initial: dict[str, Any]) -> None:
    """Convert source speed magnitude into the core's explicit ENU initial velocity."""
    speed = initial.pop("speed_mps")
    pitch, _, yaw = map(math.radians, initial["attitude_deg"])
    initial["velocity_enu_mps"] = [
        -speed * math.cos(pitch) * math.sin(yaw),
        speed * math.cos(pitch) * math.cos(yaw),
        speed * math.sin(pitch),
    ]


def parse_config(text: str) -> dict[str, Any]:
    """Validate an in-memory YAML document, including its original syntax."""
    if any(isinstance(token, (AliasToken, AnchorToken, TagToken)) for token in yaml.scan(text)):
        raise ValueError("YAML anchors, aliases and explicit tags are forbidden")
    data = yaml.load(text, Loader=StrictLoader)
    _finite(data)
    VALIDATOR.validate(data)
    for trajectory in data["trajectories"].values():
        _resolve_initial_speed(trajectory["initial"])
    for instance in data["instances"].values():
        avp = instance["initial_input"]["avp"]
        if avp["source"] == "explicit":
            _resolve_initial_speed(avp["value"])
    validate_semantics(data)
    return data


def load_config(path: str | Path) -> dict[str, Any]:
    return parse_config(Path(path).read_text(encoding="utf-8"))


def validate_semantics(config: dict[str, Any]) -> None:
    """Check cross-field constraints required by the generator."""
    trajectories = config["trajectories"]
    counts: dict[str, int] = {}
    for name, trajectory in trajectories.items():
        hz = trajectory["sampling"]["imu_hz"]
        stages = trajectory["stages"]
        ids = [stage["id"] for stage in stages]
        if len(ids) != len(set(ids)):
            raise ValueError(f"trajectories.{name}: duplicate stage id")
        initial_speed = math.dist(trajectory["initial"]["velocity_enu_mps"], [0, 0, 0])
        prefix: list[dict[str, Any]] = []
        previous = 0
        for stage in stages:
            for segment in stage["segments"]:
                prefix.append(segment)
                rows = expand_segments(prefix, initial_speed)
                end = sum(round(row.duration * hz) for row in rows)
                if end <= previous:
                    raise ValueError(f"trajectories.{name}: segment has no samples")
                previous = end
            if previous > 4294967295:
                raise ValueError(f"trajectories.{name}: sample count exceeds uint32")
        counts[name] = previous
    for name, instance in config["instances"].items():
        reference = instance["trajectory"]
        if reference not in trajectories:
            raise ValueError(f"instances.{name}.trajectory: unknown trajectory {reference}")
        params = instance["init_params"]
        hz = trajectories[reference]["sampling"]["imu_hz"]
        if params["Freq_IMU"] != hz:
            raise ValueError(f"instances.{name}.Freq_IMU: trajectory frequency mismatch")
        for key in ("Freq_timeupdate", "Freq_meaupdate", "Freq_master_update"):
            if params[key] > hz or hz % params[key]:
                raise ValueError(f"instances.{name}.{key}: must divide Freq_IMU")
        needed = {"coarse": ("Duration_CA",), "coarse_fine": ("Duration_CA", "Duration_FA"),
                  "yaw_external": ("Duration_CA", "Duration_FA"),
                  "external_fine": ("Duration_FA",), "transfer": ("Duration_TA",)}
        for key in needed.get(params["AlignMode"], ()):
            if params[key] <= 0:
                raise ValueError(f"instances.{name}.{key}: active alignment duration must be positive")
        for key in ("Duration_CA", "Duration_FA", "Duration_TA"):
            if params[key] * hz > 4294967295:
                raise ValueError(f"instances.{name}.{key}: sample count exceeds uint32")
        for source_name, source in instance["errors"].items():
            activation = source["activation"]
            if activation["mode"] == "stages":
                available = {stage["id"] for stage in trajectories[reference]["stages"]}
                unknown = set(activation["stage_ids"]) - available
                if unknown:
                    raise ValueError(
                        f"instances.{name}.errors.{source_name}.activation: "
                        f"unknown stage ids {sorted(unknown)}"
                    )
            elif activation["mode"] == "intervals":
                for interval in activation["intervals"]:
                    if interval["start_s"] < 0 or interval["start_s"] >= interval["end_s"]:
                        raise ValueError(
                            f"instances.{name}.errors.{source_name}.activation: "
                            "interval start_s must be nonnegative and less than end_s"
                        )
            model_ids = [model["id"] for model in source["models"]]
            if len(model_ids) != len(set(model_ids)):
                raise ValueError(f"instances.{name}.errors.{source_name}: duplicate model id")
            for model in source["models"]:
                if model["type"] == "uniform" and any(
                    low > high for low, high in zip(model["low"], model["high"], strict=True)
                ):
                    raise ValueError(f"instances.{name}.errors.{source_name}.{model['id']}: low>high")
        # Resolve event-relative timing, range and collisions during navigation.
        for switch in instance["control"]["switches"]:
            at = switch["at_s"]
            if not math.isclose(at * hz, round(at * hz), abs_tol=1e-8):
                raise ValueError(f"instances.{name}.control: switch is off IMU grid")
