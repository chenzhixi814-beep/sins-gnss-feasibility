"""Write reproducible, immutable-by-name generation runs."""

from __future__ import annotations

import hashlib
import json
import math
import uuid
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

import numpy as np

from .config import SCHEMA_PATH, load_config
from .generation import (
    MODEL_VERSION,
    SEED_VERSION,
    TARGET_UNIT,
    TrialFailure,
    derive_seed,
    generate_trajectories,
    generate_trial,
)


def _sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _write_json(path: Path, data: dict[str, Any]) -> None:
    def safe(value: Any) -> Any:
        if isinstance(value, float) and not math.isfinite(value):
            return repr(value)
        if isinstance(value, dict):
            return {key: safe(item) for key, item in value.items()}
        if isinstance(value, (list, tuple)):
            return [safe(item) for item in value]
        return value

    path.write_text(json.dumps(safe(data), ensure_ascii=False, indent=2, sort_keys=True,
                               allow_nan=False) + "\n", encoding="utf-8")


def _initial_input(instance: dict[str, Any], trajectory: dict[str, Any]) -> dict[str, Any]:
    avp = instance["initial_input"]["avp"]
    origin = instance["initial_input"]["origin"]
    return {"avp": trajectory["initial"] if avp["source"] == "trajectory_initial" else avp["value"],
            "origin": ({key: trajectory["initial"][key]
                        for key in ("latitude_deg", "longitude_deg", "altitude_m")}
                       if origin["source"] == "trajectory_initial" else
                       {key: origin[key] for key in
                        ("latitude_deg", "longitude_deg", "altitude_m")}),
            "azimuth_deg": origin["azimuth_deg"]}


def _attempt_seeds(config: dict[str, Any], instance_id: str, experiment: str,
                   number: int) -> dict[str, int]:
    if experiment != "monte_carlo":
        return {}
    result = {}
    instance = config["instances"][instance_id]
    for source_id, source in sorted(instance["errors"].items()):
        if not source["enabled"]:
            continue
        for model in sorted(source["models"], key=lambda item: item["id"]):
            for component in range(len(source["typical"])):
                axis = source["axis"]
                result[f"{source_id}/{model['id']}/{axis}/{component}/"
                       f"{number if axis == 't' else 'all'}"] = derive_seed(
                           config["simulation"]["base_seed"], instance_id, source_id,
                           model["id"], component, axis, number if axis == "t" else None)
    return result


def generate_run(config_path: str | Path, output_root: str | Path = "runs", *,
                 instances: list[str] | None = None, experiments: list[str] | None = None,
                 mc_runs: int | None = None, run_name: str | None = None) -> Path:
    """Generate selected enabled experiments in a new directory, retaining failures."""
    path = Path(config_path)
    config = load_config(path)
    if mc_runs is not None and mc_runs < 1:
        raise ValueError("mc_runs must be positive")
    if instances is not None and any(item not in config["instances"] for item in instances):
        raise ValueError("unknown selected instance")
    if experiments is not None and any(item not in {"zero", "typical", "monte_carlo"}
                                       for item in experiments):
        raise ValueError("unknown selected experiment")
    selected_instances = list(config["instances"]) if instances is None else list(dict.fromkeys(instances))
    selected_experiments = ("zero", "typical", "monte_carlo") if experiments is None else tuple(
        dict.fromkeys(experiments))
    truths = generate_trajectories(config)
    root = Path(output_root)
    root.mkdir(parents=True, exist_ok=True)
    name = run_name or (datetime.now(UTC).strftime("%Y%m%dT%H%M%SZ") + "_" +
                        uuid.uuid4().hex[:8])
    if Path(name).name != name or name in {".", ".."}:
        raise ValueError("run_name must be a directory name")
    directory = root / name
    directory.mkdir(exist_ok=False)
    source_files = [Path(__file__), Path(__file__).with_name("generation.py"),
                    Path(__file__).with_name("trajectory.py"),
                    Path(__file__).with_name("slave_imu.py"),
                    Path(__file__).with_name("geodesy.py"),
                    Path(__file__).with_name("config.py")]
    metadata = {"status": "running", "simulation": config["simulation"]["id"],
                "config_sha256": _sha(path), "schema_sha256": _sha(SCHEMA_PATH),
                "source_sha256": {item.name: _sha(item) for item in source_files},
                "seed_version": SEED_VERSION, "model_version": MODEL_VERSION,
                "rng": f"numpy.PCG64/{np.__version__}",
                "base_seed": config["simulation"]["base_seed"],
                "units": {"imu": "RFU rad and m/s increments; time s",
                          "master": "pitch/roll/yaw rad, ENU m/s, BLH rad/rad/m; send time s",
                          "gnss": "ENU m/s, BLH rad/rad/m; send time s",
                          "error_targets": TARGET_UNIT},
                "conclusion_scope": "generated truth and physical observations only; no navigation health or engineering accuracy claim",
                "trajectories": {}, "trials": []}
    (directory / "config.yaml").write_bytes(path.read_bytes())
    _write_json(directory / "config.normalized.json", config)
    metadata["normalized_config_sha256"] = _sha(directory / "config.normalized.json")
    for name, truth in truths.items():
        file = f"truth_{name}.npz"
        np.savez_compressed(directory / file, imu=truth.imu, avp=truth.avp,
                            stage_id=truth.stage_id, segment_id=truth.segment_id)
        metadata["trajectories"][name] = {"file": file, "sha256": _sha(directory / file),
                                          "imu_samples": len(truth.imu),
                                          "truth_samples": len(truth.avp),
                                          "stage_names": truth.stage_names,
                                          "final_time_s": float(truth.avp[-1, 9])}
    _write_json(directory / "manifest.json", metadata)
    for instance_id in selected_instances:
        instance = config["instances"][instance_id]
        for experiment in selected_experiments:
            setting = instance["experiments"][experiment]
            if not setting["enabled"]:
                continue
            count = 1
            if experiment == "monte_carlo":
                count = min(setting["runs"], mc_runs) if mc_runs is not None else setting["runs"]
            for number in range(1, count + 1):
                stem = f"{instance_id}_{experiment}_{number:04d}"
                record: dict[str, Any] = {"instance": instance_id, "experiment": experiment,
                                          "number": number,
                                          "trajectory": instance["trajectory"],
                                          "initial_input": _initial_input(instance,
                                              config["trajectories"][instance["trajectory"]]),
                                          "seeds": _attempt_seeds(config, instance_id,
                                                                  experiment, number),
                                          "unconsumed_targets": [],
                                          "units": TARGET_UNIT}
                try:
                    trial = generate_trial(config, truths, instance_id, experiment, number)
                    file = f"{stem}.npz"
                    arrays = {"imu": trial.imu, "master": trial.master,
                              "master_valid": trial.master_valid,
                              "master_read_time": trial.master_read_time,
                              "gnss": trial.gnss, "gnss_valid": trial.gnss_valid,
                              "flexure_rate_arcmin_s": trial.flexure_rate}
                    arrays.update({f"error_{key.replace('.', '_')}": value
                                   for key, value in trial.target_values.items()})
                    np.savez_compressed(directory / file, **arrays)
                    record.update(status="complete", file=file, sha256=_sha(directory / file),
                                  imu_samples=len(trial.imu),
                                  master_planned=int(np.isfinite(trial.master_read_time).sum()),
                                  master_valid=int(trial.master_valid.sum()),
                                  gnss_valid=int(trial.gnss_valid.sum()),
                                  n_models=trial.n_models, n_sources=trial.n_sources,
                                  n_targets=trial.n_targets)
                except (ValueError, FloatingPointError, OverflowError) as exc:
                    record.update(status="failed", error=f"{type(exc).__name__}: {exc}")
                    if isinstance(exc, TrialFailure):
                        record.update(n_models=exc.n_models, n_sources=exc.n_sources,
                                      n_targets=exc.n_targets)
                _write_json(directory / f"{stem}.json", record)
                metadata["trials"].append({"manifest": f"{stem}.json", "status": record["status"],
                                           "file": record.get("file")})
                _write_json(directory / "manifest.json", metadata)
    metadata["status"] = "complete_with_failures" if any(
        item["status"] == "failed" for item in metadata["trials"]) else "complete"
    integrity_errors = []
    for name, item in metadata["trajectories"].items():
        file = directory / item["file"]
        if _sha(file) != item["sha256"]:
            integrity_errors.append(f"truth {name}: hash mismatch")
        with np.load(file) as arrays:
            if (len(arrays["imu"]) != item["imu_samples"] or
                    len(arrays["avp"]) != item["truth_samples"] or
                    not np.all(np.diff(arrays["avp"][:, 9]) > 0)):
                integrity_errors.append(f"truth {name}: sample/time mismatch")
    for item in metadata["trials"]:
        record = json.loads((directory / item["manifest"]).read_text(encoding="utf-8"))
        if record["status"] == "complete":
            file = directory / record["file"]
            if _sha(file) != record["sha256"]:
                integrity_errors.append(f"{item['manifest']}: hash mismatch")
            with np.load(file) as arrays:
                if (len(arrays["imu"]) != record["imu_samples"] or
                        int(arrays["master_valid"].sum()) != record["master_valid"] or
                        int(arrays["gnss_valid"].sum()) != record["gnss_valid"]):
                    integrity_errors.append(f"{item['manifest']}: count mismatch")
        elif "error" not in record:
            integrity_errors.append(f"{item['manifest']}: missing failure reason")
    metadata["integrity"] = {"passed": not integrity_errors, "errors": integrity_errors,
                             "trials_expected": len(metadata["trials"]),
                             "trials_recorded": len(metadata["trials"]),
                             "truth_files": len(truths)}
    _write_json(directory / "manifest.json", metadata)
    return directory
