from __future__ import annotations

import csv
import hashlib
import json
import subprocess
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from .analysis import analyze
from .config import enum_value, public_config, resolve_path
from .trajectory import inject_errors, save_generated, simulate_trajectory

PROJECT_ROOT = Path(__file__).resolve().parents[2]


def algorithm_hashes() -> dict[str, str]:
    return {str(path.relative_to(PROJECT_ROOT)): hashlib.sha256(path.read_bytes()).hexdigest()
            for path in (
                PROJECT_ROOT / "cpp" / "SafeFunction.cpp",
                PROJECT_ROOT / "cpp" / "SafeFunction.h",
                PROJECT_ROOT / "cpp" / "navi_algorithm.cpp",
                PROJECT_ROOT / "cpp" / "navi_algorithm.h",
                PROJECT_ROOT / "cpp" / "sins_driver.cpp",
                PROJECT_ROOT / "cpp" / "CMakeLists.txt",
            )}


def build_driver() -> Path:
    build_dir = PROJECT_ROOT / "build"
    subprocess.run(["cmake", "-S", str(PROJECT_ROOT / "cpp"), "-B", str(build_dir),
                    "-DCMAKE_BUILD_TYPE=Release"], check=True)
    subprocess.run(["cmake", "--build", str(build_dir), "--parallel"], check=True)
    return build_dir / "sins_driver"


def _run_directory(cfg: dict[str, Any], seed: int, label: str | None = None) -> Path:
    root = PROJECT_ROOT / cfg["experiment"].get("output_root", "runs")
    name = cfg["experiment"]["name"]
    stamp = datetime.now(UTC).strftime("%Y%m%dT%H%M%S.%fZ")
    return root / name / (label or f"{stamp}_seed-{seed}")


def _prepare_recorded(cfg: dict[str, Any], input_dir: Path) -> tuple[np.ndarray, np.ndarray]:
    recorded = cfg["recorded_input"]
    raw_imu = np.loadtxt(resolve_path(cfg, recorded["imu_path"]))
    raw_master = np.loadtxt(resolve_path(cfg, recorded["master_path"]))
    count = min(len(raw_imu), len(raw_master))
    raw_imu, raw_master = raw_imu[:count, :7], raw_master[:count, :10]
    segment_ids = np.where(raw_master[:, 9] <= cfg["navigation"]["alignment_duration_s"], 1, 2)
    gnss = np.c_[raw_master[:, 6:9], raw_master[:, 3:6], raw_master[:, 9]]
    save_generated(input_dir, raw_imu, raw_master, gnss, raw_master, segment_ids)
    return raw_imu, raw_master


def _driver_config(cfg: dict[str, Any], input_dir: Path, output_path: Path) -> str:
    nav, sampling = cfg["navigation"], cfg["sampling"]
    truth = np.genfromtxt(input_dir / "truth.tsv", delimiter="\t", names=True)
    first = truth[0]
    initial = nav.get("initial", {})
    att = initial.get("attitude_rad", [first["pitch_rad"], first["roll_rad"], first["yaw_rad"]])
    vel = initial.get("velocity_mps", [first["ve"], first["vn"], first["vu"]])
    pos = initial.get("position", [first["lat_rad"], first["lon_rad"], first["alt_m"]])
    origin = nav.get("origin_blh", pos)
    phase_commands = {"standby": 0, "alignment": 1, "pre_sins": 2, "sins": 3,
                      "integrated": 4}
    schedule = list(nav.get("phase_schedule", []))
    if "pure_sins_at_s" in nav and not schedule:
        schedule = [{"time_s": nav["pure_sins_at_s"], "phase": "sins"}]
    schedule_text = ",".join(
        f"{float(item['time_s'])}:{phase_commands[item['phase']]}" for item in schedule)
    values = {
        "imu_path": input_dir / "imu.tsv", "truth_path": input_dir / "truth.tsv",
        "gnss_path": input_dir / "gnss.tsv", "master_path": input_dir / "master.tsv",
        "output_path": output_path, "imu_hz": sampling["imu_hz"],
        "time_update_hz": sampling["time_update_hz"], "gnss_hz": sampling["gnss_hz"],
        "master_hz": sampling["master_hz"],
        "coarse_duration_s": nav.get("coarse_duration_s", nav["alignment_duration_s"]),
        "fine_duration_s": nav.get("fine_duration_s", nav["alignment_duration_s"]),
        "transfer_duration_s": nav.get("transfer_duration_s", nav["alignment_duration_s"]),
        "alignment": enum_value("alignment", nav["alignment"]),
        "imu_axes": enum_value("imu_axes", nav["imu_axes"]),
        "fix_mode": enum_value("fix", nav["fix"]),
        "gnss_format": enum_value("gnss_format", nav["gnss_format"]),
        "trigger": enum_value("trigger", nav["trigger"]),
        "receiver_lever_arm_m": nav.get("receiver_lever_arm_m", [0, 0, 0]),
        "master_lever_arm_m": nav.get("master_lever_arm_m", [0, 0, 0]),
        "avp0_att_rad": att, "avp0_velocity_mps": vel, "avp0_position": pos,
        "origin_blh": origin, "origin_azimuth_rad": nav.get("origin_azimuth_rad", 0),
        "imu_is_increment": 1,
        "post_alignment_phase": phase_commands[nav.get("post_alignment_phase", "integrated")],
        "phase_schedule": schedule_text or "none",
        "gnss_delay_samples": round(float(cfg.get("errors", {}).get("gnss", {}).get(
            "delay_s", 0)) * sampling["gnss_hz"]),
        "master_delay_samples": round(float(cfg.get("errors", {}).get("master", {}).get(
            "delay_s", 0)) * sampling["master_hz"]),
    }
    def render(value: Any) -> str:
        if isinstance(value, (list, tuple, np.ndarray)):
            return ",".join(str(float(item)) for item in value)
        return str(value)
    return "\n".join(f"{key}={render(value)}" for key, value in values.items()) + "\n"


def run_once(cfg: dict[str, Any], seed: int | None = None, label: str | None = None,
             driver: Path | None = None) -> tuple[Path, dict[str, Any]]:
    seed = int(cfg["experiment"].get("seed", 1) if seed is None else seed)
    run_dir = _run_directory(cfg, seed, label)
    input_dir, output_dir, report_dir = run_dir / "input", run_dir / "output", run_dir / "report"
    for directory in (input_dir, output_dir, report_dir): directory.mkdir(parents=True, exist_ok=True)
    before = algorithm_hashes()
    if "recorded_input" in cfg:
        ideal_imu, truth = _prepare_recorded(cfg, input_dir)
        if cfg.get("errors"):
            noisy_imu, gnss, master = inject_errors(ideal_imu, truth, cfg, seed)
            segment_ids = np.genfromtxt(input_dir / "truth.tsv", delimiter="\t", names=True)["segment_id"]
            save_generated(input_dir, noisy_imu, truth, gnss, master, segment_ids.astype(int))
    else:
        ideal_imu, truth, segment_ids = simulate_trajectory(cfg)
        noisy_imu, gnss, master = inject_errors(ideal_imu, truth, cfg, seed)
        save_generated(input_dir, noisy_imu, truth, gnss, master, segment_ids)
    (run_dir / "config.yaml").write_text(yaml.safe_dump(public_config(cfg), allow_unicode=True,
                                                           sort_keys=False), encoding="utf-8")
    driver_cfg = _driver_config(cfg, input_dir, output_dir / "navigation.tsv")
    (run_dir / "driver.conf").write_text(driver_cfg, encoding="utf-8")
    driver = driver or build_driver()
    process = subprocess.run([str(driver), str(run_dir / "driver.conf")], text=True,
                             capture_output=True, check=False)
    (run_dir / "run.log").write_text(process.stdout + process.stderr, encoding="utf-8")
    if process.returncode:
        raise RuntimeError(f"navigation driver failed ({process.returncode}); see {run_dir / 'run.log'}")
    result = analyze(output_dir / "navigation.tsv", input_dir / "truth.tsv", cfg, report_dir)
    after = algorithm_hashes()
    manifest = {"seed": seed, "created_utc": datetime.now(UTC).isoformat(),
                "driver": str(driver), "algorithm_hashes_before": before,
                "algorithm_hashes_after": after, "algorithm_unchanged": before == after,
                "result": "pass" if result["passed"] else "fail"}
    (run_dir / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2),
                                            encoding="utf-8")
    if before != after: raise RuntimeError("algorithm source hashes changed during run")
    return run_dir, result


def monte_carlo(cfg: dict[str, Any], runs: int | None = None) -> tuple[Path, dict[str, Any]]:
    count = int(runs or cfg["experiment"].get("monte_carlo_runs", 100))
    base_seed = int(cfg["experiment"].get("seed", 1))
    batch_dir = _run_directory(cfg, base_seed, f"mc_{count}_{datetime.now(UTC).strftime('%Y%m%dT%H%M%SZ')}")
    batch_dir.mkdir(parents=True, exist_ok=True)
    driver = build_driver()
    records = []
    for index in range(count):
        child_cfg = dict(cfg)
        child_cfg["experiment"] = dict(cfg["experiment"], output_root=str(batch_dir),
                                        name="trials")
        trial_dir, result = run_once(child_cfg, base_seed + index, f"trial_{index:03d}", driver)
        records.append({"trial": index, "seed": base_seed + index,
                        "passed": result["passed"], "path": str(trial_dir),
                        "attitude_max_deg": result["statistics"]["attitude_deg"]["combined"]["max_abs"],
                        "velocity_max_mps": result["statistics"]["velocity_mps"]["combined"]["max_abs"],
                        "position_max_m": result["statistics"]["position_m"]["combined"]["max_abs"]})
    summary = {"runs": count, "base_seed": base_seed,
               "passed": sum(record["passed"] for record in records),
               "pass_rate": float(np.mean([record["passed"] for record in records])),
               "records": records}
    for key in ("attitude_max_deg", "velocity_max_mps", "position_max_m"):
        values = np.array([record[key] for record in records])
        summary[key] = {"mean": float(values.mean()), "std": float(values.std()),
                        "median": float(np.median(values)), "max": float(values.max()),
                        "p95": float(np.percentile(values, 95)), "p99": float(np.percentile(values, 99))}
    (batch_dir / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2),
                                             encoding="utf-8")
    with (batch_dir / "summary.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=records[0].keys()); writer.writeheader(); writer.writerows(records)
    return batch_dir, summary
