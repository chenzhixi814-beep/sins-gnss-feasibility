"""Read-only evidence checks; v2 runs additionally receive validation.json."""
from __future__ import annotations

import csv
import hashlib
import json
import platform
import re
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Any

import numpy as np
import yaml
from PIL import Image

from .study_analysis import checkpoint_records, navigation_errors
from .study_contract import INPUT_FILES, RUN_FILES, VERSION, conditions, figure_paths, trial_paths
from .truth_inspection import HEADERS


def digest(path: Path) -> str:
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def evidence_hashes(root: Path) -> dict[str, str]:
    """Hash immutable evidence only; presentation and validation are rebuildable."""
    names = {"study_config.yaml", "simulation_matrix.json", "capability_matrix.json",
             "manifest.json", "phase_transitions.json", "state_diagnostics.json",
             "metadata.json", "summary.json", "summary.csv", "config_snapshot.yaml",
             "driver.conf", "run.log"}
    return {p.relative_to(root).as_posix(): digest(p) for p in sorted(root.rglob("*"))
            if p.is_file() and (p.suffix == ".tsv" or p.name in names)}


def provenance(project: Path, count: int, override: int | None) -> dict[str, Any]:
    def git(*args):
        return subprocess.check_output(["git", *args], cwd=project, text=True).strip()
    paths = sorted({*project.glob("src/**/*.py"), *project.glob("cpp/**/*.*")})
    return {"schema_version": VERSION, "effective_runs": count, "overrides": {"runs": override},
                "git_commit": git("rev-parse", "HEAD"), "dirty": bool(git("status", "--porcelain")),
                "source_hashes": {str(p.relative_to(project)): digest(p) for p in paths if p.is_file()},
                "lock_sha256": digest(project / "uv.lock"), "python": sys.version,
                "platform": platform.platform(), "numpy": np.__version__,
                "packages": subprocess.check_output(["uv", "pip", "freeze"], cwd=project, text=True)}


def validate_study(root: Path, *, documents: bool = True, write: bool = True) -> dict[str, Any]:
    root = Path(root)
    errors: list[dict[str, str]] = []

    def issue(path, reason):
        errors.append({"path": str(path), "reason": str(reason)})

    def read(path):
        return json.loads((root / path).read_text(encoding="utf-8"))

    def require(path):
        if not (root / path).is_file():
            issue(path, "required file missing or broken symlink")
            return False
        return True

    try:
        meta = read("run_metadata.json")
    except (OSError, ValueError):
        # Never mutate legacy evidence, including validation.json.
        for name in ("study_config.yaml", "simulation_matrix.json", "report/report.md"):
            require(name)
        issue("run_metadata.json", "legacy evidence: missing v2 provenance; not v2 compliant")
        return {"schema_version": "legacy", "passed": False, "errors": errors, "read_only": True}
    try:
        cfg = yaml.safe_load((root / "study_config.yaml").read_text())
        count = meta["effective_runs"]
        if isinstance(count, bool) or not isinstance(count, int) or count < 1:
            raise ValueError("effective_runs must be a positive integer")
        for name in ("source_hashes", "lock_sha256", "git_commit", "dirty", "python",
                     "platform", "packages", "overrides", "base_seed"):
            if name not in meta:
                issue("run_metadata.json", f"missing provenance field {name}")
        if meta.get("base_seed") != cfg["study"]["base_seed"]:
            issue("run_metadata.json", "base seed mismatch")
        if require("evidence_hashes.json"):
            recorded = read("evidence_hashes.json")
            actual_hashes = evidence_hashes(root)
            for path in sorted(recorded.keys() | actual_hashes.keys()):
                if recorded.get(path) != actual_hashes.get(path):
                    issue(path, "immutable evidence hash mismatch")
        cases = conditions(cfg, count)
        if meta["schema_version"] != VERSION:
            issue("run_metadata.json", "unsupported schema version")
        matrix = read("simulation_matrix.json")
        if matrix.get("conditions") != cases:
            issue("simulation_matrix.json", "condition inventory differs from effective configuration")
        if matrix["base_seed"] != cfg["study"]["base_seed"]:
            issue("simulation_matrix.json", "base seed mismatch")
        for section, field in (("navigation", "runs_per_switch"),
                               ("transfer_alignment", "runs_per_condition")):
            if matrix[section][field] != count:
                issue("simulation_matrix.json", f"{section} trial count mismatch")
        hz = cfg["sampling"]["imu_hz"]
        alignment = cfg["transfer_alignment"]["duration_s"]
        end = alignment + cfg["ballistic"]["duration_s"]

        def table(path, duration, header=None):
            full = root / path
            if header is not None and full.open().readline().strip() != header:
                raise ValueError(f"{path}: incorrect header / units")
            data = np.atleast_2d(np.loadtxt(full, skiprows=1))
            names = full.open().readline().strip().split("\t")
            if not np.isfinite(data).all() or len(data) != round(duration * hz):
                raise ValueError(f"{path}: nonfinite data or incorrect sample count")
            time = data[:, names.index("time_s")]
            if not np.allclose(time, np.arange(1, len(data) + 1) / hz, rtol=0, atol=1e-8):
                raise ValueError(f"{path}: invalid global time axis")
            for field, limit in (("lat_rad", np.pi / 2), ("lon_rad", np.pi)):
                if field in names and np.any(np.abs(data[:, names.index(field)]) > limit):
                    raise ValueError(f"{path}: coordinate outside radian bounds")
            return data

        for maneuver in cfg["transfer_alignment"]["maneuvers"]:
            folder = f"truth/{maneuver}"
            for name in (*HEADERS, "metadata.json", "inspect_truth.ipynb", "README.md"):
                if name == "README.md" and not documents:
                    continue
                require(f"{folder}/{name}")
            try:
                for name, header in HEADERS.items():
                    table(f"{folder}/{name}", end, header)
            except (OSError, ValueError) as exc:
                issue(folder, exc)
        for case in cases:
            path = case["path"]
            expected = trial_paths(case)
            if case["mode"] == "random":
                actual = sorted(p.relative_to(root).as_posix() for p in (root / path).glob("trial_*"))
                if actual != expected:
                    issue(path, "trial identifiers/count mismatch")
            if path.startswith("observability/"):
                try:
                    gramian = read(f"{path}/gramian.json")
                    for key in ("singular_values", "normalized_gramian", "final_covariance_diagonal"):
                        if not np.isfinite(gramian[key]).all():
                            raise ValueError(f"nonfinite Gramian {key}")
                    condition = gramian["condition_number"]
                    if np.isnan(condition) or condition < 0:
                        raise ValueError("invalid Gramian condition number")
                    convergence = read(f"{path}/attitude_convergence.json")
                    if len(convergence) != 3:
                        raise ValueError("missing attitude convergence components")
                except (OSError, ValueError, KeyError) as exc:
                    issue(path, exc)
            histories = []
            for index, trial in enumerate(expected):
                for name in RUN_FILES + ["inputs/" + n for n in INPUT_FILES]:
                    require(f"{trial}/{name}")
                try:
                    manifest = read(f"{trial}/manifest.json")
                    if any(manifest.get(k) != v for k, v in {
                        "status": "completed", "seed": case["seeds"][index], "phase": case["phase"],
                        "switch_s": case["switch_s"], "condition": case}.items()):
                        raise ValueError("manifest status/seed/phase/switch/condition mismatch")
                    draws = manifest["error_draws"]
                    if draws["seed"] != case["seeds"][index] or draws["mode"] != case["mode"]:
                        raise ValueError("error draw seed/mode mismatch")
                    if not np.allclose(draws["mounting_arcmin"],
                                       cfg["transfer_alignment"]["mounting_arcmin"]):
                        raise ValueError("mounting mismatch")
                    delay = draws["master_delay_ms"]
                    options = case["options"]
                    low, high = cfg["errors"]["master"]["random_delay_ms"]
                    if options.get("random_delay"):
                        if not low <= delay <= high:
                            raise ValueError("random delay outside configured range")
                    elif delay != (cfg["errors"]["master"]["fixed_delay_ms"]
                                   if options.get("fixed_delay") else 0):
                        raise ValueError("fixed delay mismatch")
                    snapshot = yaml.safe_load((root / trial / "config_snapshot.yaml").read_text())
                    if snapshot != cfg:
                        raise ValueError("trial configuration differs from root configuration")
                    duration = alignment if case["phase"] == "transfer" else end
                    for name in INPUT_FILES:
                        header = HEADERS.get(name, HEADERS.get(name.replace("input", "truth")))
                        if name == "input_gnss.tsv":
                            header += ("\th_dop\tv_dop\tp_dop\tsatellites"
                                       "\tposition_flag\tpulse_flag\tdata_flag")
                        table(f"{trial}/inputs/{name}", duration, header)
                    saved = table(f"{trial}/errors.tsv", duration)
                    with tempfile.TemporaryDirectory() as scratch:
                        recomputed = navigation_errors(root / trial / "outputs/navigation.tsv",
                                                       root / trial / "inputs/truth_avp.tsv",
                                                       Path(scratch) / "errors.tsv")
                    if not np.allclose(saved, recomputed, rtol=1e-9, atol=1e-9):
                        raise ValueError("errors.tsv differs from raw navigation / truth")
                    histories.append(recomputed)
                    nav = np.genfromtxt(root / trial / "outputs/navigation.tsv", names=True,
                                        delimiter="\t", dtype=None, encoding="utf-8")
                    allowed = {"waiting_master", "alignment", "alignment_end", "integrated", "sins"}
                    phases = list(dict.fromkeys(nav["phase"]))
                    if not set(phases) <= allowed or "alignment" not in phases:
                        raise ValueError("invalid algorithm phases")
                    order = {name: i for i, name in enumerate(
                        ("waiting_master", "alignment", "alignment_end", "integrated", "sins"))}
                    ranks = np.array([order[name] for name in nav["phase"]])
                    if np.any(np.diff(ranks) < 0):
                        raise ValueError("algorithm phase regressed")
                    if case["switch_s"] is None and "sins" in phases:
                        raise ValueError("unexpected pure SINS stage")
                    for field in nav.dtype.names:
                        if nav[field].dtype.kind in "fiu" and not np.isfinite(nav[field]).all():
                            raise ValueError(f"nonfinite navigation column {field}")
                    if case["phase"] == "continuous":
                        from .study import _write_continuous_transitions
                        with tempfile.TemporaryDirectory() as scratch:
                            _write_continuous_transitions(Path(scratch), nav, cfg, case["switch_s"])
                            events = json.loads((Path(scratch) / "phase_transitions.json").read_text())
                        if events != read(f"{trial}/phase_transitions.json"):
                            raise ValueError("phase event evidence mismatch")
                except (OSError, ValueError, KeyError, IndexError, TypeError) as exc:
                    issue(trial, exc)
            if case["mode"] == "random" and len(histories) == case["count"]:
                try:
                    records = checkpoint_records(histories, case["checkpoints"])
                    saved = read(f"{path}/summary.json")
                    with (root / path / "summary.csv").open() as stream:
                        csv_rows = list(csv.DictReader(stream))
                    for source, rows in (("JSON", saved), ("CSV", csv_rows)):
                        if len(rows) != len(records):
                            raise ValueError(f"{source} summary record count mismatch")
                        for a, b in zip(records, rows, strict=True):
                            for k, v in a.items():
                                if (b[k] != v if isinstance(v, str) else
                                    not np.isclose(float(b[k]), v, rtol=1e-9, atol=1e-9)):
                                    raise ValueError(f"{source} summary mismatch: {k}")
                    if documents:
                        from .study_report import _summary_table
                        if _summary_table(root / path / "summary.json") not in (
                            root / "report/report.md").read_text():
                            raise ValueError("formatted report statistics mismatch")
                except (OSError, ValueError, KeyError) as exc:
                    issue(path, exc)
            if documents:
                require(f"{path}/README.md")
                for figure in figure_paths(case):
                    if require(figure):
                        try:
                            with Image.open(root / figure) as image:
                                image.verify()
                        except (OSError, ValueError) as exc:
                            issue(figure, exc)
        if documents:
            for folder in ("", "truth", "observability", "transfer_alignment", "navigation"):
                require(str(Path(folder) / "README.md"))
            report = root / "report/report.md"
            if require("report/report.md"):
                content = report.read_text()
                for section in ("摘要", "1 引言", "2 仿真设计", "3 结果", "4 讨论", "5 结论"):
                    if "## " + section not in content:
                        issue("report/report.md", f"missing section {section}")
                if f"每个随机工况运行 {count} 次" not in content:
                    issue("report/report.md", "report trial count mismatch")
                for case in cases:
                    for figure in figure_paths(case):
                        if f"(../{figure})" not in content:
                            issue("report/report.md", f"missing figure group {figure}")
            for markdown in root.rglob("*.md"):
                content = markdown.read_text()
                for link in re.findall(r"\]\(([^)]+)\)", content):
                    if "://" not in link and not (markdown.parent / link.split("#")[0]).exists():
                        issue(markdown.relative_to(root), f"broken link {link}")
                if markdown.name == "README.md" and "|" not in content:
                    issue(markdown.relative_to(root), "missing configuration/error table")
            # Compare required prose, table captions, data sources and file lists to
            # the deterministic generators, without writing into the evidence tree.
            from .study_docs import write_run_readmes
            from .study_report import create_report
            with tempfile.TemporaryDirectory() as scratch:
                expected_root = Path(scratch)
                for folder in ["truth", "observability", "transfer_alignment", "navigation",
                               *[c["path"] for c in cases],
                               *[f"truth/{m}" for m in cfg["transfer_alignment"]["maneuvers"]]]:
                    (expected_root / folder).mkdir(parents=True, exist_ok=True)
                write_run_readmes(expected_root, cfg, count)
                for expected in expected_root.rglob("README.md"):
                    relative = expected.relative_to(expected_root)
                    if require(relative) and (root / relative).read_text() != expected.read_text():
                        issue(relative, "README differs from configured condition/file contract")
            with tempfile.TemporaryDirectory() as scratch:
                expected_root = Path(scratch)
                for name in ("observability", "transfer_alignment", "navigation",
                             "simulation_matrix.json", "run_metadata.json", "capability_matrix.json"):
                    (expected_root / name).symlink_to((root / name).resolve())
                try:
                    expected_report = create_report(expected_root, cfg, count)
                    if report.is_file() and report.read_text() != expected_report.read_text():
                        issue("report/report.md", "report structure/captions/numbers differ from evidence")
                except (OSError, ValueError, KeyError) as exc:
                    issue("report/report.md", exc)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        issue("run root", exc)
    result = {"schema_version": VERSION, "passed": not errors, "errors": errors,
                  "scope": "complete" if documents else "data"}
    if write:
        (root / "validation.json").write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n")
    return result
