"""The validation command checks configuration without creating run artifacts."""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
EXAMPLE = ROOT / "configs/simulation.yaml"


def run_validate(tmp_path: Path, config: Path) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, "-m", "sins_feas", "validate", str(config)],
        cwd=tmp_path, capture_output=True, text=True, check=False,
    )


def test_valid_configuration_creates_no_run_directory(tmp_path: Path) -> None:
    result = run_validate(tmp_path, EXAMPLE)
    assert result.returncode == 0
    assert result.stdout == f"Configuration validation passed: {EXAMPLE}\n"
    assert result.stderr == ""
    assert not (tmp_path / "runs").exists()


def test_default_configuration_path(tmp_path: Path) -> None:
    config_dir = tmp_path / "configs"
    config_dir.mkdir()
    (config_dir / "simulation.yaml").write_bytes(EXAMPLE.read_bytes())
    result = subprocess.run(
        [sys.executable, "-m", "sins_feas", "validate"],
        cwd=tmp_path, capture_output=True, text=True, check=False,
    )
    assert result.returncode == 0
    assert result.stdout == "Configuration validation passed: configs/simulation.yaml\n"
    assert result.stderr == ""
    assert not (tmp_path / "runs").exists()


@pytest.mark.parametrize(
    ("contents", "reason"),
    [
        ("version: [", "expected the node content"),
        ("version: simulation-config-v2\nversion: simulation-config-v2\n", "duplicate YAML key"),
    ],
)
def test_invalid_yaml_and_duplicate_keys(
    tmp_path: Path, contents: str, reason: str,
) -> None:
    path = tmp_path / "invalid.yaml"
    path.write_text(contents, encoding="utf-8")
    result = run_validate(tmp_path, path)
    assert result.returncode == 1
    assert result.stdout == ""
    assert str(path) in result.stderr
    assert reason in result.stderr
    assert not (tmp_path / "runs").exists()


@pytest.mark.parametrize(
    ("change", "reason"),
    [
        ("enum", "not one of"),
        ("stage", "unknown stage ids"),
    ],
)
def test_schema_and_semantic_errors(
    tmp_path: Path, change: str, reason: str,
) -> None:
    config = yaml.safe_load(EXAMPLE.read_text(encoding="utf-8"))
    if change == "enum":
        config["instances"]["combined"]["control"]["after_alignment"] = "unknown_mode"
    else:
        config["instances"]["transfer"]["errors"]["slave_mounting"]["activation"][
            "stage_ids"
        ] = ["missing_stage"]
    path = tmp_path / "invalid.yaml"
    path.write_text(yaml.safe_dump(config), encoding="utf-8")
    result = run_validate(tmp_path, path)
    assert result.returncode == 1
    assert result.stdout == ""
    assert str(path) in result.stderr
    assert reason in result.stderr
    assert "Failed validating" not in result.stderr
    assert not (tmp_path / "runs").exists()


def test_missing_file(tmp_path: Path) -> None:
    path = tmp_path / "missing.yaml"
    result = run_validate(tmp_path, path)
    assert result.returncode == 1
    assert result.stdout == ""
    assert str(path) in result.stderr
    assert "No such file" in result.stderr
    assert not (tmp_path / "runs").exists()
