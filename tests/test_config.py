from pathlib import Path

from sins_feas.config import ENUMS, load_config

ROOT = Path(__file__).resolve().parents[1]


def test_zero_config_is_valid_and_all_enums_are_covered():
    cfg, source = load_config(ROOT / "configs" / "zero_error.yaml")
    assert source.name == "zero_error.yaml"
    assert cfg["experiment"]["monte_carlo_runs"] == 100
    assert {len(values) for values in ENUMS.values()} == {2, 4, 5, 6}


def test_recorded_case_uses_current_input_key():
    cfg, _ = load_config(ROOT / "configs" / "demo_490s.yaml")
    assert "recorded_input" in cfg
    assert "legacy_input" not in cfg


def test_representative_matrix_covers_every_enum():
    import yaml

    matrix = yaml.safe_load((ROOT / "configs" / "representative_cases.yaml").read_text())["cases"]
    fields = {"alignment": "alignment", "imu_axes": "imu_axes", "fix": "fix",
              "gnss_format": "gnss_format", "trigger": "trigger"}
    for field, group in fields.items():
        assert {case[field] for case in matrix} == set(ENUMS[group])
