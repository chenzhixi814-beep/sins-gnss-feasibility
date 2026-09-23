from pathlib import Path

from sins_feas.study import load_study_config

ROOT = Path(__file__).resolve().parents[1]


def test_authoritative_study_config_is_valid():
    cfg, source = load_study_config(ROOT / "configs" / "study.yaml")
    assert source.name == "study.yaml"
    assert cfg["study"]["base_seed"] == 20251119
    assert cfg["study"]["monte_carlo_runs"] == 20
    assert cfg["sampling"] == {
        "imu_hz": 200, "time_update_hz": 200, "gnss_hz": 10, "master_hz": 25
    }
    assert cfg["transfer_alignment"]["mounting_arcmin"] == [66.0, 77.0, 88.0]
    assert cfg["ballistic"]["pure_sins_switches_s"] == [100.0, 200.0, 250.0, 300.0]
