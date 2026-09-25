import json

import numpy as np

from sins_feas.fixed_continuous import load_fixed_config
from sins_feas.monte_carlo import FIELDS, analyze_monte_carlo, generate_trial_inputs


def _short_inputs(count=200):
    time = np.arange(1, count + 1) / 20
    truth = np.zeros((count, 10))
    truth[:, 6] = np.radians(30)
    truth[:, 7] = np.radians(120)
    truth[:, 8] = 9000
    truth[:, 9] = time
    ideal = np.c_[np.zeros((count, 6)), time]
    return ideal, truth


def test_non_transfer_draw_disables_transfer_only_sources_and_is_reproducible():
    cfg = load_fixed_config("configs/fixed_continuous.yaml")[0]
    cfg["sampling"]["imu_hz"] = 20
    ideal, truth = _short_inputs()
    first = generate_trial_inputs(ideal, truth, cfg, "all_external", 1)
    second = generate_trial_inputs(ideal, truth, cfg, "all_external", 1)
    json.dumps(first[3])
    for left, right in zip(first[:3], second[:3]):
        assert np.array_equal(left, right)
    for name in ("mounting", "flexure", "master_attitude", "master_velocity", "master_delay"):
        assert first[3]["errors"][name]["enabled"] is False
        assert first[3]["errors"][name]["child_seed"] is None
    assert first[3]["errors"]["gyro_bias_repeatability"]["enabled"] is True


def test_analyzer_uses_only_1hz_trials_and_creates_all_statistics(tmp_path):
    condition = tmp_path / "condition"
    for trial in range(1, 4):
        directory = condition / "trials" / f"trial_{trial:03d}"
        directory.mkdir(parents=True)
        time = np.arange(1, 301)
        values = np.column_stack([time] + [time * (trial + index) for index in range(15)])
        np.savetxt(
            directory / "navigation_1hz.tsv",
            values,
            delimiter="\t",
            header="time_nav_s\t" + "\t".join(FIELDS),
            comments="",
        )
        stats = [
            {
                "field": field,
                "final": float(values[-1, index + 1]),
                "maximum_absolute": 1.0,
                "mean": 1.0,
                "sample_std": 1.0,
                "rms": 1.0,
                "linear_slope_per_s": 1.0,
            }
            for index, field in enumerate(FIELDS)
        ]
        bias = {
            "estimated": [1] * 6,
            "injected_repeatability": [0] * 6,
            "estimate_minus_injected": [1] * 6,
        }
        (directory / "trial.json").write_text(
            json.dumps(
                {
                    "trial_statistics": {"values": stats},
                    "algorithm_health": {"error_code_counts": {"4:integrated": 300}},
                    "bias_endpoint_errors": bias,
                }
            )
        )
    result = analyze_monte_carlo(condition)
    assert result["valid_trials"] == 3
    assert len(list((condition / "aggregate" / "figures").glob("*.png"))) == 15
    table = np.loadtxt(condition / "aggregate" / "time_statistics.tsv", delimiter="\t", skiprows=1)
    assert table.shape == (300, 106)
    plots = json.loads((condition / "aggregate" / "plot_manifest.json").read_text())
    assert {plot["field"] for plot in plots} == set(FIELDS)
    assert all(plot["trial_curves"] == 3 for plot in plots)
