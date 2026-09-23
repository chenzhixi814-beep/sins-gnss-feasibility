from __future__ import annotations

import json

from sins_feas.study_report import create_report


def test_report_writes_markdown_with_relative_figure_link(tmp_path):
    def write_json(relative, value):
        path = tmp_path / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(value), encoding="utf-8")

    write_json("simulation_matrix.json", {
        "navigation": {"monte_carlo_switches_s": [100]},
        "transfer_alignment": {"monte_carlo_conditions": ["fixed"]},
        "physical_navigation_start_s": 120,
        "navigation_end_global_s": 470,
        "observability": {"maneuvers": []},
    })
    write_json("capability_matrix.json", {
        "gyro_range": {"requirement_dps": 200, "observed_peak_dps": 1,
                       "within_range": True},
        "accelerometer_range": {"requirement_g": 15, "observed_peak_g": 2,
                                "within_range": True},
        "bandwidth": {"configured_sample_rate_hz": 200},
    })
    write_json("observability/uniform/attitude_convergence.json", [
        {"component": "att_pitch_arcmin", "final_error_arcmin": 0.1},
        {"component": "att_roll_arcmin", "final_error_arcmin": 0.2},
        {"component": "att_yaw_arcmin", "final_error_arcmin": 0.3},
    ])
    record = [{"time_s": 220, "component": "vel_e_mps", "abs_mean": 0.1,
               "abs_std": 0.2, "abs_median": 0.3, "abs_max": 0.4,
               "abs_p95": 0.5, "abs_p99": 0.6}]
    write_json("transfer_alignment/fixed/summary.json", record)
    write_json("navigation/switch_100s/summary.json", record)
    write_json("navigation/switch_100s/trial_000/manifest.json", {"status": "completed"})
    figure = tmp_path / "navigation/switch_100s/all_trials_9panel.png"
    figure.write_bytes(b"png")
    cfg = {"study": {"title": "Example", "base_seed": 1},
           "sampling": {"imu_hz": 200, "gnss_hz": 10, "master_hz": 25}}

    report = create_report(tmp_path, cfg, 1)

    content = report.read_text(encoding="utf-8")
    assert report.name == "report.md"
    assert "| 220 | vel_e_mps | 0.1 | 0.2 | 0.3 | 0.4 | 0.5 | 0.6 |" in content
    assert "![图 1 导航切换试次：switch_100s](../navigation/switch_100s/" in content
    assert "**表 4 `transfer_alignment/fixed` 检查点绝对误差统计。**" in content
    assert "速度以 `vel_e_mps` 的跨试次绝对误差均值最大" in content
    assert "该图按姿态、速度和位置分量展示" in content
    assert "**表 3 四机动算法级传递对准末端姿态误差。**" in content
    assert (report.parent / "../navigation/switch_100s/all_trials_9panel.png").is_file()
    assert list(report.parent.iterdir()) == [report]


def test_mounting_figure_explains_random_trial_state_source(tmp_path):
    from sins_feas.study_report import _figure_comment

    source = tmp_path / "transfer_alignment/random_delay/mounting_estimates.png"
    comment = _figure_comment(source, tmp_path, {}, 120)
    assert "trial_*/outputs/navigation.tsv" in comment
    assert "state_12/13/14" in comment
    assert "不在随机工况统计表内" not in comment
