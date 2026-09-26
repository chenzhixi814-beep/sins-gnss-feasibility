import numpy as np

from sins_feas.trajectory import expand_segments, simulate_trajectory
from sins_feas.truth_certification import certify_trajectory


def test_all_segment_types_expand():
    raw = [
        {"type": "uniform", "duration_s": 1},
        {"type": "accelerate", "duration_s": 1, "acceleration_mps2": 1},
        {"type": "deaccelerate", "duration_s": 1, "acceleration_mps2": 1},
        {"type": "headup", "duration_s": 1, "rate_dps": 1},
        {"type": "headdown", "duration_s": 1, "rate_dps": 1},
        {"type": "turnleft", "duration_s": 1, "rate_dps": 1},
        {"type": "turnright", "duration_s": 1, "rate_dps": 1},
        {"type": "rollleft", "duration_s": 1, "rate_dps": 1},
        {"type": "rollright", "duration_s": 1, "rate_dps": 1},
        {"type": "static", "duration_s": 1, "deceleration_mps2": 20},
        {"type": "coturnleft", "duration_s": 2, "rate_dps": 1, "transition_s": 1},
        {"type": "coturnright", "duration_s": 2, "rate_dps": 1, "transition_s": 1},
        {"type": "8turn", "rate_dps": 180, "transition_s": 1},
        {"type": "sturn", "rate_dps": 180, "transition_s": 1},
        {"type": "climb", "duration_s": 1, "rate_dps": 1, "uniform_s": 1},
        {"type": "descent", "duration_s": 1, "rate_dps": 1, "uniform_s": 1},
        {"type": "user", "duration_s": 1, "rate_dps": [1, 2, 3],
         "acceleration_mps2": [0.1, 0.2, 0.3]},
    ]
    expanded = expand_segments(raw, 10)
    assert expanded
    assert {segment.kind for segment in expanded} <= {
        "uniform", "accelerate", "deaccelerate", "headup", "headdown",
        "turnleft", "turnright", "rollleft", "rollright", "user"}


def test_wat_rows_preserve_segment_initial_speed_and_psins_signs():
    expanded = expand_segments(
        [
            {"type": "accelerate", "duration_s": 2, "acceleration_mps2": 3},
            {"type": "turnleft", "duration_s": 1, "rate_dps": 10},
            {"type": "deaccelerate", "duration_s": 1, "acceleration_mps2": 2},
            {"type": "static", "duration_s": 5, "deceleration_mps2": 4},
        ],
        10,
    )
    assert [row.initial_speed for row in expanded] == [10, 16, 16, 14, 0]
    assert np.allclose(expanded[0].wat[5:], [0, 3, 0])
    assert np.allclose(expanded[1].wat[2:5], [0, 0, np.radians(10)])
    assert np.isclose(expanded[1].wat[5], -np.radians(10) * 16)
    assert np.allclose(expanded[2].wat[5:], [0, -2, 0])
    assert expanded[-1].kind == "uniform"
    assert expanded[-1].duration == 1.5


def test_psins_formula_certification_covers_dynamic_and_angle_wrapping():
    cfg = {
        "sampling": {"imu_hz": 20},
        "trajectory": {
            "initial": {
                "attitude_deg": [170, 20, 190],
                "velocity_enu_mps": [0, 10, 0],
                "latitude_deg": 30,
                "longitude_deg": 120,
                "altitude_m": 100,
            },
            "segments": [
                {"type": "uniform", "duration_s": 0.2},
                {"type": "accelerate", "duration_s": 0.2, "acceleration_mps2": 1},
                {"type": "turnleft", "duration_s": 0.2, "rate_dps": 5},
                {"type": "climb", "duration_s": 0.2, "rate_dps": 5, "uniform_s": 0.2},
            ],
        },
    }
    result = certify_trajectory(cfg["trajectory"]["initial"], cfg["trajectory"]["segments"], 20)
    assert result["passed"]
    _, truth, _ = simulate_trajectory(
        cfg["trajectory"]["initial"], cfg["trajectory"]["segments"], cfg["sampling"]["imu_hz"]
    )
    assert np.all(np.abs(truth[:, 0]) <= np.pi / 2)
    assert np.all(np.abs(truth[:, 1:3]) <= np.pi)


def test_simulation_dimensions_and_continuous_time():
    cfg = {
        "sampling": {"imu_hz": 10},
        "trajectory": {
            "initial": {"attitude_deg": [0, 0, 0], "velocity_enu_mps": [0, 20, 0],
                        "latitude_deg": 30, "longitude_deg": 120, "altitude_m": 100},
            "segments": [{"type": "uniform", "duration_s": 1}] * 2,
        },
    }
    imu, truth, segments = simulate_trajectory(
        cfg["trajectory"]["initial"], cfg["trajectory"]["segments"], cfg["sampling"]["imu_hz"]
    )
    assert imu.shape == (20, 7) and truth.shape == (20, 10)
    assert np.array_equal(segments, np.repeat([1, 2], 10))
    np.testing.assert_allclose(imu[:, -1], np.arange(1, 21) / 10)
    np.testing.assert_array_equal(imu[:, -1], truth[:, -1])
