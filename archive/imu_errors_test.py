from __future__ import annotations

import numpy as np
import pytest

from sins_feas.imu_errors import (
    compile_imu_errors,
    generate_markov2,
    inject_imu_errors,
    transfer_slave_imu,
)


@pytest.fixture
def calibration():
    return {
        "gyro_bias_deg_h": [0, 0, 0], "accel_bias_ug": [0, 0, 0],
        "gyro_arw_deg_sqrt_h": [0, 0, 0], "accel_vrw_ug_sqrt_hz": [0, 0, 0],
        "gyro_drift_sigma_deg_h": [0, 0, 0], "gyro_drift_correlation_s": [1, 1, 1],
        "accel_drift_sigma_ug": [0, 0, 0], "accel_drift_correlation_s": [1, 1, 1],
        "gyro_diagonal_ppm": [1, 2, 3], "accel_diagonal_ppm": [4, 5, 6],
        "gyro_cross_axis_arcsec": [1, 2, 3, 4, 5, 6],
        "accel_cross_axis_arcsec": [7, 8, 9], "accel_ka2_ug_per_g2": [0, 0, 0],
        "accel_lever_arm_cm": [0] * 9, "gyro_accel_delay_ms": 0,
    }


def test_calibration_matrix_layout_units_and_seed(calibration):
    model = compile_imu_errors({}, calibration)
    assert model.dkg[1, 0] == pytest.approx(np.pi / (180 * 3600))
    assert model.dkg[0, 1] == pytest.approx(4 * np.pi / (180 * 3600))
    assert model.dkg[2, 1] == pytest.approx(3 * np.pi / (180 * 3600))
    assert np.diag(model.dka) == pytest.approx(np.array([4, 5, 6]) * 1e-6)
    base = np.zeros((8, 7))
    base[:, 6] = np.arange(1, 9) * .01
    noisy = compile_imu_errors({}, {**calibration, "gyro_bias_deg_h": [1, 0, 0],
                                    "gyro_arw_deg_sqrt_h": [.1, 0, 0]})
    a = inject_imu_errors(base, noisy, seed=22)
    assert np.array_equal(a, inject_imu_errors(base, noisy, seed=22))
    assert np.array_equal(a[:, 6], base[:, 6])


def test_rejects_bad_calibration_and_nonuniform_time(calibration):
    with pytest.raises(ValueError):
        compile_imu_errors({}, {**calibration, "gyro_diagonal_ppm": [0, np.nan, 0]})
    model = compile_imu_errors({}, calibration)
    data = np.zeros((3, 7))
    data[:, 6] = [0, .01, .03]
    with pytest.raises(ValueError, match="uniform"):
        inject_imu_errors(data, model)


def test_bias_matrix_and_additive_error_injection(calibration):
    zeros = np.zeros((4, 7))
    dt = .01
    zeros[:, 6] = np.arange(1, 5) * dt
    calibration["gyro_bias_deg_h"] = [3600, 0, 0]
    calibration["gyro_diagonal_ppm"] = [0, 0, 0]
    calibration["gyro_cross_axis_arcsec"] = [0] * 6
    model = compile_imu_errors({}, calibration)
    result = inject_imu_errors(zeros, model)
    assert result[:, 0] == pytest.approx(np.full(4, dt * np.pi / 180))
    assert np.array_equal(result[:, 6], zeros[:, 6])

    source = {"bias": {"enabled": True, "target": "imu.gyro_additive", "unit": "deg/h",
                       "typical": [3600, 0, 0], "axis": "n", "models": []}}
    model = compile_imu_errors(source, {**calibration, "gyro_bias_deg_h": [0, 0, 0]})
    assert inject_imu_errors(zeros, model)[:, 0] == pytest.approx(np.full(4, dt * np.pi / 180))


def test_markov2_generates_state_and_rate_deterministically():
    angle, rate = generate_markov2(np.ones(3), np.array([.5, .4, 1]), .01, 100, seed=7)
    assert angle.shape == rate.shape == (100, 3)
    angle2, rate2 = generate_markov2(np.ones(3), np.array([.5, .4, 1]), .01, 100, seed=7)
    assert np.array_equal(angle, angle2)
    assert np.array_equal(rate, rate2)


def test_slave_transfer_zero_and_installation_rotation():
    imu = np.zeros((2, 7))
    imu[:, 0] = 1
    imu[:, 6] = [.01, .02]
    avp = np.zeros((2, 3))
    zeros = np.zeros((2, 3))
    out, q = transfer_slave_imu(imu, avp, np.zeros(3), zeros, zeros)
    assert np.array_equal(out, imu)
    assert np.allclose(q, np.tile([1, 0, 0, 0], (2, 1)))
    out, _ = transfer_slave_imu(imu, avp, np.array([0, 0, np.pi / 2]), zeros, zeros)
    assert out[0, :3] == pytest.approx([0, -1, 0])


def test_flexure_cutoff_zeros_both_angle_and_rate():
    imu = np.zeros((3, 7)); imu[:, 6] = [.01, .02, .03]
    flex = np.ones((3, 3)); rate = np.ones((3, 3))
    out, _ = transfer_slave_imu(imu, np.zeros((3, 3)), np.zeros(3), flex, rate,
                                active_until_s=.02)
    assert np.all(flex[2] == 0) and np.all(rate[2] == 0)
    assert np.all(out[2, :6] == 0)
