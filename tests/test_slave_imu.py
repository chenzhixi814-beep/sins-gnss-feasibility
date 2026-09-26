"""Regression checks for the active slave IMU transformation interface."""

import numpy as np
import pytest

from sins_feas.slave_imu import generate_markov2, transfer_slave_imu


def _inputs(n=3):
    imu = np.zeros((n, 7))
    imu[:, 0] = 1.0
    imu[:, 3] = 2.0
    imu[:, 6] = np.arange(1, n + 1) * 0.01
    return imu, np.zeros((n, 3))


def test_markov2_seed_and_rate():
    args = (np.ones(3), np.array([0.5, 0.4, 1.0]), 0.01, 100)
    angle, rate = generate_markov2(*args, seed=7)
    second_angle, second_rate = generate_markov2(*args, seed=7)
    assert angle.shape == rate.shape == (100, 3)
    assert np.array_equal(angle, second_angle)
    assert np.array_equal(rate, second_rate)
    assert np.any(angle != 0)
    assert rate[1:] == pytest.approx(np.diff(angle, axis=0) / 0.01)


def test_markov2_zero_state_warmup_reference():
    sigma = np.array([1.0, 0.0, 0.0])
    tau = np.array([0.03, 0.03, 0.03])
    dt = 0.01
    n = 2
    angle, rate = generate_markov2(sigma, tau, dt, n, seed=7)
    noise = np.random.default_rng(7).standard_normal(5)
    beta = 2.146 / tau[0]
    a1 = 2 * (1 - beta * dt)
    a2 = -(1 - beta * dt) ** 2
    gain = np.sqrt(4 * beta**3 * sigma[0] ** 2 * dt**3)
    raw = np.zeros(5)
    for k in range(5):
        raw[k] = gain * noise[k]
        if k > 0:
            raw[k] += a1 * raw[k - 1]
        if k > 1:
            raw[k] += a2 * raw[k - 2]
    assert angle[:, 0] == pytest.approx(raw[-n:])
    assert rate[:, 0] == pytest.approx(np.diff(raw)[-n:] / dt)
    assert np.array_equal(angle[:, 1:], np.zeros((n, 2)))


def test_zero_transform_and_pure_mounting():
    imu, zeros = _inputs()
    out, quats = transfer_slave_imu(imu, zeros, np.zeros(3), zeros, zeros)
    assert np.array_equal(out, imu)
    assert np.allclose(quats, [1, 0, 0, 0])

    out, _ = transfer_slave_imu(imu, zeros, [0, 0, np.pi / 2], zeros, zeros)
    assert out[:, :3] == pytest.approx(np.tile([0, -1, 0], (3, 1)))
    assert out[:, 3:6] == pytest.approx(np.tile([0, -2, 0], (3, 1)))
    assert np.array_equal(out[:, 6], imu[:, 6])


def test_pure_flexure_and_gyro_only_rate():
    imu, zeros = _inputs()
    flex = np.tile([0, 0, np.pi / 2], (3, 1))
    rate = np.tile([0, 0, 5.0], (3, 1))
    out, _ = transfer_slave_imu(imu, zeros, np.zeros(3), flex, rate)
    assert out[:, :3] == pytest.approx(np.tile([0, -1, 0.05], (3, 1)))
    assert out[:, 3:6] == pytest.approx(np.tile([0, -2, 0], (3, 1)))


def test_mounting_then_flexure_order():
    imu, zeros = _inputs()
    mount = np.array([np.pi / 2, 0, 0])
    flex = np.tile([0, np.pi / 2, 0], (3, 1))
    out, quat = transfer_slave_imu(imu, zeros, mount, flex, zeros)
    # The conjugate of q_mount ⊗ q_flex maps master +x to slave +z.
    assert out[:, :3] == pytest.approx(np.tile([0, 0, 1], (3, 1)))
    assert np.allclose(np.linalg.norm(quat, axis=1), 1)


def test_transformed_increments_accept_slave_rfu_additive_errors():
    imu, att = _inputs(1)
    transformed, _ = transfer_slave_imu(
        imu, att, [0, 0, np.pi / 2], np.zeros((1, 3)), np.zeros((1, 3))
    )
    dt = imu[0, 6]
    gyro_deg_h = np.array([180 * 3600 / np.pi, 0, 0])
    accel_mps2 = np.array([1.0, 0, 0])
    slave_gyro = transformed[0, :3] + gyro_deg_h * np.pi / 180 / 3600 * dt
    slave_accel = transformed[0, 3:6] + accel_mps2 * dt
    assert slave_gyro == pytest.approx([0.01, -1, 0])
    assert slave_accel == pytest.approx([0.01, -2, 0])


def test_cutoff_clears_angle_and_rate_after_120_seconds():
    imu, zeros = _inputs()
    imu[:, 6] = [119.99, 120.0, 120.01]
    flex = np.tile([0, 0, np.pi / 2], (3, 1))
    rate = np.tile([0, 0, 5.0], (3, 1))
    out, quats = transfer_slave_imu(imu, zeros, np.zeros(3), flex, rate,
                                    active_until_s=120.0)
    assert np.array_equal(flex, np.tile([0, 0, np.pi / 2], (3, 1)))
    assert np.array_equal(rate, np.tile([0, 0, 5.0], (3, 1)))
    assert out[1, :3] == pytest.approx([0, -1, 0.05])
    assert out[2, :6] == pytest.approx(imu[2, :6])
    assert quats[2] == pytest.approx([1, 0, 0, 0])


def test_single_sample_uses_first_timestamp_as_interval():
    imu, att = _inputs(1)
    flex = np.array([[0, 0, np.pi / 2]])
    rate = np.array([[0, 0, 5.0]])
    out, _ = transfer_slave_imu(imu, att, np.zeros(3), flex, rate)
    assert out[0, :3] == pytest.approx([0, -1, 0.05])
    assert out[0, 3:6] == pytest.approx([0, -2, 0])
    imu[0, 6] = 0
    with pytest.raises(ValueError, match="positive spacing"):
        transfer_slave_imu(imu, att, np.zeros(3), flex, rate)
