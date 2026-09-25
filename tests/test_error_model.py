from pathlib import Path

import numpy as np
import pytest
import yaml

from sins_feas.error_model import (
    child_seed,
    first_order_markov,
    load_error_model,
    psins_markov2,
)


def test_error_model_validates_vectors_sigma_and_tau(tmp_path):
    load_error_model("configs/error_model.yaml")
    base = yaml.safe_load(Path("configs/error_model.yaml").read_text())
    for path, value in (
        (("flexure", "sigma_arcmin"), [-1, 0, 0]),
        (("flexure", "tau_s"), [1, 0, 1]),
        (("imu", "gyro_arw_deg_sqrt_h"), [1, 2]),
    ):
        cfg = yaml.safe_load(yaml.safe_dump(base))
        cfg[path[0]][path[1]] = value
        source = tmp_path / f"{path[1]}.yaml"
        source.write_text(yaml.safe_dump(cfg))
        with pytest.raises(ValueError):
            load_error_model(source)


def test_child_seed_is_stable_and_independent_by_error_id():
    first = child_seed(7, "transfer", 3, "gyro")
    assert first == child_seed(7, "transfer", 3, "gyro")
    assert (
        len({first, child_seed(7, "transfer", 3, "accel"), child_seed(7, "coarse", 3, "gyro")}) == 3
    )


def test_first_order_markov_has_stationary_variance_and_lag_correlation():
    sigma = np.array([2.0, 2.0, 2.0])
    tau = np.array([3.0, 3.0, 3.0])
    values = first_order_markov(200_000, sigma, tau, 0.1, np.random.default_rng(42))
    assert np.std(values, axis=0) == pytest.approx(sigma, rel=0.025)
    correlation = np.corrcoef(values[:-1, 0], values[1:, 0])[0, 1]
    assert correlation == pytest.approx(np.exp(-0.1 / 3), rel=0.003)


def test_psins_markov2_matches_literal_reference_loop():
    count, dt = 120, 0.01
    sigma = np.array([1.0, 2.0, 3.0])
    tau = np.array([0.5, 0.7, 1.0])
    actual, rate = psins_markov2(count, sigma, tau, dt, np.random.default_rng(9))
    rng = np.random.default_rng(9)
    beta = 2.146 / tau
    scale = np.sqrt(4 * beta**3 * sigma**2 * dt**3)
    a1, a2 = 2 * (1 - beta * dt), -((1 - beta * dt) ** 2)
    burn = int(np.ceil(max(tau) / dt))
    reference = np.zeros((burn + count, 3))
    for index in range(burn + count):
        one = reference[index - 1] if index >= 1 else 0
        two = reference[index - 2] if index >= 2 else 0
        reference[index] = a1 * one + a2 * two + scale * rng.normal(size=3)
    assert np.array_equal(actual, reference[-count:])
    assert np.array_equal(rate, np.diff(reference, axis=0)[-count:] / dt)


def test_random_walk_increment_variance_scales_with_dt():
    rng = np.random.default_rng(1)
    sigma = 4.0
    fast = rng.normal(size=500_000) * sigma * np.sqrt(0.01)
    slow = rng.normal(size=500_000) * sigma * np.sqrt(0.04)
    assert np.var(slow) / np.var(fast) == pytest.approx(4.0, rel=0.02)
