"""Unit tests for noise_model.py (numpy only):  python3 -m pytest Code/noise_injection -q"""
import math

import numpy as np
import pytest

from noise_model import ImuNoise, NoiseParams, OdomNoise, depth_noise, rng_for, scan_noise

P = NoiseParams()


def drive(odom, n=6000, dt=0.034, v=0.13, w=0.0):
    """Feed a clean straight/curved run (exact unicycle) through OdomNoise; return clean and noisy arrays."""
    x = y = a = 0.0
    clean, noisy = [], []
    for k in range(n):
        t = k * dt
        clean.append((x, y, a, v, w))
        noisy.append(odom.apply(t, x, y, a, v, w))
        am = a + w * dt / 2
        x, y, a = x + v * dt * math.cos(am), y + v * dt * math.sin(am), a + w * dt
    return np.array(clean), np.array(noisy)


def test_rng_streams_repeatable_and_independent():
    assert np.array_equal(rng_for(1, '/imu').standard_normal(5), rng_for(1, '/imu').standard_normal(5))
    assert not np.array_equal(rng_for(1, '/imu').standard_normal(5), rng_for(2, '/imu').standard_normal(5))
    assert not np.array_equal(rng_for(1, '/imu').standard_normal(5), rng_for(1, '/scan').standard_normal(5))


def test_scaled():
    assert P.scaled(2).gyro_sigma == 2 * P.gyro_sigma
    assert P.scaled(2).wheel_separation_m == P.wheel_separation_m      # geometry is not noise
    assert P.scaled(4).slip_drop_max <= 0.95                            # a slip never reverses the motion
    zero = P.scaled(0)
    assert zero.scan_sigma == 0 and zero.slip_drop_min == 0


def test_odom_zero_noise_reproduces_clean_pose():
    clean, noisy = drive(OdomNoise(P.scaled(0), seed=1), w=0.05)
    clean[:, 2] = np.angle(np.exp(1j * clean[:, 2]))          # headings compared within +-pi
    assert np.allclose(clean, noisy, atol=1e-9)


def test_odom_wheel_scale_and_drift():
    clean, noisy = drive(OdomNoise(NoiseParams(slip_mean_interval_s=1e12), seed=3))   # scale errors only
    ratio = noisy[:, 3] / clean[:, 3]                       # straight line: v ratio = mean of both wheel factors
    assert ratio.std() == pytest.approx(P.wheel_scale_sigma / math.sqrt(2), rel=0.2)
    assert np.all(np.diff(np.floor(np.arange(len(ratio)) * 0.034))[ratio[1:] != ratio[:-1]] == 1)  # per 1 s
    assert np.hypot(*(noisy[-1, :2] - clean[-1, :2])) > 0.01   # the pose drifts


def test_odom_slip_events():
    odom = OdomNoise(P, seed=5)
    clean, noisy = drive(odom, n=60000)                       # ~34 min
    rate = len(odom.slips) / (60000 * 0.034)
    assert rate == pytest.approx(1 / P.slip_mean_interval_s, rel=0.25)
    assert all(P.slip_drop_min <= d <= P.slip_drop_max for _, d in odom.slips)
    t0, drop = odom.slips[0]
    k = int(math.ceil(t0 / 0.034)) + 1                        # inside the first slip
    assert noisy[k, 3] / clean[k, 3] == pytest.approx(1 - drop, abs=0.1)


def test_odom_pose_consistent_with_twist():
    clean, noisy = drive(OdomNoise(P, seed=7), w=0.1)
    step = np.hypot(np.diff(noisy[:, 0]), np.diff(noisy[:, 1]))
    assert np.allclose(step, np.abs(noisy[1:, 3]) * 0.034, rtol=0.05, atol=1e-4)


def test_imu_bias_walk_white():
    imu = ImuNoise(P, seed=11)
    n, dt = 20000, 0.005
    out = np.array([imu.apply(k * dt, [0, 0, 0.3], [0, 0, 9.81])[0] for k in range(n)])
    err = out - [0, 0, 0.3]
    assert np.allclose(err[:200].mean(axis=0), imu.bias, atol=1e-3)                   # bias dominates at start
    white = np.diff(err, axis=0).std(axis=0) / math.sqrt(2)
    assert np.allclose(white, P.gyro_sigma, rtol=0.1)
    walk_end = err[-500:].mean(axis=0) - imu.bias                                      # ~sigma_walk * sqrt(100 s)
    assert np.all(np.abs(walk_end) < 6 * P.gyro_bias_walk * math.sqrt(n * dt))


def test_imu_bias_spread_over_seeds():
    biases = np.array([ImuNoise(P, seed=s).bias for s in range(1, 401)])
    assert biases.std() == pytest.approx(P.gyro_bias_sigma, rel=0.1)


def test_scan_noise():
    rng = np.random.default_rng(0)
    r = np.full(100000, 2.0, dtype=np.float32)
    r[:10] = np.inf
    r[10] = 0.05                      # below range_min: no return, unchanged
    out = scan_noise(rng, r, 0.12, 3.5, 0.01)
    assert np.all(np.isinf(out[:10])) and out[10] == np.float32(0.05)
    assert (out[11:] - 2.0).std() == pytest.approx(0.01, rel=0.05)
    assert out.dtype == np.float32
    near = scan_noise(rng, np.full(1000, 3.49, dtype=np.float32), 0.12, 3.5, 0.01)
    assert near.max() <= np.float32(3.5)


def test_depth_noise():
    rng = np.random.default_rng(0)
    d = np.full((480, 640), 3.0, dtype=np.float32)
    d[0, :] = np.inf
    out = depth_noise(rng, d, 0.01, 0.001)
    assert np.all(np.isinf(out[0]))
    rel = (out[1:] - 3.0) / 3.0
    assert rel.std() == pytest.approx(0.01, rel=0.05)
    assert np.allclose(out[1:] * 1000, np.round(out[1:] * 1000), atol=1e-2)   # on the 1 mm grid


def test_draw_count_independent_of_data():
    """The noise for a given message must not depend on how many beams/pixels were valid before it."""
    a, b = np.random.default_rng(4), np.random.default_rng(4)
    scan_noise(a, np.full(360, np.inf, dtype=np.float32), 0.12, 3.5, 0.01)
    scan_noise(b, np.full(360, 1.0, dtype=np.float32), 0.12, 3.5, 0.01)
    assert a.standard_normal() == b.standard_normal()
