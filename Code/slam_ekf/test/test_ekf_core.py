"""Unit tests for the EKF core (synthetic data):  python3 -m pytest Code/slam_ekf/test -q"""
import math

import numpy as np
import pytest

from slam_ekf.ekf_core import EkfCore, EkfParams, run, wrap


def simulate(duration, v_of_t, w_of_t, gyro_bias=0.0, gyro_noise=0.0, odom_w_err=lambda t: 0.0, seed=0):
    """True unicycle motion -> IMU messages at 200 Hz and odometry at ~29.4 Hz (dt 0.034 s, like the bags).
    odom_w_err(t): relative error of the wheel turn rate. Returns (messages, truth), truth = [(t, x, y, theta)] at
    every odometry message. Like the real runs, tests start with the robot standing still (see STILL)."""
    rng = np.random.default_rng(seed)
    msgs, truth = [], []
    x = y = th = 0.0
    t, dt = 0.0, 0.001
    next_imu, next_odom = 0.0, 0.0
    while t <= duration + 1e-9:
        v, w = v_of_t(t), w_of_t(t)
        if t >= next_imu - 1e-9:
            msgs.append(('imu', round(t, 6), w + gyro_bias + gyro_noise * rng.standard_normal(), 0.0))
            next_imu += 0.005
        if t >= next_odom - 1e-9:
            msgs.append(('odom', round(t, 6), v, w * (1.0 + odom_w_err(t))))
            truth.append((round(t, 6), x, y, th))
            next_odom += 0.034
        thm = th + 0.5 * w * dt
        x, y, th = x + v * math.cos(thm) * dt, y + v * math.sin(thm) * dt, th + w * dt
        t += dt
    return msgs, truth


STILL = 3.0      # s standing still at the start, like the route follower's start delay


def after_still(f):
    return lambda t: 0.0 if t < STILL else f(t)


def final_error(out, truth):
    t, x, y, th = out[-1][:4]
    tt, xt, yt, tht = truth[-1]
    assert t == tt
    return math.hypot(x - xt, y - yt), abs(wrap(th - tht))


def test_straight_line():
    msgs, truth = simulate(60.0, after_still(lambda t: 0.13), lambda t: 0.0)
    out, _ = run(msgs)
    pos, head = final_error(out, truth)
    assert pos < 0.01 and head < 1e-3                      # 7.8 m driven: < 1 cm, < 0.06 deg


def test_pure_rotation():
    msgs, truth = simulate(30.0, lambda t: 0.0, after_still(lambda t: 0.5))
    out, _ = run(msgs)
    pos, head = final_error(out, truth)
    assert pos < 1e-6                                      # turning on the spot: the robot must not move
    assert head < math.radians(0.5)


def test_constant_gyro_bias_recovered_within_30s():
    """Gyro biased by 0.01 rad/s, robot standing then driving a loop; the bias estimate converges within 30 s."""
    w = lambda t: 0.0 if t < 3.0 else 0.2 * math.sin(0.3 * t)
    msgs, _ = simulate(60.0, lambda t: 0.0 if t < 3.0 else 0.13, w, gyro_bias=0.01, gyro_noise=2e-4, seed=1)
    ekf = EkfCore()
    bias_at = {}
    for m in sorted(msgs, key=lambda m: (m[1], m[0] == 'odom')):
        (ekf.imu(m[1], m[2], m[3]) if m[0] == 'imu' else ekf.odom(m[1], m[2], m[3]))
        bias_at[round(m[1])] = ekf.bias
    assert bias_at[30] == pytest.approx(0.01, abs=1e-3)
    assert bias_at[60] == pytest.approx(0.01, abs=1e-3)


def test_gyro_beats_noisy_wheel_heading():
    """Wheel turn rate off by a random 5 % that changes every second (like the noise model's wheel errors):
    the EKF follows the gyro, so its heading error is far below that of the wheels alone."""
    err = np.random.default_rng(2).standard_normal(100) * 0.05
    msgs, truth = simulate(90.0, after_still(lambda t: 0.1), after_still(lambda t: 0.3),
                           odom_w_err=lambda t: err[int(t)], gyro_bias=0.005, gyro_noise=2e-4, seed=3)
    out, _ = run(msgs)
    _, head = final_error(out, truth)
    wheel_heading = sum(0.3 * err[int(t)] * 0.001 for t in np.arange(STILL, 90.0, 0.001))
    assert head < 0.2 * abs(wheel_heading)


def test_constant_wheel_error_is_indistinguishable_from_gyro_bias():
    """Documented limit: a wheel turn-rate error that never changes looks exactly like a gyro bias, so the
    estimate settles between the two; standing still (wheels report exactly 0) is what pins the bias down."""
    msgs, _ = simulate(120.0, after_still(lambda t: 0.1), after_still(lambda t: 0.1), odom_w_err=lambda t: 0.05)
    _, ekf = run(msgs)
    assert -0.005 <= ekf.bias <= 0.0                        # somewhere between "gyro right" and "wheels right"


def test_deterministic():
    msgs, _ = simulate(20.0, lambda t: 0.1, lambda t: 0.05 * math.cos(t), gyro_bias=0.004, gyro_noise=2e-4)
    a, _ = run(msgs)
    b, _ = run(list(reversed(msgs)))                        # input order does not matter: sorted by time
    assert a == b


def test_velocity_updates_do_not_move_the_pose():
    ekf = EkfCore()
    ekf.imu(0.0, 0.0)
    for k in range(1, 50):
        ekf.imu(k * 0.005, 0.0)
    before = ekf.pose
    ekf.odom(49 * 0.005, 0.3, 0.2)                          # a surprising wheel reading at the same time
    assert ekf.pose == before


def test_params_from_dict_ignores_ros_keys():
    p = EkfParams.from_dict({'odom_topic': '/odom', 'use_sim_time': True, 'gyro_sigma': 1e-3})
    assert p.gyro_sigma == 1e-3
