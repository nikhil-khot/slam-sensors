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


# ---- visual odometry (Config F) --------------------------------------------------------------------------------------
def add_vo(msgs, truth, every=2, frame=(0.0, 0.0, 0.0), err=lambda t: 0.0):
    """VO poses = the true poses, seen in a VO frame placed at `frame`, with the distance error err(t) along x."""
    fx, fy, fa = frame
    c, s = math.cos(fa), math.sin(fa)
    vo = [('vo', t, fx + c * (x + err(t)) - s * y, fy + s * (x + err(t)) + c * y, wrap(th + fa))
          for t, x, y, th in truth[::every]]
    return msgs + vo


VO_GOOD = dict(vo_sigma_forward=0.001, vo_sigma_side=0.001, vo_sigma_turn=0.001, vo_gate_chi2=0.0)


def test_vo_corrects_a_wheel_distance_error():
    """Wheels report 5 % too little distance; accurate VO (in a shifted, turned frame) pulls the distance back."""
    msgs, truth = simulate(60.0, after_still(lambda t: 0.13), after_still(lambda t: 0.02))
    short = [(m[0], m[1], 0.95 * m[2], m[3]) if m[0] == 'odom' else m for m in msgs]
    without, _ = run(short)
    with_vo, ekf = run(add_vo(short, truth, frame=(3.0, -1.0, 1.0)), EkfParams(**VO_GOOD))
    assert final_error(without, truth)[0] > 0.2
    assert final_error(with_vo, truth)[0] < 0.1 * final_error(without, truth)[0]
    assert ekf.n_vo == int(60.0 / ekf.p.vo_interval_s) - 1      # the first VO pose only sets the key


def test_vo_linked_sideways_and_turn_errors():
    """A camera that mistakes turning for sidestepping: told about that link, the filter trusts the pair's good
    combination and ends with a smaller heading error than when it takes the two errors as independent."""
    msgs, truth = simulate(60.0, after_still(lambda t: 0.13), lambda t: 0.0)
    turned = [(m[0], m[1], m[2] + 0.002, m[3]) if m[0] == 'imu' and m[1] > 20.0 else m for m in msgs]   # gyro drifts
    wobble = add_vo(turned, [(t, x, y - 4.0 * 0.02 * math.sin(t), 0.02 * math.sin(t)) for t, x, y, _ in truth])
    errs = [final_error(run(wobble, EkfParams(vo_corr_side_turn=c))[0], truth)[1] for c in (-0.95, 0.0)]
    assert abs(errs[0]) < abs(errs[1])


def test_vo_with_a_large_sigma_changes_almost_nothing():
    msgs, truth = simulate(30.0, after_still(lambda t: 0.13), lambda t: 0.0)
    a, _ = run(msgs)
    vague = EkfParams(vo_sigma_forward=10.0, vo_sigma_side=10.0, vo_sigma_turn=10.0)
    b, _ = run(add_vo(msgs, truth, err=lambda t: 0.1 * math.sin(t)), vague)
    assert math.hypot(a[-1][1] - b[-1][1], a[-1][2] - b[-1][2]) < 1e-4


def test_vo_jump_is_rejected():
    """VO jumps by 0.7 m for 10 s (a moving obstacle fills the image): the gate rejects both edges of the jump."""
    msgs, truth = simulate(60.0, after_still(lambda t: 0.13), lambda t: 0.0)
    out, ekf = run(add_vo(msgs, truth, err=lambda t: 0.7 if 30.0 < t < 40.0 else 0.0))
    assert ekf.n_vo_rejected == 2
    assert final_error(out, truth)[0] < 0.02


def test_without_vo_the_filter_is_unchanged():
    """Config D never calls vo(): the clone is never created and the covariance stays that of the plain filter."""
    msgs, _ = simulate(20.0, after_still(lambda t: 0.13), after_still(lambda t: 0.1))
    _, ekf = run(msgs)
    assert ekf.key is None and not ekf.C.any()
