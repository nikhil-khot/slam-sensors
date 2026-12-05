"""Seeded sensor noise model (Stage 3.1, Implementation Proposal 4.1). numpy only -- no ROS, no rosbags.

Used by inject_noise.py; tested by test_noise_model.py. Values and sources: README.md.

Every stream draws from its own generator, rng_for(seed, name), and always draws the same number of values per
message regardless of the data, so a given seed gives the same noise on every machine and changing one stream's
model never changes another stream's noise. NoiseParams.scaled(k) multiplies every noise magnitude by k (noise-level
sweep, Stage 6.4) without changing the random draws.
"""
import math
import zlib
from dataclasses import dataclass, fields, replace

import numpy as np


@dataclass(frozen=True)
class NoiseParams:
    # Wheel odometry (/odom): per-wheel scale error, redrawn every segment; occasional slip events
    wheel_scale_sigma: float = 0.02         # epsilon ~ N(0, sigma), wheel distance scaled by (1 + epsilon)
    wheel_scale_segment_s: float = 1.0      # a new epsilon pair every this many seconds
    slip_mean_interval_s: float = 20.0      # slip events: Poisson process with this mean spacing
    slip_duration_s: float = 0.3
    slip_drop_min: float = 0.3              # during a slip the reported distance drops by U(min, max)
    slip_drop_max: float = 0.6
    wheel_separation_m: float = 0.287       # TurtleBot3 Waffle (matches the robot model)
    # IMU (/imu)
    gyro_sigma: float = 2e-4                # rad/s, white noise per sample (all 3 axes)
    gyro_bias_sigma: float = 0.005          # rad/s, constant bias per seed and axis
    gyro_bias_walk: float = 1e-4            # rad/s/sqrt(s), slow random walk on top of the bias
    accel_sigma: float = 1.7e-2             # m/s^2, white noise per sample (all 3 axes)
    # Lidar (/scan) and depth camera (/camera/depth/image_raw)
    scan_sigma: float = 0.01                # m, per beam
    depth_sigma_rel: float = 0.01           # sigma = 0.01 * z per pixel
    depth_quantum_m: float = 0.001          # noisy depth is rounded to 1 mm, like a real RGB-D sensor

    # Magnitudes scaled by scaled(k); everything else (timing, geometry, quantisation) stays fixed.
    SCALED = ('wheel_scale_sigma', 'slip_drop_min', 'slip_drop_max', 'gyro_sigma', 'gyro_bias_sigma',
              'gyro_bias_walk', 'accel_sigma', 'scan_sigma', 'depth_sigma_rel')

    def scaled(self, k):
        if k < 0:
            raise ValueError('scale must be >= 0')
        new = {name: getattr(self, name) * k for name in self.SCALED}
        new['slip_drop_min'] = min(new['slip_drop_min'], 0.95)
        new['slip_drop_max'] = min(new['slip_drop_max'], 0.95)
        return replace(self, **new)

    def as_dict(self):
        return {f.name: getattr(self, f.name) for f in fields(self)}


def rng_for(seed, name):
    """Generator for one stream. crc32 (not hash(), which changes every run) keeps it identical everywhere."""
    return np.random.default_rng([int(seed), zlib.crc32(name.encode())])


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class OdomNoise:
    """Wheel odometry with per-wheel scale errors and slip events, applied to the clean odometry's own steps.

    Each message's pose step (relative to the previous message, in the robot's frame) is split into left/right
    wheel distances, each scaled by (1 + epsilon) and by (1 - drop) during a slip, then chained onto the previous
    noisy pose -- so the pose drifts like real odometry and, with zero noise, equals the clean pose exactly.
    The twist gets the same factors, so pose and twist stay consistent.
    """

    def __init__(self, params, seed, name='/odom'):
        self.p = params
        self.rng_scale = rng_for(seed, name + '#scale')
        self.rng_slip = rng_for(seed, name + '#slip')
        self.t0 = None
        self.segment = -1
        self.eps = (0.0, 0.0)
        self.next_slip = None
        self.slip_until = -math.inf
        self.slip_drop = 0.0
        self.slips = []                 # (start time, drop) of every slip event, for the summary / checks
        self.clean_prev = None
        self.noisy = None

    def _factors(self, t):
        """Left and right wheel factors at time t (s)."""
        if self.t0 is None:
            self.t0 = t
            self.next_slip = t + self.rng_slip.exponential(self.p.slip_mean_interval_s)
        seg = int((t - self.t0) // self.p.wheel_scale_segment_s)
        while self.segment < seg:       # one draw per segment, even for segments without a message
            self.segment += 1
            self.eps = tuple(self.rng_scale.standard_normal(2) * self.p.wheel_scale_sigma)
        while t >= self.next_slip:      # slip events in time order
            drop = self.rng_slip.uniform(self.p.slip_drop_min, self.p.slip_drop_max)
            self.slip_until, self.slip_drop = self.next_slip + self.p.slip_duration_s, drop
            self.slips.append((self.next_slip, drop))
            self.next_slip += self.rng_slip.exponential(self.p.slip_mean_interval_s)
        slip = 1.0 - self.slip_drop if t < self.slip_until else 1.0
        return (1.0 + self.eps[0]) * slip, (1.0 + self.eps[1]) * slip

    def _wheels(self, ds, dth, fl, fr):
        half = 0.5 * self.p.wheel_separation_m
        left, right = (ds - dth * half) * fl, (ds + dth * half) * fr
        return 0.5 * (left + right), (right - left) / self.p.wheel_separation_m

    def apply(self, t, x, y, yaw, v, w):
        """Clean pose (x, y, yaw) + twist (v, w) at time t -> noisy (x, y, yaw, v, w)."""
        fl, fr = self._factors(t)
        if self.clean_prev is None:
            self.noisy = (x, y, yaw)
        else:
            x0, y0, a0 = self.clean_prev
            dx, dy = x - x0, y - y0
            ds = math.cos(a0) * dx + math.sin(a0) * dy           # forward step in the robot's frame
            dl = -math.sin(a0) * dx + math.cos(a0) * dy          # sideways step (tiny), kept as is
            ds_n, dth_n = self._wheels(ds, wrap(yaw - a0), fl, fr)
            nx, ny, na = self.noisy
            self.noisy = (nx + math.cos(na) * ds_n - math.sin(na) * dl,
                          ny + math.sin(na) * ds_n + math.cos(na) * dl,
                          wrap(na + dth_n))
        self.clean_prev = (x, y, yaw)
        v_n, w_n = self._wheels(v, w, fl, fr)
        return (*self.noisy, v_n, w_n)


class ImuNoise:
    """Gyro: constant bias per seed + random walk + white noise. Accelerometer: white noise."""

    def __init__(self, params, seed, name='/imu'):
        self.p = params
        self.rng = rng_for(seed, name)
        self.bias = self.rng.standard_normal(3) * params.gyro_bias_sigma
        self.walk = np.zeros(3)
        self.t_prev = None

    def apply(self, t, gyro, accel):
        """gyro, accel: length-3 arrays (rad/s, m/s^2) at time t -> noisy copies."""
        dt = 0.0 if self.t_prev is None else max(t - self.t_prev, 0.0)
        self.t_prev = t
        draws = self.rng.standard_normal(9)                     # fixed number of draws per message
        self.walk = self.walk + draws[0:3] * self.p.gyro_bias_walk * math.sqrt(dt)
        gyro_n = np.asarray(gyro, float) + self.bias + self.walk + draws[3:6] * self.p.gyro_sigma
        accel_n = np.asarray(accel, float) + draws[6:9] * self.p.accel_sigma
        return gyro_n, accel_n


def scan_noise(rng, ranges, range_min, range_max, sigma):
    """Gaussian range noise on valid beams; beams with no return (inf/nan, outside the range) are kept."""
    r = np.asarray(ranges, dtype=np.float32)
    draws = rng.standard_normal(r.shape)
    valid = np.isfinite(r) & (r >= range_min) & (r <= range_max)
    out = r.copy()
    out[valid] = np.clip(r[valid] + draws[valid] * sigma, range_min, range_max)
    return out


def depth_noise(rng, depth, sigma_rel, quantum):
    """Depth (m, float32) + N(0, sigma_rel * z) on valid pixels, rounded to `quantum`; inf/nan/0 pixels kept."""
    d = np.asarray(depth, dtype=np.float32)
    draws = rng.standard_normal(d.shape)
    valid = np.isfinite(d) & (d > 0)
    noisy = d[valid] + draws[valid] * sigma_rel * d[valid]
    if quantum > 0:
        noisy = np.round(noisy / quantum) * quantum
    out = d.copy()
    out[valid] = np.maximum(noisy, quantum if quantum > 0 else 1e-6)
    return out
