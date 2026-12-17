"""Planar EKF fusing wheel odometry and the IMU gyro (Stage 3.2, Implementation Proposal 4.2). numpy only.

State  s = [x, y, theta, v, w, b]   (odom-frame pose, forward speed, yaw rate, gyro z bias)
Predict  at every IMU message: unicycle model; v, w and b random walks (optionally v driven by the IMU forward
         acceleration, use_accel -- off by default: tried, not better, see README).
Update   gyro z:            z = w + b                                   (every IMU message, 200 Hz)
         wheel odometry:    z = [v, w] from the odometry twist          (every odometry message, 30 Hz)
The odometry pose is not used: it is the same twist integrated, so it adds no information. Nothing measures the
pose directly, so velocity measurements correct only v, w and b (velocity_only_updates): letting them shift the
pose through the cross-covariances only adds jitter, because the wheel errors are correlated in time.
Optional slip gate (gate_chi2 > 0, meant for use_accel): a wheel speed far from the acceleration-based prediction
(a slip drops the wheel speed while the accelerometer sees no deceleration) is rejected by a Mahalanobis gate, for
at most `gate_max_reject_s` in a row.

Config F (Stage 6.1) adds a third input, the camera's visual odometry (VO): EkfCore.vo(t, x, y, theta).
         VO gives a pose in its own frame that drifts, so only its relative motion since a key pose `vo_interval_s`
         ago is used:    z = [forward, sideways, turn] since the key pose   (one update per interval, then a new key)
The filter keeps a copy ("clone") of its own pose at the key time together with the clone's covariance with the
state (stochastic cloning), so the update knows how uncertain its own motion since then is. Unlike the velocity
measurements this one does measure a displacement, so it may correct the pose. A VO motion that disagrees too much
(Mahalanobis gate `vo_gate_chi2`: e.g. a moving obstacle fills the image) is rejected. Without vo() calls (Config D)
nothing changes.

Feed messages in timestamp order (EkfCore.imu / EkfCore.odom / EkfCore.vo); the result then depends only on the data.
"""
import math
from dataclasses import dataclass, fields

import numpy as np

X, Y, TH, V, W, B = range(6)


@dataclass
class EkfParams:
    # Process noise (continuous-time spectral densities)
    accel_psd: float = 0.25              # (m/s^2)^2 * s: random walk of v (with use_accel: error of the IMU-driven v)
    yaw_accel_psd: float = 2.0 ** 2      # (rad/s^2)^2 * s: how fast w may change
    gyro_bias_psd: float = 1e-4 ** 2     # (rad/s)^2 / s: gyro bias random walk
    # Measurement noise (standard deviations)
    gyro_sigma: float = 2e-4             # rad/s
    odom_v_sigma_abs: float = 0.002      # m/s
    odom_v_sigma_rel: float = 0.03       # fraction of |v|
    odom_w_sigma_abs: float = 0.002      # rad/s
    odom_w_sigma_rel: float = 0.05       # fraction of |w|
    odom_w_sigma_from_v: float = 0.15    # rad/s per m/s of |v| (wheel scale errors turn the robot while driving)
    # Initial uncertainty
    init_bias_sigma: float = 0.02        # rad/s
    init_vel_sigma: float = 0.05
    # Slip gate on the odometry speed (chi-square, 1 dof); 0 disables it
    gate_chi2: float = 0.0
    gate_max_reject_s: float = 0.5
    # Structure switches (1 = on)
    use_accel: float = 0.0               # predict v with the IMU forward acceleration
    velocity_only_updates: float = 1.0   # velocity measurements do not shift the pose
    # Visual odometry (Config F only): standard deviation of its motion over one interval, and the outlier gate
    # (measured against ground truth on development seeds 11 + 12, not on the official seeds -- README)
    vo_interval_s: float = 3.0
    vo_sigma_forward: float = 0.042      # m
    vo_sigma_side: float = 0.108         # m
    vo_sigma_turn: float = 0.026         # rad
    vo_corr_side_turn: float = -0.91     # correlation of the sideways and turn errors (a camera mixes the two up)
    vo_gate_chi2: float = 16.27          # chi-square, 3 dof, 99.9 %; 0 disables it

    @classmethod
    def from_dict(cls, d):
        names = {f.name for f in fields(cls)}
        return cls(**{k: float(v) for k, v in d.items() if k in names})


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _rotate(a, x, y):
    c, s = math.cos(a), math.sin(a)
    return c * x - s * y, s * x + c * y


class EkfCore:
    def __init__(self, params=None):
        self.p = params or EkfParams()
        self.s = np.zeros(6)
        self.P = np.diag([0.0, 0.0, 0.0, self.p.init_vel_sigma ** 2, self.p.init_vel_sigma ** 2,
                          self.p.init_bias_sigma ** 2])
        self.t = None
        self.rejected_since = None       # time the current run of gated odometry speeds started
        self.n_rejected = 0
        self.accel = 0.0                 # last forward acceleration, held until the next IMU message
        # Visual odometry: key time, VO pose and own pose at the key, covariance of that clone and with the state
        self.key = None
        self.C = np.zeros((6, 3))        # cov(state, clone)
        self.Pc = np.zeros((3, 3))       # cov(clone)
        self.n_vo = self.n_vo_rejected = 0

    # ---- prediction -------------------------------------------------------------------------------------------
    def predict(self, t):
        if self.t is None:
            self.t = t
            return
        dt = t - self.t
        if dt <= 0.0:
            return
        self.t = t
        x, y, th, v, w, b = self.s
        thm = th + 0.5 * w * dt
        c, s = math.cos(thm), math.sin(thm)
        self.s[X] = x + v * c * dt
        self.s[Y] = y + v * s * dt
        self.s[TH] = wrap(th + w * dt)
        if self.p.use_accel:
            self.s[V] = v + self.accel * dt
        F = np.eye(6)
        F[X, TH], F[X, V], F[X, W] = -v * s * dt, c * dt, -0.5 * v * s * dt * dt
        F[Y, TH], F[Y, V], F[Y, W] = v * c * dt, s * dt, 0.5 * v * c * dt * dt
        F[TH, W] = dt
        Q = np.zeros((6, 6))
        Q[V, V], Q[W, W], Q[B, B] = self.p.accel_psd * dt, self.p.yaw_accel_psd * dt, self.p.gyro_bias_psd * dt
        self.P = F @ self.P @ F.T + Q
        if self.key is not None:
            self.C = F @ self.C

    # ---- updates ----------------------------------------------------------------------------------------------
    def _update(self, z, h, H, R):
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        if self.p.velocity_only_updates:
            K[[X, Y, TH], :] = 0.0                              # pose follows the velocities, never jumps
        self.s = self.s + K @ (z - h)
        self.s[TH] = wrap(self.s[TH])
        I_KH = np.eye(6) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T          # Joseph form: stays symmetric, positive
        if self.key is not None:
            self.C = I_KH @ self.C                              # the clone itself is never corrected

    def imu(self, t, gyro_z, accel_x=0.0):
        """One IMU message: predict to t, then fuse the gyro z rate (rad/s); accel_x (m/s^2, forward) drives v
        until the next IMU message."""
        self.predict(t)
        self.accel = accel_x
        H = np.zeros((1, 6))
        H[0, W] = H[0, B] = 1.0
        self._update(np.array([gyro_z]), np.array([self.s[W] + self.s[B]]), H, np.array([[self.p.gyro_sigma ** 2]]))

    def odom(self, t, v, w):
        """One wheel odometry message: predict to t, then fuse its forward speed v (m/s) and yaw rate w (rad/s)."""
        self.predict(t)
        p = self.p
        sv = p.odom_v_sigma_abs + p.odom_v_sigma_rel * abs(v)
        sw = p.odom_w_sigma_abs + p.odom_w_sigma_rel * abs(w) + p.odom_w_sigma_from_v * abs(v)
        # Slip gate on v: reject a wheel speed far from the prediction, but never for longer than gate_max_reject_s
        use_v = True
        if p.gate_chi2 > 0:
            innov = v - self.s[V]
            d2 = innov * innov / (self.P[V, V] + sv * sv)
            if d2 > p.gate_chi2:
                if self.rejected_since is None:
                    self.rejected_since = t
                if t - self.rejected_since <= p.gate_max_reject_s:
                    use_v = False
                    self.n_rejected += 1
            else:
                self.rejected_since = None
        if use_v:
            H = np.zeros((2, 6))
            H[0, V], H[1, W] = 1.0, 1.0
            self._update(np.array([v, w]), self.s[[V, W]].copy(), H, np.diag([sv * sv, sw * sw]))
        else:
            H = np.zeros((1, 6))
            H[0, W] = 1.0
            self._update(np.array([w]), np.array([self.s[W]]), H, np.array([[sw * sw]]))

    def vo(self, t, x, y, theta):
        """One visual-odometry pose (its own frame): predict to t; every vo_interval_s fuse the motion since the key pose."""
        self.predict(t)
        if self.key is not None and t - self.key[0] < self.p.vo_interval_s - 1e-6:
            return
        if self.key is not None:
            _, vx, vy, vth, cx, cy, cth = self.key
            # measured: VO motion since the key, in the robot's frame at the key
            z = np.array([*_rotate(-vth, x - vx, y - vy), wrap(theta - vth)])
            # expected: the filter's own motion since the key, in its frame at the key
            dx, dy = self.s[X] - cx, self.s[Y] - cy
            h = np.array([*_rotate(-cth, dx, dy), wrap(self.s[TH] - cth)])
            c, s = math.cos(cth), math.sin(cth)
            H = np.zeros((3, 6))
            H[0, X], H[0, Y], H[1, X], H[1, Y], H[2, TH] = c, s, -s, c, 1.0
            Hc = np.array([[-c, -s, h[1]], [s, -c, -h[0]], [0.0, 0.0, -1.0]])
            R = np.diag([self.p.vo_sigma_forward ** 2, self.p.vo_sigma_side ** 2, self.p.vo_sigma_turn ** 2])
            R[1, 2] = R[2, 1] = self.p.vo_corr_side_turn * self.p.vo_sigma_side * self.p.vo_sigma_turn
            innov = z - h
            innov[2] = wrap(innov[2])
            PHt = self.P @ H.T + self.C @ Hc.T
            S = H @ PHt + Hc @ (self.C.T @ H.T + self.Pc @ Hc.T) + R
            S_inv = np.linalg.inv(S)
            self.n_vo += 1
            if self.p.vo_gate_chi2 > 0 and innov @ S_inv @ innov > self.p.vo_gate_chi2:
                self.n_vo_rejected += 1
            else:
                K = PHt @ S_inv
                self.s = self.s + K @ innov
                self.s[TH] = wrap(self.s[TH])
                self.P = self.P - K @ S @ K.T
                self.P = 0.5 * (self.P + self.P.T)
        # new key pose: here and now
        self.key = (t, x, y, theta, *self.s[:3])
        self.C = self.P[:, :3].copy()
        self.Pc = self.P[:3, :3].copy()

    # ---- output -----------------------------------------------------------------------------------------------
    def set_pose(self, x, y, theta):
        self.s[X], self.s[Y], self.s[TH] = x, y, wrap(theta)

    @property
    def pose(self):
        return float(self.s[X]), float(self.s[Y]), float(self.s[TH])

    @property
    def velocity(self):
        return float(self.s[V]), float(self.s[W])

    @property
    def bias(self):
        return float(self.s[B])


def run(messages, params=None, initial_pose=(0.0, 0.0, 0.0)):
    """Run over ('imu', t, gyro_z, accel_x) / ('odom', t, v, w) / ('vo', t, x, y, theta) tuples (sorted here by time,
    stable) -> list of (t, x, y, theta, v, w, b), one per odometry message. Deterministic: same input, same output."""
    ekf = EkfCore(params)
    ekf.set_pose(*initial_pose)
    out = []
    order = {'imu': 0, 'odom': 1, 'vo': 2}
    for m in sorted(messages, key=lambda m: (m[1], order[m[0]])):
        if m[0] == 'imu':
            ekf.imu(m[1], m[2], m[3])
        elif m[0] == 'vo':
            ekf.vo(m[1], m[2], m[3], m[4])
        else:
            ekf.odom(m[1], m[2], m[3])
            out.append((m[1], *ekf.pose, *ekf.velocity, ekf.bias))
    return out, ekf
