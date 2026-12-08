"""Wheel odometry for a skid-steer / differential base (no ROS dependencies).

Does as much as possible with encoder data alone, so the downstream fusion node
(IMU + LiDAR + encoders) receives clean, well-characterised input:

* per-wheel scale calibration and effective track width,
* pose integrated from exact cumulative counters (quantisation does not accumulate),
* velocity estimated over a sliding window (differencing single frames of
  quantised counters is far too noisy),
* zero-velocity detection (standing still -> velocity exactly 0 with tiny covariance),
* a covariance model that reflects skid-steer physics: forward speed is trustworthy,
  yaw rate and lateral motion are not (slip), pose uncertainty grows with distance/rotation.
"""
import math
from collections import deque
from dataclasses import dataclass

UNMEASURED = 1e6   # covariance for axes the base cannot observe (z, roll, pitch)


@dataclass
class NoiseModel:
    """1-sigma noise parameters. Placeholders: tune them on the real robot."""
    # twist uncertainty while moving
    vx_floor: float = 0.01       # [m/s]
    vx_rel: float = 0.05         # fraction of |v|
    vy_floor: float = 0.01       # [m/s] lateral velocity is assumed to be 0
    vy_per_w: float = 0.10       # [m/s per rad/s] skid-steer lateral slip while turning
    wz_floor: float = 0.02       # [rad/s]
    wz_rel: float = 0.25         # fraction of |w| (skid-steer yaw is poor: trust the IMU)
    # twist uncertainty when standing still (zero-velocity update)
    stationary: float = 0.005    # [m/s, rad/s]
    # pose uncertainty growth
    long_per_m: float = 0.02     # along-track error per metre
    lat_per_m: float = 0.02      # cross-track error per metre
    yaw_per_rad: float = 0.15    # yaw error per rad of rotation (slip)
    yaw_per_m: float = 0.02      # yaw drift per metre travelled


class WheelOdometry:
    """Integrates left/right wheel distance readings into pose, velocity and covariances.

    odl/odr from the Cobra Flex are scaled by `unit_to_m` (0.01: cm -> m). By default they
    are treated as cumulative counters (`cumulative=True`); with False they are per-frame deltas.
    """

    def __init__(self, track_width: float, unit_to_m: float = 0.01,
                 scale_left: float = 1.0, scale_right: float = 1.0,
                 cumulative: bool = True, max_jump_m: float = 1.0,
                 velocity_window: float = 0.25, stationary_window: float = 0.30,
                 noise: NoiseModel = None):
        self.track = track_width
        self.unit = unit_to_m
        self.scale_l = scale_left
        self.scale_r = scale_right
        self.cumulative = cumulative
        self.max_jump = max_jump_m
        self.vwin = velocity_window
        self.swin = stationary_window
        self.noise = noise or NoiseModel()

        # pose
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.distance = 0.0          # total path length [m]
        # velocity (robot frame)
        self.v = 0.0
        self.w = 0.0
        self.v_left = 0.0
        self.v_right = 0.0
        self.stationary = False
        # diagnostics
        self.min_step_m = math.inf   # smallest non-zero counter step seen = encoder resolution

        self._pxx = self._pyy = 1e-6
        self._pxy = 0.0
        self._pyaw = 1e-6
        self._left_m = 0.0
        self._right_m = 0.0
        self._prev_raw = None
        self._started = False
        self._last_t = None
        self._win = deque()          # (t, left_m, right_m)

    # ------------------------------------------------------------------ update
    def update(self, odl: float, odr: float, t: float) -> bool:
        """Feed one reading stamped t [s]. Returns True if the state was updated."""
        if self._last_t is not None and t <= self._last_t:
            return False

        if self.cumulative:
            if self._prev_raw is None:
                self._prev_raw = (odl, odr)
                self._reset_window(t)
                return False
            raw_dl, raw_dr = odl - self._prev_raw[0], odr - self._prev_raw[1]
            self._prev_raw = (odl, odr)
        else:
            if not self._started:
                self._started = True
                self._reset_window(t)
                return False
            raw_dl, raw_dr = odl, odr

        for step in (raw_dl, raw_dr):
            if step != 0:
                self.min_step_m = min(self.min_step_m, abs(step) * self.unit)

        dl = raw_dl * self.unit * self.scale_l
        dr = raw_dr * self.unit * self.scale_r
        if abs(dl) > self.max_jump or abs(dr) > self.max_jump:
            # firmware counters were reset (or many frames were lost): re-baseline
            self._reset_window(t)
            return False

        ds = (dl + dr) / 2.0
        dyaw = (dr - dl) / self.track
        heading = self.yaw + dyaw / 2.0
        self.x += ds * math.cos(heading)
        self.y += ds * math.sin(heading)
        self.yaw = math.atan2(math.sin(self.yaw + dyaw), math.cos(self.yaw + dyaw))
        self.distance += abs(ds)
        self._left_m += dl
        self._right_m += dr
        self._grow_pose_covariance(ds, dyaw, heading)

        self._win.append((t, self._left_m, self._right_m))
        keep_from = t - max(self.vwin, self.swin) - 1e-9
        while len(self._win) > 2 and self._win[1][0] < keep_from:
            self._win.popleft()
        self._last_t = t
        self._estimate_velocity(t)
        return True

    # ---------------------------------------------------------------- internals
    def _reset_window(self, t):
        self._win.clear()
        self._win.append((t, self._left_m, self._right_m))
        self._last_t = t

    def _reference(self, t, window):
        """Oldest stored sample that is at most `window` old (but never the newest one)."""
        samples = list(self._win)
        cutoff = t - window - 1e-9
        for i, s in enumerate(samples):
            if s[0] >= cutoff:
                return samples[min(i, len(samples) - 2)]
        return samples[-2]

    def _estimate_velocity(self, t):
        ref = self._reference(t, self.vwin)
        span = t - ref[0]
        if span > 0.0:
            self.v_left = (self._left_m - ref[1]) / span
            self.v_right = (self._right_m - ref[2]) / span
        self.v = (self.v_left + self.v_right) / 2.0
        self.w = (self.v_right - self.v_left) / self.track

        ref = self._reference(t, self.swin)
        unchanged = (abs(self._left_m - ref[1]) < 1e-9 and abs(self._right_m - ref[2]) < 1e-9)
        self.stationary = unchanged and (t - ref[0]) >= 0.6 * self.swin
        if self.stationary:
            self.v = self.w = self.v_left = self.v_right = 0.0

    def _grow_pose_covariance(self, ds, dyaw, heading):
        n = self.noise
        s_long = n.long_per_m * abs(ds)
        s_lat = n.lat_per_m * abs(ds)
        s_yaw = n.yaw_per_rad * abs(dyaw) + n.yaw_per_m * abs(ds)
        c, s = math.cos(heading), math.sin(heading)
        self._pxx += (c * s_long) ** 2 + (s * s_lat) ** 2
        self._pyy += (s * s_long) ** 2 + (c * s_lat) ** 2
        self._pxy += c * s * (s_long ** 2 - s_lat ** 2)
        self._pyaw += s_yaw ** 2

    # -------------------------------------------------------------- covariances
    def pose_covariance(self):
        """Row-major 6x6 (x, y, z, roll, pitch, yaw) for nav_msgs/Odometry."""
        cov = [0.0] * 36
        cov[0], cov[1], cov[6], cov[7] = self._pxx, self._pxy, self._pxy, self._pyy
        cov[14] = cov[21] = cov[28] = UNMEASURED
        cov[35] = self._pyaw
        return cov

    def twist_covariance(self):
        n = self.noise
        if self.stationary:
            s_v = s_y = s_w = n.stationary
        else:
            s_v = n.vx_floor + n.vx_rel * abs(self.v)
            s_y = n.vy_floor + n.vy_per_w * abs(self.w)
            s_w = n.wz_floor + n.wz_rel * abs(self.w)
        cov = [0.0] * 36
        cov[0], cov[7] = s_v ** 2, s_y ** 2
        cov[14] = cov[21] = cov[28] = UNMEASURED
        cov[35] = s_w ** 2
        return cov
