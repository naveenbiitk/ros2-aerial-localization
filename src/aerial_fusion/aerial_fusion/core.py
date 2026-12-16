"""
Fault-tolerant fusion of LiDAR odometry, aircraft velocity and GNSS.

This file has no ROS dependency, so it can be tested and replayed offline.

Aircraft velocity (ENU) drives the motion and LiDAR odometry corrects it with
relative displacements. Because only displacements are used, a jump or restart
of the LiDAR odometry never appears in the output. Before a displacement is
used, it is compared with the aircraft velocity over several time windows. If
they disagree, a second velocity source (the GNSS receiver) decides which one
to distrust. GNSS position only moves a separate, slow map offset.

The aircraft compass can be wrong, and then its attitude and its velocity are
turned by the same angle. A sudden heading change that the gyro does not see is
taken out, so the odom frame never turns. A constant heading error is found by
comparing the direction of travel with the GNSS receiver. It only turns the map
frame: map = turn(yaw_error) * odom + offset.
"""
from bisect import bisect_left, bisect_right
from dataclasses import dataclass
import math

import numpy as np

TRACKING = 'tracking'
DEGRADED = 'degraded'


@dataclass
class Params:
    """Settings. Distances in metres, times in seconds, angles in degrees."""

    mount_ypr_deg: tuple = (0.0, 0.0, 0.0)  # LiDAR IMU to aircraft body
    heading_time: float = 20.0
    windows: tuple = (0.5, 1.0, 3.0, 10.0)
    gate_floor: float = 0.3
    gate_speed: float = 0.4
    gate_ratio: float = 0.2
    recover_time: float = 3.0
    max_lidar_gap: float = 0.35
    max_lag: float = 1.0
    velocity_noise: float = 0.15
    velocity_noise_suspect: float = 1.0
    bias_sigma: float = 0.03
    bias_time: float = 60.0
    lidar_noise: float = 0.02
    lidar_noise_ratio: float = 0.02
    gnss_sigma_floor: float = 5.0
    gnss_time: float = 60.0
    gnss_gate: float = 15.0
    heading_jump_deg: float = 10.0  # attitude against gyro, within 1 s
    heading_error_deg: float = 15.0  # aircraft against second velocity
    heading_distance: float = 4.0  # horizontal travel needed to compare
    second_velocity_gate: float = 0.5  # reported sigma, metres per second


def quat_to_matrix(q):
    """Convert an (x, y, z, w) quaternion to a rotation matrix."""
    x, y, z, w = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def matrix_to_quat(m):
    """Convert a rotation matrix to an (x, y, z, w) quaternion."""
    trace = m[0, 0] + m[1, 1] + m[2, 2]
    if trace > 0:
        s = 2 * math.sqrt(1 + trace)
        q = np.array([m[2, 1] - m[1, 2], m[0, 2] - m[2, 0],
                      m[1, 0] - m[0, 1], s * s / 4]) / s
    else:
        i = int(np.argmax(np.diag(m)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2 * math.sqrt(1 + m[i, i] - m[j, j] - m[k, k])
        q = np.empty(4)
        q[i], q[j] = s / 4, (m[j, i] + m[i, j]) / s
        q[k], q[3] = (m[k, i] + m[i, k]) / s, (m[k, j] - m[j, k]) / s
    q /= np.linalg.norm(q)
    return q if q[3] >= 0 else -q


def ypr_to_matrix(yaw, pitch, roll):
    """Build a rotation matrix from yaw, pitch and roll in degrees."""
    cy, cp, cr = (math.cos(math.radians(a)) for a in (yaw, pitch, roll))
    sy, sp, sr = (math.sin(math.radians(a)) for a in (yaw, pitch, roll))
    return (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
            @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
            @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))


def project_rotation(m):
    """Return the rotation matrix closest to m."""
    u, _, vt = np.linalg.svd(m)
    return u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt


def valid_fix(latitude, longitude, status=0):
    """Reject fixes that are missing, not finite or the 0, 0 placeholder."""
    return (status >= 0 and math.isfinite(latitude)
            and math.isfinite(longitude)
            and (abs(latitude) > 1e-3 or abs(longitude) > 1e-3))


def wrap(angle):
    """Wrap an angle in radians to +-pi."""
    return (angle + math.pi) % (2 * math.pi) - math.pi


def yaw_matrix(yaw):
    """Build a rotation about the vertical axis. The angle is in radians."""
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def rotation_vector_matrix(v):
    """Build the rotation matrix of a rotation vector in radians."""
    angle = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    k = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    if angle < 1e-6:
        return np.eye(3) + k
    return (np.eye(3) + math.sin(angle) / angle * k
            + (1 - math.cos(angle)) / angle ** 2 * (k @ k))


class VelocityTrack:
    """Velocity samples with their running integral."""

    def __init__(self, keep=20.0, max_gap=0.5):
        self.keep, self.max_gap = keep, max_gap
        self.t, self.v, self.s, self.gap = [], [], [], []

    def add(self, t, v):
        """Add a sample. Return False if it is late or not finite."""
        v = np.asarray(v, float)
        if not np.all(np.isfinite(v)) or (self.t and t <= self.t[-1]):
            return False
        if self.t:
            dt = t - self.t[-1]
            self.s.append(self.s[-1] + 0.5 * dt * (v + self.v[-1]))
            self.gap.append(self.gap[-1] + (dt > self.max_gap))
        else:
            self.s.append(np.zeros(3))
            self.gap.append(0)
        self.t.append(t)
        self.v.append(v)
        if self.t[-1] - self.t[0] > 2 * self.keep:
            n = bisect_left(self.t, self.t[-1] - self.keep)
            for a in (self.t, self.v, self.s, self.gap):
                del a[:n]
        return True

    def integral(self, t):
        """Return the integral at t, holding the last velocity briefly."""
        i = bisect_right(self.t, t) - 1
        if i < 0:
            return None
        dt = t - self.t[i]
        if i == len(self.t) - 1:
            return self.s[i] + self.v[i] * dt if dt <= self.max_gap else None
        a = dt / (self.t[i + 1] - self.t[i])
        v = self.v[i] + a * (self.v[i + 1] - self.v[i])
        return self.s[i] + 0.5 * dt * (self.v[i] + v)

    def displacement(self, t0, t1):
        """Return the displacement from t0 to t1, or None if not covered."""
        a, b = self.integral(t0), self.integral(t1)
        if a is None or b is None:
            return None
        i0 = bisect_right(self.t, t0) - 1
        i1 = min(bisect_left(self.t, t1), len(self.t) - 1)
        return b - a if self.gap[i0] == self.gap[i1] else None


class FusionCore:
    """Nine-state filter: position, velocity bias, position at last LiDAR."""

    def __init__(self, params=None):
        self.p = params or Params()
        self.mount = ypr_to_matrix(*self.p.mount_ypr_deg)
        self.velocity = VelocityTrack()
        self.second = VelocityTrack()
        self.attitude_t, self.attitude = [], []
        self.x = np.zeros(9)
        self.cov = np.diag([1e-6] * 3 + [self.p.bias_sigma ** 2] * 3
                           + [1e-6] * 3)
        self.t = None
        self.heading = None
        self.rotation = np.eye(3)
        self.last_lidar = None
        self.history = []
        self.state = DEGRADED
        self.agree_since = None
        self.suspect_velocity = False
        self.offset = np.zeros(3)
        self.gnss_start = None
        self.gnss_t = None
        self.counts = {'lidar_used': 0, 'lidar_rejected': 0, 'faults': 0,
                       'gnss_used': 0, 'gnss_rejected': 0, 'stale': 0,
                       'heading_jumps': 0, 'heading_fixes': 0}
        # Headings in radians. yaw_jump is added to the aircraft attitude and
        # velocity. yaw_error turns the odom frame into the map frame.
        self.jumps = [(-math.inf, 0.0)]  # (valid from, yaw_jump)
        self.yaw_error = 0.0
        self.gyro_t = None
        self.gyro_rate = np.zeros(3)
        self.gyro_rotation = np.eye(3)
        self.gyro_track = []  # (t, integrated rotation, rate up to t)
        self.heading_gaps = []  # (t, attitude, integrated rotation)
        self.settle_until = -math.inf
        self.checked_t = -math.inf  # newest attitude compared with the gyro
        self.heading_steady = False  # the gyro confirms the attitude
        self.yaw_votes = []  # (t, yaw)
        self.gnss_track = []  # (t, odom position, GNSS position)

    @property
    def yaw_jump(self):
        """Return the newest heading jump correction in radians."""
        return self.jumps[-1][1]

    def _jump_at(self, t):
        return next((y for t0, y in reversed(self.jumps) if t0 <= t),
                    self.jumps[0][1])

    def add_velocity(self, t, v):
        """Add an aircraft velocity sample in ENU."""
        v = yaw_matrix(self._jump_at(t)) @ np.asarray(v, float)
        ok = self.velocity.add(t, v)
        if ok and self.t is None:
            self.t = t
        elif ok and t - self.t > self.p.max_lag:
            # No LiDAR for a while. Keep moving on velocity, but stay a
            # little behind so that a late scan can still be used.
            self._fault()
            self._advance(t - 0.5 * self.p.max_lag)
        return ok

    def add_second_velocity(self, t, v, sigma=0.0):
        """Add a velocity sample from an independent receiver in ENU."""
        if not sigma <= self.p.second_velocity_gate:  # also rejects NaN
            return False
        ok = self.second.add(t, v)
        if ok and (not self.yaw_votes or t - self.yaw_votes[-1][0] >= 1.0):
            self._check_heading(t)
        return ok

    def add_gyro(self, t, rate):
        """Add the angular rate of the LiDAR IMU in rad/s, in its own axes."""
        rate = np.asarray(rate, float)
        if not np.all(np.isfinite(rate)) or (
                self.gyro_t is not None and t <= self.gyro_t):
            return
        mean = rate
        if self.gyro_t is None or t - self.gyro_t > 0.5:
            self.gyro_track, self.heading_gaps = [], []  # start again
        else:
            mean = 0.5 * (rate + self.gyro_rate)
            self.gyro_rotation = self.gyro_rotation @ rotation_vector_matrix(
                mean * (t - self.gyro_t))
        self.gyro_t, self.gyro_rate = t, rate
        self.gyro_track.append((t, self.gyro_rotation, mean))
        if len(self.gyro_track) > 400:
            self.gyro_rotation = project_rotation(self.gyro_rotation)
            del self.gyro_track[:200]
        self._check_jump()

    def _gyro_at(self, t):
        """Return the integrated gyro rotation at t, or None."""
        if not self.gyro_track or t < self.gyro_track[0][0]:
            return None
        dt = t - self.gyro_t
        if dt >= 0:  # the gyro message may be a little late
            return (self.gyro_rotation @ rotation_vector_matrix(
                self.gyro_rate * dt) if dt <= 0.03 else None)
        i = bisect_right(self.gyro_track, t, key=lambda g: g[0]) - 1
        return self.gyro_track[i][1] @ rotation_vector_matrix(
            self.gyro_track[i + 1][2] * (t - self.gyro_track[i][0]))

    def _check_jump(self):
        """Compare the newest attitude with the one the gyro predicts."""
        if not self.attitude_t or self.attitude_t[-1] <= self.checked_t:
            return
        t = self.attitude_t[-1]
        gyro = self._gyro_at(t)
        if gyro is None:
            return
        attitude = quat_to_matrix(self.attitude[-1])
        while self.heading_gaps and self.heading_gaps[0][0] < t - 1.0:
            self.heading_gaps.pop(0)
        self.checked_t = t
        if not self.heading_gaps:
            self.heading_gaps = [(t, attitude, gyro)]
            self.heading_steady = False  # nothing to compare with yet
            return
        _, attitude0, gyro0 = self.heading_gaps[0]
        predicted = (attitude0 @ self.mount @ gyro0.T @ gyro @ self.mount.T)
        error = attitude @ predicted.T
        jump = math.atan2(error[1, 0] - error[0, 1],
                          error[0, 0] + error[1, 1])
        limit = math.radians(self.p.heading_jump_deg)
        started, settling = abs(jump) > limit, t < self.settle_until
        self.heading_steady = (
            abs(jump) < 0.4 * limit and not settling
            and (self.heading_steady or t - self.heading_gaps[0][0] > 0.4))
        if started or settling:
            if not settling:
                self.counts['heading_jumps'] += 1
            if started:  # the rest of the jump may still follow
                self.settle_until = t + 1.0
            self.jumps = self.jumps[-200:] + [
                (t, wrap(self.yaw_jump - jump))]
            self.heading_gaps = [(t, attitude, gyro)]
            self.yaw_votes = []
        elif t - self.heading_gaps[-1][0] >= 0.05:
            self.heading_gaps.append((t, attitude, gyro))

    def _gnss_displacement(self, t0, t1):
        """Return the GNSS position change between two times, or None."""
        near = []
        for t in (t0, t1):
            g = min(self.gnss_track, key=lambda g: abs(g[0] - t), default=None)
            if g is None or abs(g[0] - t) > 0.5:
                return None
            near.append(g[2])
        return near[1] - near[0]

    def _check_heading(self, t):
        """
        Find a constant heading error from the direction of travel.

        GNSS velocity and GNSS position must both show it. One of them alone
        may be a receiver fault.
        """
        if self.yaw_votes and t - self.yaw_votes[-1][0] > 5.0:
            self.yaw_votes = []
        turn = yaw_matrix(self.yaw_error)
        for w in (5.0, 10.0):
            air = self.velocity.displacement(t - w, t)
            other = self.second.displacement(t - w, t)
            fixes = self._gnss_displacement(t - w, t)
            if air is None or other is None or fixes is None:
                continue
            air = turn @ air
            a, b, c = (np.linalg.norm(d[:2]) for d in (air, other, fixes))
            if min(a, b, c) < max(self.p.heading_distance,
                                  0.7 * max(a, b, c)):
                continue
            yaw, check = (math.atan2(air[0] * d[1] - air[1] * d[0],
                                     air[0] * d[0] + air[1] * d[1])
                          for d in (other, fixes))
            break
        else:
            return
        limit = math.radians(self.p.heading_error_deg)
        if (min(abs(yaw), abs(check)) < limit
                or abs(wrap(yaw - check)) > limit):
            self.yaw_votes = []
            return
        self.yaw_votes = self.yaw_votes[-4:] + [(t, yaw)]
        yaws = [y for _, y in self.yaw_votes]
        middle = yaws[len(yaws) // 2]
        if len(yaws) < 5 or max(abs(wrap(y - middle)) for y in yaws) > 0.2:
            return
        self.yaw_error = wrap(self.yaw_error + middle + float(
            np.mean([wrap(y - middle) for y in yaws])))
        self.counts['heading_fixes'] += 1
        self.yaw_votes = []
        # The whole path turns in the map. Anchor it to the recent fixes if
        # most of them agree, or else keep the current map position.
        here = self.gnss_track[-1][1]
        before = turn @ here + self.offset
        turn = yaw_matrix(self.yaw_error)
        offsets = np.array([g[2] - turn @ g[1] for g in self.gnss_track])
        anchor = np.median(offsets, axis=0)
        near = np.linalg.norm((offsets - anchor)[:, :2], axis=1) < 5.0
        if near.mean() < 0.7:
            anchor = before - turn @ here
        self.offset[:2] = anchor[:2]  # a turn does not change the height

    def add_attitude(self, t, q):
        """Add the aircraft body to ENU attitude."""
        q = np.asarray(q, float)
        if not np.all(np.isfinite(q)) or np.linalg.norm(q) < 0.5:
            return
        if self.attitude_t and t <= self.attitude_t[-1]:
            return
        self.attitude_t.append(t)
        self.attitude.append(q)
        self._check_jump()
        if len(self.attitude_t) > 2000:
            del self.attitude_t[:1000], self.attitude[:1000]

    def _nearest_attitude(self, t):
        i = bisect_left(self.attitude_t, t)
        near = [j for j in (i - 1, i) if 0 <= j < len(self.attitude_t)]
        if not near:
            return None
        j = min(near, key=lambda k: abs(self.attitude_t[k] - t))
        return j if abs(self.attitude_t[j] - t) <= 0.1 else None

    def _body_rotation(self, t):
        j = self._nearest_attitude(t)
        if j is None:
            return None
        return (yaw_matrix(self._jump_at(self.attitude_t[j]))
                @ quat_to_matrix(self.attitude[j]))

    def lidar_rotation(self, t):
        """
        Return the LiDAR IMU to odom rotation for Point-LIO, or None.

        It is None while the aircraft heading is jumping, or when the gyro has
        not confirmed the attitude yet.
        """
        j = self._nearest_attitude(t)
        if (j is None or not self.heading_steady
                or self.attitude_t[j] > self.checked_t):
            return None
        return self._body_rotation(t) @ self.mount

    def _advance(self, t):
        """Move the filter to time t using aircraft velocity."""
        if self.t is None or t <= self.t:
            return
        d = self.velocity.displacement(self.t, t)
        dt = t - self.t
        noise = (self.p.velocity_noise_suspect if self.suspect_velocity
                 else self.p.velocity_noise)
        if d is None:  # velocity outage: hold position, admit we may move
            d, noise = self.x[3:6] * dt, 3.0
        f = np.eye(9)
        decay = math.exp(-dt / self.p.bias_time)  # bias returns to zero
        f[0:3, 3:6] = -np.eye(3) * dt
        f[3:6, 3:6] = np.eye(3) * decay
        self.x[0:3] += d - self.x[3:6] * dt
        self.x[3:6] *= decay
        self.cov = f @ self.cov @ f.T
        self.cov[range(3), range(3)] += noise ** 2 * dt
        self.cov[range(3, 6), range(3, 6)] += (
            self.p.bias_sigma ** 2 * (1 - decay ** 2))
        self.t = t

    def _clone(self):
        self.x[6:9] = self.x[0:3]
        self.cov[6:9, :] = self.cov[0:3, :]
        self.cov[:, 6:9] = self.cov[:, 0:3]

    def _gate(self, w, moved):
        return (self.p.gate_floor + self.p.gate_speed * w ** 0.5
                + self.p.gate_ratio * moved)

    def _check(self, t):
        """
        Compare recent motion with the aircraft velocity.

        Return (LiDAR good, velocity suspect, longest window checked).
        """
        good, suspect, checked = True, False, 0.0
        for w in self.p.windows:
            old = next((h for h in self.history if h[0] >= t - w - 0.06),
                       None)
            if old is None or t - old[0] < 0.8 * w:
                continue
            w = t - old[0]
            lidar = self.history[-1][1] - old[1]
            air = self.velocity.displacement(old[0], t)
            if air is None:
                continue
            checked = max(checked, w)
            gate = self._gate(w, np.linalg.norm(air))
            if np.linalg.norm(lidar - air) <= gate:
                continue
            other = self.second.displacement(old[0], t)
            if other is not None:
                other = yaw_matrix(-self.yaw_error) @ other
            if (other is not None
                    and np.linalg.norm(lidar - other) <= gate
                    and np.linalg.norm(air - other) > gate):
                suspect = True
            else:
                good = False
        return good, suspect, checked

    def add_lidar(self, t, position, quaternion):
        """Add a LiDAR odometry pose given in its own frame."""
        position = np.asarray(position, float)
        quaternion = np.asarray(quaternion, float)
        if (not np.all(np.isfinite(position))
                or not np.all(np.isfinite(quaternion))
                or np.linalg.norm(quaternion) < 0.5):
            self._fault()
            return False
        if self.t is None or t <= self.t:
            self.counts['stale'] += 1
            return False
        body = self._body_rotation(t)
        rot = quat_to_matrix(quaternion)
        if body is not None:
            sample = body @ self.mount @ rot.T
            if self.heading is None:
                self.heading = sample
            elif self.state == TRACKING or self.last_lidar is None:
                dt = min(t - self.last_lidar[0], 1.0) if self.last_lidar else 0
                a = dt / self.p.heading_time
                self.heading = project_rotation(
                    (1 - a) * self.heading + a * sample)
            else:  # the LiDAR frame may have been reset: follow the attitude
                self.heading = sample
        if self.heading is None:
            return False
        self._advance(t)
        previous, self.last_lidar = self.last_lidar, (t, position)
        if previous is None or t - previous[0] > self.p.max_lidar_gap:
            self._fault()
            self.history = [(t, np.zeros(3))]
            self._clone()
            return False
        step = self.heading @ (position - previous[1])
        self.history.append((t, self.history[-1][1] + step))
        while self.history[0][0] < t - max(self.p.windows) - 1.0:
            self.history.pop(0)

        good, self.suspect_velocity, checked = self._check(t)
        if not good or (checked == 0.0 and self.state == TRACKING):
            self._fault()
            self.counts['lidar_rejected'] += 1
            self._clone()
            return False
        if self.state == DEGRADED:
            if checked == 0.0:  # silence is not agreement
                self.agree_since = None
            elif self.agree_since is None:
                self.agree_since = t
            if (self.agree_since is None
                    or t - self.agree_since < self.p.recover_time):
                self.counts['lidar_rejected'] += 1
                self._clone()
                return False
            self.state = TRACKING
        sigma = (self.p.lidar_noise
                 + self.p.lidar_noise_ratio * np.linalg.norm(step))
        h = np.zeros((3, 9))
        h[:, 0:3], h[:, 6:9] = np.eye(3), -np.eye(3)
        s = h @ self.cov @ h.T + np.eye(3) * sigma ** 2
        k = np.linalg.solve(s, h @ self.cov).T
        self.x += k @ (step - (self.x[0:3] - self.x[6:9]))
        ikh = np.eye(9) - k @ h
        self.cov = ikh @ self.cov @ ikh.T + k @ k.T * sigma ** 2
        self._clone()
        self.rotation = self.heading @ rot @ self.mount.T
        self.counts['lidar_used'] += 1
        return True

    def _fault(self):
        if self.state == TRACKING:
            self.counts['faults'] += 1
            # the bias was learned from motion that is now in doubt
            self.x[3:6] = 0.0
            self.cov[3:6, :] = 0.0
            self.cov[:, 3:6] = 0.0
            self.cov[range(3, 6), range(3, 6)] = self.p.bias_sigma ** 2
        self.state = DEGRADED
        self.agree_since = None

    def add_gnss(self, t, enu, sigma=0.0):
        """Add a GNSS position in ENU. Moves only the map offset, slowly."""
        enu = np.asarray(enu, float)
        here = self.pose(t)
        if here is None or not np.all(np.isfinite(enu)):
            return False
        self.gnss_track.append((t, here[0], enu))
        while self.gnss_track[0][0] < t - 12.0:
            self.gnss_track.pop(0)
        where = yaw_matrix(self.yaw_error) @ here[0]
        error = enu - where - self.offset
        if self.gnss_start is None:
            self.gnss_start = self.gnss_t = t
            self.offset = enu - where
            return True
        if np.linalg.norm(error) > max(self.p.gnss_gate, 3 * sigma):
            self.counts['gnss_rejected'] += 1
            return False
        dt = min(max(t - self.gnss_t, 0.0), 1.0)
        self.gnss_t = t
        # averages quickly at first, then settles to a slow correction
        time = min(max(t - self.gnss_start, 1.0), self.p.gnss_time)
        weight = min(1.0, (self.p.gnss_sigma_floor
                           / max(sigma, self.p.gnss_sigma_floor)) ** 2)
        self.offset += error * weight * dt / time
        self.counts['gnss_used'] += 1
        return True

    def map_pose(self, t=None):
        """Return (position, rotation, sigma) in the ENU map frame at t."""
        pose = self.pose(t)
        if pose is None:
            return None
        turn = yaw_matrix(self.yaw_error)
        return turn @ pose[0] + self.offset, turn @ pose[1], pose[2]

    def pose(self, t=None):
        """Return (position, rotation, sigma) in the odom frame at t."""
        if self.t is None:
            return None
        position, var = self.x[0:3].copy(), self.cov[range(3), range(3)]
        if t is not None and t > self.t:
            d = self.velocity.displacement(self.t, t)
            if d is not None:
                position += d - self.x[3:6] * (t - self.t)
                var = var + self.p.velocity_noise ** 2 * (t - self.t)
        rotation = self.rotation
        if self.state == DEGRADED:  # the LiDAR attitude is in doubt or old
            body = self._body_rotation(self.t if t is None else t)
            rotation = rotation if body is None else body
        return position, rotation, np.sqrt(np.maximum(var, 0.0))
