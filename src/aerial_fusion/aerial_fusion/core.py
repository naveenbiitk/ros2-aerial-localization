"""
Fault-tolerant fusion of LiDAR odometry, aircraft velocity and GNSS.

This file has no ROS dependency, so it can be tested and replayed offline.

Aircraft velocity (ENU) drives the motion and LiDAR odometry corrects it with
relative displacements. Because only displacements are used, a jump or restart
of the LiDAR odometry never appears in the output. Before a displacement is
used, it is compared with the aircraft velocity over several time windows. If
they disagree, a second velocity source (the GNSS receiver) decides which one
to distrust. GNSS position only moves a separate, slow map offset.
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
                       'gnss_used': 0, 'gnss_rejected': 0, 'stale': 0}

    def add_velocity(self, t, v):
        """Add an aircraft velocity sample in ENU."""
        ok = self.velocity.add(t, v)
        if ok and self.t is None:
            self.t = t
        elif ok and t - self.t > self.p.max_lag:
            # No LiDAR for a while. Keep moving on velocity, but stay a
            # little behind so that a late scan can still be used.
            self._fault()
            self._advance(t - 0.5 * self.p.max_lag)
        return ok

    def add_second_velocity(self, t, v):
        """Add a velocity sample from an independent receiver in ENU."""
        return self.second.add(t, v)

    def add_attitude(self, t, q):
        """Add the aircraft body to ENU attitude."""
        q = np.asarray(q, float)
        if not np.all(np.isfinite(q)) or np.linalg.norm(q) < 0.5:
            return
        if self.attitude_t and t <= self.attitude_t[-1]:
            return
        self.attitude_t.append(t)
        self.attitude.append(q)
        if len(self.attitude_t) > 2000:
            del self.attitude_t[:1000], self.attitude[:1000]

    def _body_rotation(self, t):
        i = bisect_left(self.attitude_t, t)
        near = [j for j in (i - 1, i) if 0 <= j < len(self.attitude_t)]
        if not near:
            return None
        j = min(near, key=lambda k: abs(self.attitude_t[k] - t))
        if abs(self.attitude_t[j] - t) > 0.1:
            return None
        return quat_to_matrix(self.attitude[j])

    def lidar_rotation(self, t):
        """Return the LiDAR IMU to ENU rotation at t, or None."""
        body = self._body_rotation(t)
        return None if body is None else body @ self.mount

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
        error = enu - here[0] - self.offset
        if self.gnss_start is None:
            self.gnss_start = self.gnss_t = t
            self.offset = enu - here[0]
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
