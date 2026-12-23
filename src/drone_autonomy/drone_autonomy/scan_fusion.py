"""Planar SITL scan alignment and independent surface-motion evidence."""
from collections import deque
import math

import numpy as np


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw(q):
    if not .95 <= math.hypot(q.x, q.y, q.z, q.w) <= 1.05:
        return float('nan')
    return math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))


def attitude(q, rate):
    roll = math.atan2(2*(q.w*q.x+q.y*q.z), 1-2*(q.x*q.x+q.y*q.y))
    pitch = math.asin(max(-1., min(1., 2*(q.w*q.y-q.z*q.x))))
    return [yaw(q), rate, roll, pitch]


class ScanFusion:
    """Map and odom have aligned axes and origin in this MAVROS SITL launch."""

    def __init__(self):
        self.imu = deque(maxlen=20)
        self.odom = deque(maxlen=20)
        self.history = deque(maxlen=24)
        self.reference = None

    def add(self, stream, stamp, values):
        if stamp <= 0 or not all(map(math.isfinite, values)):
            return
        if stream and stamp <= stream[-1][0]:
            return
        stream.append((stamp, np.asarray(values, dtype=float)))

    @staticmethod
    def sample(stream, t, angle):
        if not stream:
            return None
        before = after = None
        for item in stream:
            if item[0] <= t:
                before = item
            else:
                after = item
                break
        if before is None or t-before[0] > .20:
            return None
        a = before[1].copy()
        if after and after[0]-before[0] <= .20:
            delta = after[1] - a
            delta[angle] = wrap(delta[angle])
            return a + delta * ((t-before[0])/(after[0]-before[0]))
        # Bounded propagation when scan arrives before next MAVROS sample.
        dt = t-before[0]
        if angle == 0:
            a[0] += dt*a[1]
        elif len(stream) >= 2:
            prior_t, prior = stream[-2]
            span = before[0]-prior_t
            if .02 <= span <= .2:
                velocity = (a[:2]-prior[:2])/span
                if np.linalg.norm(velocity) <= 2.:
                    a[:2] += velocity*dt
        return a

    def align(self, t, points, pose_xy):
        odom = self.sample(self.odom, t, 2)
        imu = self.sample(self.imu, t, 0)
        if (odom is None or imu is None or abs(wrap(imu[0]-odom[2])) > .25
                or np.linalg.norm(odom[:2]-pose_xy) > .6):
            self.history.clear()
            self.reference = None
            return None
        c, s = math.cos(imu[0]), math.sin(imu[0])
        # Rz Ry Rx for laser mounted 25 cm above the body origin.
        roll, pitch = imu[2:4]
        cr, sr = math.cos(roll), math.sin(roll)
        cp, sp = math.cos(pitch), math.sin(pitch)
        x, y = points.T
        up = sr*y + cr*.25
        level = np.column_stack((cp*x + sp*up, cr*y - sr*.25))
        xy = level @ np.array([[c, s], [-s, c]]) + odom[:2]
        world = np.column_stack((xy, odom[3] - sp*x + cp*up))
        self.reference = next((p for ts, p in self.history
                               if .5 <= t-ts <= .75), None)
        self.history.append((t, world))
        return world

    def moving(self, surface):
        """A sliding centroid on a stationary wall is not independent motion."""
        if self.reference is None or len(self.reference) < 3:
            return False
        # Check novelty AND correspondence. Newly revealed surfaces alone
        # cannot establish movement. Downsample only the query points.
        sample = surface[::max(1, len(surface)//24)]
        delta = sample[:, None, :2] - self.reference[None, :, :2]
        d2 = np.einsum('ijk,ijk->ij', delta, delta)
        idx = d2.argmin(axis=1)
        if np.median(abs(sample[:, 2]-self.reference[idx, 2])) > .18:
            return False
        nearest = np.sqrt(d2.min(axis=1))
        return np.mean((nearest > .24) & (nearest < 2.2)) >= .65
