"""Path-relative, LiDAR-only decision logic for a differential-drive AGV."""

from collections import deque
import math
import numpy as np


class Route:
    """Arc-length coordinates on a frozen reference, independent of replans."""

    def __init__(self, points):
        xy = np.asarray(points, dtype=float)
        lengths = np.linalg.norm(np.diff(xy, axis=0), axis=1)
        self.xy = xy[np.r_[True, lengths > 1e-6]]
        self.s = np.r_[0., np.cumsum(lengths[lengths > 1e-6])]
        if len(self.xy) < 2 or not np.isfinite(self.xy).all():
            raise ValueError("Invalid global route")
        self.length = self.s[-1]

    def at(self, s):
        return np.array([np.interp(s, self.s, a) for a in self.xy.T])

    def frame(self, s):
        v = self.at(s + .20) - self.at(s - .20)
        t = v / max(np.linalg.norm(v), 1e-9)
        return t, np.array([-t[1], t[0]])

    def point(self, s, d=0.):
        return self.at(s) + d * self.frame(s)[1]

    def project(self, point, lo=0., hi=math.inf):
        a = max(0, np.searchsorted(self.s, lo) - 1)
        b = max(a+1, min(len(self.xy)-1, np.searchsorted(self.s, hi)))
        p = self.xy[a:b]
        v = self.xy[a+1:b+1] - p
        k = np.clip(np.sum((point-p)*v, axis=1) / np.sum(v*v, axis=1), 0, 1)
        i = np.argmin(np.sum((p + k[:, None]*v - point)**2, axis=1))
        s = self.s[a+i] + k[i] * (self.s[a+i+1] - self.s[a+i])
        t, n = self.frame(s)
        diff = point - self.at(s)
        return float(s + diff @ t), float(diff @ n)


def clusters(points):
    """Split adjacent laser hits at depth jumps, retaining small obstacles."""
    if len(points) < 4:
        return []
    cuts = np.flatnonzero(np.linalg.norm(np.diff(points, axis=0), axis=1) > .12)+1
    return [c for c in np.split(points, cuts) if len(c) >= 4]


class Supervisor:
    # All ranges are metres. Times use scan stamps, never controller tick counts.
    def __init__(self, route):
        self.route = route
        self.state = "FOLLOW"
        self.progress = 0.
        self.history = deque()
        self.clear_since = self.aligned_since = None
        self.block = self.speed = self.side = None
        self.anchors = []
        self.last = -math.inf
        self.error = self.angle = 0.

    def _observe(self, points):
        best = None
        for cloud in clusters(points):
            middle = (cloud[0] + cloud[-1]) * .5
            s, d = self.route.project(middle, self.progress-.3, self.progress+2.3)
            if not (.10 < s-self.progress < 1.60 and s < self.route.length):
                continue
            if self.block is not None and abs(s-self.block) > .38:
                continue
            tangent, normal = self.route.frame(s)
            lateral = (cloud - self.route.at(s)) @ normal
            # Wide walls are handled by the planner. A blocked passage cannot
            # produce a free flank in _bypass, and the gate stays closed.
            if np.ptp((cloud-middle) @ tangent) > 1.5:
                continue
            low, high = float(lateral.min()), float(lateral.max())
            gap = max(low, -high)
            if gap > (.42 if self.block is not None else .34):
                continue
            if best is None or s < best[0]:
                best = (s, d, low, high)
        return best

    def _preferred_side(self, live):
        if not len(live):
            return 0
        delta = live - self.route.at(self.block)
        return int(np.sign(delta[np.argmin(np.sum(delta*delta, axis=1))]
                           @ self.route.frame(self.block)[1]))

    def _clearance(self, anchors, points):
        prev = self.route.point(self.progress, self.error)
        free = math.inf
        for s, d in anchors:
            p = self.route.point(s, d)
            samples = np.linspace(prev, p, 10)
            dist2 = np.sum((samples[:, None, :] - points[None, :, :])**2, axis=2)
            free = min(free, math.sqrt(float(dist2.min())))
            prev = p
        return free

    def _decide_bypass(self, points, live, stable):
        return stable and self._bypass(points, live)

    def _bypass(self, points, live):
        """Check each swept approach against the scan. Prefer TEB's current side."""
        s = self.block
        if self.route.length - s < .85:
            return False
        preferred = self._preferred_side(live)
        candidates = []
        for sign, edge in [(1, self.history[-1][3]), (-1, self.history[-1][2])]:
            offset = edge + sign * .405
            if abs(offset) > .92:
                continue
            anchors = [(s-.36, offset*.80), (s, offset), (s+.26, offset*.91),
                       (s+.61, offset*.45), (s+.95, 0.)]
            anchors = [(a, b) for a, b in anchors if self.progress+.10 < a < self.route.length]
            free = self._clearance(anchors, points)
            if free >= .30:
                score = min(free, .45) - .15*abs(offset) + .15*(preferred == sign)
                candidates.append((score, sign, anchors))
        if not candidates:
            return False
        _, self.side, self.anchors = max(candidates)
        return True

    def _follow(self):
        self.state = "FOLLOW"
        self.history.clear()
        self.block = self.clear_since = self.aligned_since = self.side = self.speed = None
        self.anchors = []

    def update(self, now, pose, points, live):
        if now <= self.last:
            return
        if now-self.last > .35:
            self.history.clear()
            self.clear_since = self.aligned_since = None
        self.last = now
        self.progress, self.error = self.route.project(
            np.asarray(pose[:2]), self.progress-.6, self.progress+1.2)
        tangent = self.route.frame(self.progress)[0]
        delta = pose[2] - math.atan2(tangent[1], tangent[0])
        self.angle = math.atan2(math.sin(delta), math.cos(delta))
        if self.state in ("FOLLOW", "YIELD"):
            observed = self._observe(points)
            if observed is None:
                if self.state == "YIELD":
                    if self.clear_since is None:
                        self.clear_since = now
                    if now - self.clear_since >= .40:
                        self._follow()
                return
            self.state = "YIELD"
            self.clear_since = None
            s, d, low, high = observed
            self.block = s
            self.history.append((now, d, low, high, s))
            while now - self.history[0][0] > 1.5:
                self.history.popleft()
            # Estimate transverse speed across scans in the stationary map
            # frame. A moving target must not trigger a timer-only detour.
            times, lateral, _, _, along = np.array(self.history).T
            if times[-1]-times[0] < 1.2 or len(times) < 6:
                return
            dt = times - times.mean()
            self.speed = float(dt @ lateral / (dt @ dt))
            stable = (abs(self.speed) < .045 and np.ptp(lateral) < .085
                      and np.ptp(along) < .10)
            if self._decide_bypass(points, live, bool(stable)):
                self.state = "BYPASS"
            return
        if self.progress > self.block+.40:
            self.state = "REJOIN"
        if self.state == "REJOIN":
            # Check the next section against fresh laser points too.
            ahead = [self.route.at(self.progress+i) for i in (.20, .40, .60)]
            clear = all(np.min(np.linalg.norm(points-p, axis=1)) > .30 for p in ahead)
            if clear and abs(self.error) <= .10 and abs(self.angle) <= math.radians(15):
                if self.aligned_since is None:
                    self.aligned_since = now
                if now-self.aligned_since >= .5:
                    self._follow()
            else:
                self.aligned_since = None

    def via_points(self):
        if self.state not in ("BYPASS", "REJOIN") or self.route.length-self.progress < .45:
            return []
        ahead = self.progress
        anchors = [(s,d) for s,d in self.anchors if ahead+.13 < s < ahead+1.53]
        next_s = max(self.block+1.23, ahead+.36)
        while next_s < ahead+1.53 and next_s < self.route.length-.15:
            anchors.append((next_s, 0.))
            next_s += .42
        return [self.route.point(s,d) for s,d in anchors]
