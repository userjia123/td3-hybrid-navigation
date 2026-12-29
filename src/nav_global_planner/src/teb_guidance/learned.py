"""TD3 via-point policy shared by the ROS supervisor and Gazebo trainer."""
import hashlib
from io import BytesIO
import math
from pathlib import Path

import numpy as np

from . import Supervisor


SCHEMA = "td3-teb-v1"
SECTORS, OBS, HIDDEN, ACT = 20, 32, 128, 3
PERIOD = .40
MAX_HOLD = 1.60


def decision_counts(actions):
    """Separate the timing decision from geometry acceptance, including v1 logs."""
    counts = dict(policy_starts=0, wait_limit_starts=0, motion_blocks=0)
    for _, step in actions:
        if step["result"] == "motion_guard":
            counts["motion_blocks"] += 1
        # The third-last observation is the side lock before this action.
        # Later guide refinements are not new bypass decisions.
        if step["obs"][-3] == 0 and step["result"] in ("guided", "rule_fallback"):
            key = "policy_starts" if step["action"][0] >= 0 else "wait_limit_starts"
            counts[key] += 1
    return counts


class GuideActor:
    """CPU inference without PyTorch or executable pickle in the control node."""

    def __init__(self, filename, noise=0., seed=0):
        raw = Path(filename).read_bytes()
        self.digest = hashlib.sha256(raw).hexdigest()
        if not 0 <= noise <= 1:
            raise ValueError("Invalid training noise")
        self.noise = noise
        self.rng = np.random.default_rng(seed)
        self.layers = []
        with np.load(BytesIO(raw), allow_pickle=False) as model:
            if str(model["schema"]) != SCHEMA:
                raise ValueError("Expected " + SCHEMA + " guide weights")
            sizes = (OBS, HIDDEN, HIDDEN, ACT)
            for i, (n, m) in enumerate(zip(sizes, sizes[1:])):
                w, b = model[f"w{i}"], model[f"b{i}"]
                if (w.shape != (m, n) or b.shape != (m,) or
                        any(a.dtype != np.float32 or not np.isfinite(a).all() for a in (w, b))):
                    raise ValueError("Invalid guidance layer " + str(i))
                self.layers.append((w, b))

    def __call__(self, obs):
        x = np.asarray(obs, dtype=np.float32)
        if x.shape != (OBS,) or not np.isfinite(x).all():
            raise ValueError("Invalid guide observation")
        for w, b in self.layers[:-1]:
            x = np.maximum(0., w @ x + b)
        w, b = self.layers[-1]
        action = np.tanh(w @ x + b)
        if self.noise:
            action = np.clip(action + self.rng.normal(0., self.noise, ACT), -1., 1.)
        return action.astype(np.float32)


class LearnedSupervisor(Supervisor):
    """Request waits or detours. TEB retains all local velocity planning."""

    def __init__(self, route, policy):
        super().__init__(route)
        self.policy = policy
        self.sample = None
        self._reset_policy()

    def _reset_policy(self):
        self.next_decision = -math.inf
        self.stable_since = None
        self.offset = self.return_distance = 0.

    def _follow(self):
        super()._follow()
        self._reset_policy()

    def _observation(self, points, preferred, stable, elapsed):
        # Use the same already-transformed scan as the collision checks.
        rel = points - np.asarray(self.pose[:2])
        angles = np.arctan2(rel[:, 1], rel[:, 0]) - self.pose[2]
        bins = (((angles + np.pi) % (2*np.pi)) * (SECTORS/(2*np.pi))).astype(int)
        scan = np.full(SECTORS, 4.)
        np.minimum.at(scan, bins % SECTORS, np.linalg.norm(rel, axis=1))
        low, high = self.history[-1][2:4]
        extra = [self.error, self.angle/np.pi, (self.block-self.progress)/1.6,
                 low, high, self.speed/.4, preferred, stable, elapsed/MAX_HOLD,
                 self.side or 0, self.offset, self.return_distance/1.2]
        return np.clip(np.r_[scan/4., extra], -1., 1.).astype(np.float32)

    def _propose(self, points, live, stable):
        elapsed = self.last-self.stable_since if self.stable_since is not None else 0.
        preferred = self._preferred_side(live)
        obs = self._observation(points, preferred, stable, elapsed)
        action = np.asarray(self.policy(obs), dtype=np.float32)
        if action.shape != (ACT,) or not np.isfinite(action).all() or np.max(np.abs(action)) > 1:
            raise ValueError("Invalid guide action")
        timing, lateral, length = map(float, action)
        self.next_decision = self.last + PERIOD - 1e-5
        self.sample = dict(obs=obs.tolist(), action=action.tolist(), stable=stable,
                           preferred=preferred, result="wait")
        if not stable:
            if timing >= 0:
                self.sample["result"] = "motion_guard"
            return False
        if self.side is None and timing < 0 and elapsed + 1e-6 < MAX_HOLD:
            self.next_decision = min(self.next_decision, self.stable_since + MAX_HOLD - 1e-6)
            return False

        # Lock the selected side for the entire bypass. Near-neutral lateral
        # actions follow the live global plan when it has a clear preference.
        sign = self.side or (preferred if abs(lateral)<.12 and preferred
                             else (1 if lateral >= 0 else -1))
        edge = self.history[-1][3 if sign > 0 else 2]
        offset = edge + sign * (.37 + .11*abs(lateral))
        distance = .98 + .20*length
        if self.side is not None:
            offset = .65*self.offset + .35*offset
            distance = .65*self.return_distance + .35*distance
        s = self.block
        anchors = [(s-.36, .80*offset), (s, offset), (s+.27*distance, .91*offset),
                   (s+.64*distance, .45*offset), (s+distance, 0.)]
        anchors = [(u, d) for u,d in anchors if self.progress+.10 < u < self.route.length]
        if (abs(offset) <= .92 and anchors and s+distance < self.route.length
                and self._clearance(anchors, points) >= .30):
            self.side, self.anchors = sign, anchors
            self.offset, self.return_distance = offset, distance
            self.sample.update(result="guided", offset_m=offset, rejoin_m=distance)
            return True
        if self.side is not None:
            # A rejected refinement must never flip the active side.
            self.sample["result"] = "keep_previous"
            return True
        if super()._bypass(points, live):
            self.offset = next((d for u,d in self.anchors if u == s), 0.)
            self.return_distance = .95
            self.sample["result"] = "rule_fallback"
            return True
        self.sample["result"] = "blocked"
        return False

    def _decide_bypass(self, points, live, stable):
        if not stable:
            self.stable_since = None
        elif self.stable_since is None:
            self.stable_since = self.last
        if self.last < self.next_decision:
            return False
        return self._propose(points, live, stable)

    def update(self, now, pose, points, live):
        self.sample = None
        self.pose = pose
        if now-self.last > .35:
            self.stable_since = None
        super().update(now, pose, points, live)
        if self.state == "BYPASS" and now >= self.next_decision:
            self._propose(points, live, True)
