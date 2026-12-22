"""A streaming insertion decision for verified xyz+yaw loops. One gate per recording."""

from collections import deque
from dataclasses import dataclass
from itertools import combinations

import numpy as np

from slam.graph import compose, wrap

MIN_M = 0.25
MAX_M = 2.0
YAW_RAD = np.deg2rad(5)
AGREE_M = 0.20
AGREE_RAD = np.deg2rad(2)
SEPARATION_S = 2.0
HISTORY_S = 12.0
DELAY = 2
EPS = 1e-12  # Allow roundoff at inclusive spatial and angular boundaries.


@dataclass(frozen=True)
class Proposal:
    i: int
    j: int
    anchor_s: float
    query_s: float
    release_s: float
    correction: tuple[float, float, float, float]

    @property
    def distance(self):
        return float(np.linalg.norm(self.correction[:3]))

    @property
    def reason(self):
        if self.distance < MIN_M - EPS:
            return "small"
        if self.distance > MAX_M + EPS:
            return "large"
        if abs(self.correction[3]) > YAW_RAD + EPS:
            return "yaw"
        return "eligible"


def compatible(a, b):
    if (
        len({a.i, a.j, b.i, b.j}) != 4
        or abs(a.anchor_s - b.anchor_s) < SEPARATION_S
        or abs(a.query_s - b.query_s) < SEPARATION_S
    ):
        return False
    delta = np.subtract(a.correction, b.correction)
    return np.linalg.norm(delta[:3]) <= AGREE_M + EPS and abs(wrap(delta[3])) <= AGREE_RAD + EPS


@dataclass(frozen=True)
class Decision:
    proposal: Proposal
    support: tuple[int, ...]

    @property
    def accepted(self):
        return bool(self.support)

    @property
    def reason(self):
        if self.accepted:
            return "insert"
        return "no_consensus" if self.proposal.reason == "eligible" else self.proposal.reason


class ActivationGate:
    """Consume one event at a time. No reference, drift label or future pose is required."""

    def __init__(self):
        self.history = deque()
        self.last_j = -1
        self.last_time = -np.inf
        self.last_query = -np.inf

    def push(self, i, j, anchor_s, query_s, release_s, anchor, query, measurement):
        if (
            not 0 <= i < j
            or j <= self.last_j
            or not anchor_s < query_s < release_s
            or query_s <= self.last_query
            or release_s <= self.last_time
            or not np.isfinite([anchor_s, query_s, release_s]).all()
        ):
            raise ValueError("invalid or out-of-order event")
        poses = np.asarray([anchor, query, measurement], dtype=float)
        if poses.shape != (3, 4) or not np.isfinite(poses).all():
            raise ValueError("expected three finite xyz+yaw poses")
        correction = compose(poses[0], poses[2]) - poses[1]
        correction[3] = wrap(correction[3])
        event = Proposal(i, j, anchor_s, query_s, release_s, tuple(correction))
        self.last_j, self.last_time, self.last_query = j, release_s, query_s
        while self.history and release_s - self.history[0].release_s > HISTORY_S:
            self.history.popleft()
        if event.reason != "eligible":
            return Decision(event, ())
        peers = [p for p in self.history if compatible(p, event)]
        self.history.append(event)
        support = next(((a.j, b.j) for a, b in combinations(peers, 2) if compatible(a, b)), ())
        return Decision(event, support)


def stream(stamps, poses, loops):
    """Yield only events whose two later verification frames have already arrived."""
    if len(stamps) != len(poses) or not np.isfinite(stamps).all() or np.any(np.diff(stamps) <= 0):
        raise ValueError("incompatible pose timeline")
    gate = ActivationGate()
    for loop in loops:
        i, j = loop["start"], loop["end"]
        if j + DELAY >= len(stamps):
            continue
        if not 0 <= i < j:
            raise ValueError("invalid loop")
        yield gate.push(i, j, stamps[i], stamps[j], stamps[j + DELAY], poses[i], poses[j], loop["transform"])
