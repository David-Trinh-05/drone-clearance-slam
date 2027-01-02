"""Delayed verification of a level-frame loop using neighbouring SE(3) registrations."""

from concurrent.futures import wait
from dataclasses import dataclass
from functools import lru_cache

import numpy as np
from scipy.spatial.transform import Rotation

from slam.geometry_structure import fraction, upright
from slam.transfer_loops import icp

MIN_COVERAGE = 0.30
OFFSETS = (-2, -1, 1, 2)
POLICIES = ("icp", "geometry", "temporal", "both", "motion")


def lift(z, left, right):
    """Map the query sensor into the reference sensor. Inverse of level-frame projection."""
    z = np.asarray(z, dtype=float)
    if z.shape != (4,) or not np.isfinite(z).all():
        raise ValueError("expected a finite xyz+yaw proposal")
    transform = np.eye(4)
    transform[:3, :3] = (left.inv() * Rotation.from_euler("z", z[3]) * right).as_matrix()
    transform[:3, 3] = left.inv().apply(z[:3])
    return transform


def cycle(predicted, measured):
    error = np.linalg.inv(predicted) @ measured
    return np.linalg.norm(error[:3, 3]), np.degrees(Rotation.from_matrix(error[:3, :3]).magnitude())


@dataclass(frozen=True)
class Vote:
    offset: int
    anchor: int
    coverage: float = 0.0
    shift_m: float | None = None
    rotation_deg: float | None = None

    @property
    def supports(self):
        return self.coverage >= MIN_COVERAGE

    @property
    def consistent(self):
        return (
            self.supports
            and self.shift_m is not None
            and self.rotation_deg is not None
            and self.shift_m <= 0.35
            and self.rotation_deg <= 2.0
        )


def consensus(votes, motion=False):
    offsets = [v.offset for v in votes]
    if sorted(offsets) != list(OFFSETS):
        raise ValueError("need four distinct observations")
    return sum(v.consistent if motion else v.supports for v in votes) >= 3


def decisions(geometry, votes):
    if votes is None:
        raise ValueError("pending observations cannot be scored")
    temporal = bool(votes) and consensus(votes)
    both = geometry and temporal
    return {
        "icp": True,
        "geometry": geometry,
        "temporal": temporal,
        "both": both,
        "motion": both and consensus(votes, motion=True),
    }


WINDOWS = {"past": 0, "strict": 1, "adaptive": 1, "fixed": 2}
PENDING = object()


def verdict(policy, votes):
    """True, False or an undecided 2-of-3 vote that needs the last scan."""
    if not votes:
        return False
    if tuple(v.offset for v in votes) != OFFSETS[: 2 + WINDOWS[policy]]:
        raise ValueError("unexpected vote window")
    count = sum(v.consistent for v in votes)
    if policy == "adaptive" and count == 2:
        return PENDING
    return count >= (2 if policy == "past" else 3)


def dispatch(policy, pending, evaluate):
    """One graph slot per keyframe. Revisit the oldest unresolved query first."""
    if policy == "adaptive" and pending:
        previous = evaluate("fixed")
        if previous is not None:
            # The slot is occupied. Defer today's query to the next full window.
            return previous, True
    current = evaluate(policy)
    if current is PENDING:
        return None, True
    return current, False


class TemporalGate:
    """Compare four distinct query scans with the earlier traversal, never using references."""

    def __init__(self, adjacent):
        self.adjacent = adjacent
        self.poses = np.asarray(adjacent.cache["poses"])
        self.stamps = np.asarray(adjacent.cache["stamps"])
        if not np.all(np.diff(self.stamps) > 0):
            raise ValueError("timestamps must increase")
        self.surfaces = lru_cache(maxsize=32)(self._surfaces)

    def _surfaces(self, k):
        points, normals = upright(self.adjacent.center(k))
        inv = self.adjacent.tilt[k].inv()
        return inv.apply(points), inv.apply(normals)

    def observe(self, offset, k, q, predicted, register):
        a, na = self.surfaces(k)
        b, nb = self.surfaces(q)
        if min(len(a), len(b)) < 80:
            return Vote(offset, k)
        b = b @ predicted[:3, :3].T + predicted[:3, 3]
        nb = nb @ predicted[:3, :3].T
        score = min(fraction(a, na, b, nb), fraction(b, nb, a, na))
        if score < MIN_COVERAGE or not register:
            return Vote(offset, k, score)
        fit = icp(
            self.adjacent.cache[f"scan{k}"].astype(float),
            self.adjacent.cache[f"scan{q}"].astype(float),
            predicted,
            0.6,
        )
        if fit is None:
            return Vote(offset, k, score)
        return Vote(offset, k, score, *cycle(predicted, fit[0]))

    def check(self, i, j, z, available, *, register=True, pool=None, lookahead=2):
        """Call with the last received keyframe. None means pending, () means unavailable."""
        if not 0 <= i < j <= available < len(self.poses):
            raise ValueError("invalid endpoints or observation horizon")
        transform = lift(z, self.adjacent.tilt[i], self.adjacent.tilt[j])
        if j - i < 6 or i < 1:
            return ()
        if lookahead not in (0, 1, 2):
            raise ValueError("invalid lookahead")
        if j + lookahead > available:
            return None if available < len(self.poses) - 1 else ()
        anchors = np.arange(max(0, i - 3), i + 4)
        jobs = []
        for offset in OFFSETS[: 2 + lookahead]:
            q = j + offset
            predicted = self.poses[i] @ transform @ np.linalg.inv(self.poses[j]) @ self.poses[q]
            k = int(anchors[np.argmin(np.linalg.norm(self.poses[anchors, :3, 3] - predicted[:3, 3], axis=1))])
            jobs.append((offset, k, q, np.linalg.inv(self.poses[k]) @ predicted, register))
        if pool is None:
            return tuple(self.observe(*job) for job in jobs)
        # Join all readers before the caller releases this keyframe's caches.
        futures = [pool.submit(self.observe, *job) for job in jobs]
        wait(futures)
        return tuple(f.result() for f in futures)
