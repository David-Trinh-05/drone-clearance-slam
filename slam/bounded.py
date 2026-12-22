"""Earlier loop admission and bounded pose corrections in keyframe replay."""

from collections import deque

import numpy as np

from slam.activation import EPS, HISTORY_S, MAX_M, YAW_RAD, compatible
from slam.graph import compose, relative, wrap

STEP_M = 0.05
STEP_RAD = np.deg2rad(0.25)
AGREEMENT_M = 0.12


def pairs(events, minimum=0.15, age=20, horizontal=True):
    """Return the supporting query index, or -1. Inputs are ordered by activation.stream."""
    recent = deque()
    for event in events:
        p = event.proposal
        while recent and p.release_s - recent[0].release_s > HISTORY_S:
            recent.popleft()
        if (
            p.query_s - p.anchor_s < age
            or p.distance > MAX_M + EPS
            or (np.linalg.norm(p.correction[:2]) if horizontal else p.distance) < minimum - EPS
            or abs(p.correction[3]) > YAW_RAD + EPS
        ):
            yield -1
            continue
        support = next(
            (
                q.j
                for q in reversed(recent)
                if compatible(p, q)
                and np.linalg.norm(np.subtract(p.correction, q.correction)[:3]) <= AGREEMENT_M + EPS
            ),
            -1,
        )
        recent.append(p)
        yield support


def bounded(poses, revisions):
    """Propagate both streams. Replace the target at a solve, never an earlier output."""
    poses = np.asarray(poses, dtype=float)
    if poses.ndim != 2 or poses.shape[1] != 4 or not len(poses) or not np.isfinite(poses).all():
        raise ValueError("expected a finite xyz+yaw trajectory")
    if any(not isinstance(k, (int, np.integer)) or not 0 < k < len(poses) for k in revisions):
        raise ValueError("invalid revision index")
    output = poses.copy()
    steps = np.zeros((len(poses), 2))
    target = None
    for k in range(1, len(poses)):
        if target is not None:
            motion = relative(poses[k - 1], poses[k])
            output[k] = compose(output[k - 1], motion)
            target = compose(target, motion)
        if k in revisions:
            target = np.asarray(revisions[k], dtype=float)
            if target.shape != (4,) or not np.isfinite(target).all():
                raise ValueError("invalid target")
        if target is None:
            continue
        diff = target - output[k]
        distance = np.linalg.norm(diff[:3])
        if distance > STEP_M:
            diff[:3] *= STEP_M / distance
        diff[3] = np.clip(wrap(diff[3]), -STEP_RAD, STEP_RAD)
        output[k] += diff
        output[k, 3] = wrap(output[k, 3])
        steps[k] = min(distance, STEP_M), abs(np.degrees(diff[3]))
    return output, steps
