"""Offline adapter from a gravity-aligned PoseGraph to GTSAM 4.2."""
import subprocess
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

DEFAULT_BINARY = Path("results_local/build/clearance_graph")


def fields(values):
    return " ".join(format(v, ".17g") for v in values)


def packed_information(edges, weights):
    """Pack upper-triangular R such that R.T R = D^-1 W D^-1 for each loop."""
    loops = [e for e in edges if e.loop]
    weights = np.asarray(weights, dtype=float)
    if (weights.shape != (len(loops), 4, 4) or not np.isfinite(weights).all()
            or not np.allclose(weights, weights.transpose(0, 2, 1), atol=1e-10, rtol=0)):
        raise ValueError("one finite symmetric 4x4 weight per loop required")
    if not loops:
        return iter(())
    sigma = np.stack([e.sigma for e in loops])
    if sigma.shape != (len(loops), 4) or not np.isfinite(sigma).all() or np.any(sigma <= 0):
        raise ValueError("invalid loop standard deviations")
    try:
        upper = np.linalg.cholesky(weights).transpose(0, 2, 1) / sigma[:, None, :]
    except np.linalg.LinAlgError as err:
        raise ValueError("loop weights must be positive definite") from err
    i, j = np.triu_indices(4)
    return iter(upper[:, i, j])


def serialize(raw, edges, attitudes=None, loop_weights=None):
    """Lift level-frame edges into body coordinates when tilt is available."""
    if loop_weights is not None and attitudes is not None:
        raise ValueError("directional weights require xyz+yaw")
    packed = None if loop_weights is None else packed_information(edges, loop_weights)
    lines = [f"{len(raw)} {len(edges)}"]
    if attitudes is None:
        lines.extend(map(fields, raw))
    else:
        tilt = Rotation.from_euler("z", -raw[:, 3]) * attitudes
        lines.extend(map(fields, np.c_[raw[:, :3], attitudes.as_quat()]))
    for edge in edges:
        i, j = edge.start, edge.end
        z, sigma = edge.transform, edge.sigma
        if edge.loop and packed is not None:
            sigma = next(packed)
        if attitudes is not None:
            # Roll and pitch reflect the estimated tilt, never a fresh ICP measurement.
            rotation = tilt[i].inv() * Rotation.from_euler("z", z[3]) * tilt[j]
            z = np.r_[tilt[i].inv().apply(z[:3]), rotation.as_quat()]
            sigma = np.r_[[sigma[3]] * 3, sigma[:3]]
        lines.append(f"{i} {j} {int(edge.loop)} " + fields(np.r_[z, sigma]))
    return "\n".join(lines) + "\n"


def solve(raw, edges, *, attitudes=None, method="batch", kernel="cauchy", repeats=1, binary=DEFAULT_BINARY,
          return_switches=False, loop_weights=None):
    mode = "yaw" if attitudes is None else "se3"
    if loop_weights is not None:
        if kernel != "switch" or attitudes is not None:
            raise ValueError("directional weights require xyz+yaw switch factors")
        mode = "yaw-info"
    result = subprocess.run([str(binary), mode, method, kernel, str(repeats)],
                            input=serialize(raw, edges, attitudes, loop_weights), text=True,
                            capture_output=True, check=False, timeout=180)
    if result.returncode:
        raise ValueError(result.stderr.strip() or "solver failed")
    lines = result.stdout.splitlines()
    timing = np.loadtxt(lines[:repeats], ndmin=2)
    end = repeats + len(raw)
    poses = np.loadtxt(lines[repeats:end], ndmin=2)
    switches = np.array([float(line) for line in lines[end:]])
    expected = sum(e.loop for e in edges) if kernel == "switch" else 0
    if len(switches) != expected or not np.isfinite(switches).all():
        raise ValueError("invalid switch output")
    if (poses.shape != (len(raw), 4 if attitudes is None else 7)
            or not np.isfinite(poses).all() or timing.shape != (repeats, 3)):
        raise ValueError("invalid solver output")
    return (poses, timing, switches) if return_switches else (poses, timing)


def apply_se3(estimate, stamps, seed, attitudes, optimized):
    """Interpolate world-frame corrections, clamping outside the keyframe span."""
    corrections = Rotation.from_quat(optimized[:, 3:]) * attitudes.inv()
    offsets = optimized[:, :3] - corrections.apply(seed[:, :3])
    times = np.clip(estimate[:, 0], stamps[0], stamps[-1])
    rotation = Slerp(stamps, corrections)(times)
    delta = np.stack([np.interp(times, stamps, column) for column in offsets.T], axis=1)
    orientation = rotation * Rotation.from_quat(estimate[:, 4:])
    return np.c_[estimate[:, 0], rotation.apply(estimate[:, 1:4]) + delta, orientation.as_quat()]
