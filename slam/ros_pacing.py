"""Schedule recorded scans against an absolute, monotonic replay clock."""

from time import perf_counter_ns, sleep

import numpy as np


def schedule(stamps, rate):
    """Integer wall-clock offsets, with no drift from accumulating periods."""
    t = np.asarray(stamps, dtype=float)
    if not np.isfinite(rate) or rate <= 0:
        raise ValueError("rate must be finite and positive")
    if t.ndim != 1 or not len(t) or not np.isfinite(t).all() or np.any(np.diff(t) <= 0):
        raise ValueError("expected strictly increasing finite timestamps")
    with np.errstate(over="ignore", invalid="ignore"):
        offsets = np.rint((t - t[0]) * 1e9 / rate)
    if offsets[-1] >= 2**63 or np.any(np.diff(offsets) <= 0):
        raise ValueError("rate exceeds nanosecond clock range")
    return offsets.astype(np.int64)


def wait_until(target_ns, clock=perf_counter_ns, pause=sleep):
    """Return immediately for overdue frames. Keep subsequent deadlines fixed."""
    while (now := clock()) < target_ns:
        pause((target_ns - now) / 1e9)
    return now
