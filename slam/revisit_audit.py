"""Post-hoc prism proximity for accepted and missed revisits, without pose labels."""
import argparse
import json
from pathlib import Path

import numpy as np

from odometry.evaluate import MAX_GAP_S, trajectory


def audit(data, truth):
    times = np.array(data["stamps"]) * 1e-9
    points = np.asarray(data["odom"])[:, :3]
    travel = np.r_[0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
    acceptable = (times[:, None] - times >= 12) & (travel[:, None]-travel >= 6.5)
    t = truth[:, 0]
    j = np.searchsorted(t, times).clip(1, len(t)-1)
    valid = (times >= t[0]) & (times <= t[-1]) & (t[j]-t[j-1] <= MAX_GAP_S)
    matched = acceptable & valid[:, None] & valid[None, :]
    prism = np.stack([np.interp(times, t, x) for x in truth[:, 1:4].T], axis=1)
    distance = np.linalg.norm(prism[:, None] - prism, axis=2)
    accepted = np.zeros_like(matched)
    for e in data["edges"]:
        if e["loop"]:
            accepted[e["end"], e["start"]] = True
    result = dict(frames=len(times), supported=int(valid.sum()),
                  eligible_pairs=int(acceptable.sum()), supported_pairs=int(matched.sum()),
                  accepted=[dict(start=int(i), end=int(k),
                                 prism_m=float(distance[k, i]) if matched[k, i] else None)
                            for k, i in zip(*np.where(accepted))], radii=[])
    for radius in (.75, 1.25, 1.75):
        near = matched & (distance <= radius)
        hit = accepted & near
        n_hit = int(hit.sum())
        n_accept = int((accepted & matched).sum())
        n_revisits = int(near.any(axis=1).sum())
        result["radii"].append(dict(radius_m=radius, close_pairs=int(near.sum()),
                                    revisit_frames=n_revisits, accepted_supported=n_accept,
                                    close_accepted=n_hit, hits_by_frame=int(hit.any(axis=1).sum()),
                                    precision=n_hit/n_accept if n_accept else None,
                                    frame_recall=int(hit.any(axis=1).sum())/n_revisits if n_revisits else None))
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("graph", type=Path)
    parser.add_argument("bag", type=Path)
    args = parser.parse_args()
    data = json.loads(args.graph.read_text())
    print(json.dumps(audit(data, trajectory(args.bag, "/leica/pose/relative")), indent=2, allow_nan=False))
