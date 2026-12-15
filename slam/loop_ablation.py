"""Evaluate the two accepted NTU VIRAL eee_03 loop factors independently."""
import argparse
import csv
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from odometry.evaluate import MAX_GAP_S, aligned_errors, evaluate, trajectory
from slam.backend import PoseGraph
from slam.graph import compose, optimize
from slam.replay import corrected_trajectory, replay


def solve_subset(source, keep):
    """Replay frozen edges in arrival order, solving at each retained loop."""
    result = PoseGraph()
    result.frames = source.frames
    result.poses = [source.frames[0].odom.copy()]
    for edge in source.edges:
        if edge.loop:
            if (edge.start, edge.end) not in keep:
                continue
            result.poses = list(optimize(result.poses, [*result.edges, edge]))
        else:
            if edge.start != len(result.poses) - 1 or edge.end != len(result.poses):
                raise ValueError("Expected a time-ordered odometry chain")
            result.poses.append(compose(result.poses[-1], edge.transform))
        result.edges.append(edge)
    return result


def compare(sensors, estimate, reference, condition, axes=None):
    source = replay(sensors, estimate)
    pairs = [(e.start, e.end) for e in source.edges if e.loop]
    if len(pairs) != 2 or len(set(pairs)) != 2:
        raise ValueError(f"Expected two distinct accepted loop edges, got {pairs}")
    a, b = pairs
    for label, keep in [('none', []), ('A', [a]), ('B', [b]), ('AB', pairs)]:
        graph = solve_subset(source, keep)
        if label == 'AB':
            np.testing.assert_allclose(graph.poses, source.poses, atol=1e-8, rtol=0)
        corrected = corrected_trajectory(estimate, graph)
        if not keep:
            np.testing.assert_allclose(corrected[:, 1:], estimate[:, 1:], atol=1e-8, rtol=0)
        if axes is not None:
            times, errors = aligned_errors(corrected, reference)
            seconds = times - estimate[0, 0]
            distance = 100 * np.linalg.norm(errors, axis=1)
            gaps = np.flatnonzero(np.diff(times) > MAX_GAP_S) + 1
            if not keep:
                baseline = distance
            else:
                ax = axes[{'A': 0, 'B': 1, 'AB': 2}[label]]
                for values, color in [(baseline, '#7b8c9d'), (distance, '#007566')]:
                    ax.plot(np.insert(seconds, gaps, np.nan), np.insert(values, gaps, np.nan),
                            color=color, linewidth=1.3)
                for _, end in keep:
                    when = source.frames[end].stamp * 1e-9 - estimate[0, 0]
                    ax.axvline(when, color='#b55816', linestyle='--', linewidth=1)
                ax.set_title(' + '.join(f'{i}–{j}' for i, j in keep), loc='left', fontsize=11)
                ax.grid(axis='y', alpha=0.2)
                ax.spines[['top', 'right']].set_visible(False)
        stats = evaluate(corrected, reference)
        yield dict(condition=condition, loops=label, keyframes=len(source.frames),
                   edges=' '.join(f'{i}-{j}' for i, j in keep),
                   matches=stats['matched_samples'], pairs_1s=stats['displacement_pairs'],
                   **{name: f'{stats[name]:.8f}' for name in
                      ('ate_rmse_m', 'ate_p95_m', 'displacement_rmse_1s_m')})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('original_bag', type=Path)
    parser.add_argument('sensor_bag', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--plot', type=Path, help='Optional error plot (requires matplotlib)')
    args = parser.parse_args()
    if args.plot:
        import matplotlib.pyplot as plt
        fig, panels = plt.subplots(2, 3, figsize=(12, 5.5), sharex=True, sharey=True)
        fig.subplots_adjust(left=.09, right=.98, top=.79, bottom=.12, hspace=.48, wspace=.13)
    reference = trajectory(args.original_bag, '/leica/pose/relative')
    path = Path(__file__).resolve().parents[1] / 'results/odometry/eee_03.csv'
    raw = np.loadtxt(path, delimiter=',', skiprows=1)
    fraction = (raw[:, 0] - raw[0, 0]) / (raw[-1, 0] - raw[0, 0])
    rows = []
    for label, change in [('recorded', (0, 0, 0, 0)), ('drift', (0.50, 0.25, 0.05, 0.02))]:
        estimate = raw.copy()
        drift = fraction[:, None] * change
        estimate[:, 1:4] += drift[:, :3]
        estimate[:, 4:] = (Rotation.from_euler('z', drift[:, 3])
                           * Rotation.from_quat(raw[:, 4:])).as_quat()
        axes = panels[int(label == 'drift')] if args.plot else None
        rows.extend(compare(args.sensor_bag, estimate, reference, label, axes))
    if args.plot:
        fig.text(.04, .925, 'NTU VIRAL eee_03   /   Aligned position error (cm)',
                 weight='bold', size=16, color='#123347')
        panels[0, 0].set_ylabel('Recorded odometry')
        panels[1, 0].set_ylabel('Injected drift')
        fig.legend(panels[0, 0].lines[:3], ['No loops', 'Selected loops', 'Loop accepted'],
                   loc='upper left', bbox_to_anchor=(.03, .91), frameon=False, ncol=3)
        fig.supxlabel('Elapsed time (s)', fontsize=11)
        fig.savefig(args.plot, dpi=170)
    with args.output.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0], lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


if __name__ == '__main__':
    main()
