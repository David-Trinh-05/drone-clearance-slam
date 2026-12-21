"""Display the actual upright point sets underlying the four coverage votes on KITTI 07 and 00."""

import matplotlib.pyplot as plt
import numpy as np

from slam.geometric_gate import AdjacentScans
from slam.robust_report import rows
from slam.temporal_gate import MIN_COVERAGE, TemporalGate, lift
from slam.temporal_study import ARCHIVE, inputs

INK, TEAL, ORANGE = "#142f46", "#00776d", "#bd4515"


def views(gate, i, j, z):
    votes = gate.check(i, j, z, j + 2, register=False)
    pose = (
        gate.poses[i] @ lift(z, gate.adjacent.tilt[i], gate.adjacent.tilt[j]) @ np.linalg.inv(gate.poses[j])
    )
    for v in votes:
        q = j + v.offset
        a, _ = gate.surfaces(v.anchor)
        b, _ = gate.surfaces(q)
        predicted = np.linalg.inv(gate.poses[v.anchor]) @ pose @ gate.poses[q]
        yield v, a, b @ predicted[:3, :3].T + predicted[:3, 3]


def main():
    examples = [
        ("07", 66, 92, "False • rejected"),
        ("07", 2, 107, "Original • kept"),
        ("00", 12, 56, "False • kept"),
    ]
    plt.rcParams.update({"text.color": INK, "font.size": 10})
    fig, axes = plt.subplots(3, 4, figsize=(12.4, 9.5))
    fig.subplots_adjust(top=0.835, bottom=0.105, left=0.195, right=0.98, wspace=0.10, hspace=0.35)
    fig.text(0.04, 0.945, "KITTI    /    Does the match hold as the car moves?", weight="bold", size=19)
    fig.text(
        0.04,
        0.899,
        f"Require 3 of 4 votes    •    Each vote needs {MIN_COVERAGE:.0%} upright surface coverage in both directions",
    )
    for line, (seq, i, j, label) in enumerate(examples):
        name = "kitti" + seq
        with np.load(ARCHIVE / f"{name}.npz") as cache:
            gate = TemporalGate(AdjacentScans(inputs(name), dict(cache)))
        pair = next(
            r for r in rows(ARCHIVE / f"{name}-candidates.csv") if int(r["start"]) == i and int(r["end"]) == j
        )
        z = np.array([float(pair[k]) for k in ("x", "y", "z", "yaw")])
        measurements = list(views(gate, i, j, z))
        n = sum(v.supports for v, _, _ in measurements)
        cy = 0.735 - 0.266 * line
        fig.text(0.04, cy + 0.04, label, weight="bold", size=12)
        fig.text(0.04, cy - 0.005, f"KITTI {seq}  /  {i}–{j}", size=12)
        fig.text(0.04, cy - 0.060, f"{n}/4 votes", size=16, weight="bold", color=TEAL if n >= 3 else ORANGE)
        for ax, (v, a, b) in zip(axes[line], measurements, strict=True):
            ax.set_facecolor("#eff4f6")
            for pts, color in [(a, TEAL), (b, ORANGE)]:
                ax.scatter(*pts[:, :2].T, color=color, s=4.5, alpha=0.7, lw=0)
            ax.spines[:].set_visible(False)
            ax.set(xlim=(-25, 25), ylim=(-25, 25), xticks=[], yticks=[], aspect="equal")
            if not line:
                ax.set_title(f"j {v.offset:+d}", color=INK, weight="bold", pad=8, fontsize=12)
            ax.set_xlabel(
                f"{v.coverage:.1%}   /   " + ("pass" if v.supports else "fail"),
                color=TEAL if v.supports else ORANGE,
                weight="bold",
                labelpad=6,
                fontsize=11,
            )
    fig.text(0.04, 0.042, "●  Historical scan", color=TEAL)
    fig.text(0.215, 0.042, "●  Propagated query", color=ORANGE)
    fig.text(0.46, 0.042, "Top view   /   50 × 50 m crop   /   Scores use the full 3D scans")
    fig.savefig("media/temporal-votes.png", dpi=155)


if __name__ == "__main__":
    main()
