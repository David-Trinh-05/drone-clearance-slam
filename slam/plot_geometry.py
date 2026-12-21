"""Draw two KITTI 07 proposals and the cost of dropping its only loop."""

import matplotlib.pyplot as plt
import numpy as np

from slam.geometric_gate import AdjacentScans
from slam.geometry_structure import upright
from slam.geometry_study import ARCHIVE, graph, trials
from slam.graph import rotate
from slam.robust_report import rows
from slam.transfer_loops import factors

INK, TEAL, ORANGE = "#142f46", "#007d79", "#c54b18"


def examples(data):
    _, edges = factors(data, 0)
    for k, size, bearing, _, trial in trials(edges):
        if size == 2 and bearing == 225:
            yield 2, 107, trial[k].transform, "Injected 2 m shift"
    for row in rows(ARCHIVE / "candidates.csv"):
        if (row["sequence"], row["start"], row["end"]) == ("kitti07", "66", "92"):
            yield (
                66,
                92,
                np.array([float(row[f]) for f in ("x", "y", "z", "yaw")]),
                "Distant lookalike",
            )


def main():
    plt.rcParams.update(
        {"text.color": INK, "xtick.color": INK, "ytick.color": INK, "font.size": 10}
    )
    fig, axes = plt.subplots(1, 3, figsize=(13, 4.7), width_ratios=[1, 1, 1.14])
    fig.subplots_adjust(top=0.72, bottom=0.21, left=0.035, right=0.97, wspace=0.27)
    fig.text(
        0.035,
        0.90,
        "KITTI 07    /    Can nearby scans confirm a loop closure?",
        size=18,
        weight="bold",
    )
    fig.text(
        0.035,
        0.82,
        "Top view of upright surfaces at the proposed transform    •    50 × 50 m window",
    )
    for ax in axes:
        ax.spines[:].set_visible(False)
        ax.tick_params(length=0)
    data = graph("kitti07")
    with np.load(ARCHIVE / "kitti07.npz") as cache:
        gate = AdjacentScans(data, cache)
        for ax, (i, j, z, label) in zip(axes[:2], examples(data), strict=True):
            result = gate.check(i, j, z)
            a, _ = upright(gate.neighbours(i))
            b, _ = upright(gate.neighbours(j))
            b = rotate(b, z[3]) + z[:3]
            ax.set_facecolor("#edf3f6")
            for points, color in [(a, TEAL), (b, ORANGE)]:
                ax.scatter(*points[:, :2].T, color=color, s=5, alpha=0.68, lw=0)
            ax.set(xlim=(-25, 25), ylim=(-25, 25), xticks=[], yticks=[], aspect="equal")
            ax.set_title(f"{i}–{j}   /   {label}", weight="bold", fontsize=11, pad=10)
            outcome = "Accepted in error" if result.accepted else "Rejected"
            ax.set_xlabel(
                f"{outcome}\nProbe shift  {result.correction_m:.3f} m",
                color=INK,
                labelpad=10,
            )
    ax = axes[2]
    ax.set_title("Mean trajectory RMSE (m)", weight="bold", fontsize=11, pad=10)
    table = rows(ARCHIVE / "summary.csv")
    for policy, name, color, marker in [
        ("unchanged", "Original", ORANGE, "o"),
        ("adjacent", "Verified", TEAL, "s"),
    ]:
        curve = sorted(
            (float(r["bias_m"]), float(r["mean_ate_m"]))
            for r in table
            if (r["sequence"], r["kernel"], r["policy"], r["abs_yaw_deg"])
            == ("kitti07", "switch", policy, "0")
        )
        ax.plot(*zip(*curve), marker=marker, color=color, label=name, lw=2)
    ax.set(xticks=[0, 0.25, 0.5, 1, 2], ylim=(0.3, 0.72))
    ax.set_xticklabels(["0", ".25", ".50", "1", "2"])
    ax.set_xlabel("Injected translation (m)", color=INK, labelpad=8)
    ax.grid(axis="y", color="#d9e4ef")
    ax.legend(frameon=False, loc="upper left")
    fig.text(0.035, 0.042, "●  Earlier neighbourhood", color=TEAL)
    fig.text(0.23, 0.042, "●  Later neighbourhood", color=ORANGE)
    fig.text(
        0.655, 0.042, "Switchable constraints   /   8 bearings per shift", fontsize=9
    )
    fig.savefig("media/geometry-gate.png", dpi=155)


if __name__ == "__main__":
    main()
