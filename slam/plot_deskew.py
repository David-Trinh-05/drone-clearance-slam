"""Plot the trajectory comparison and paired displacement errors from the archive."""

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from slam.cross_data import FLIGHTS
from slam.deskew import ARCHIVE
from slam.robust_report import rows

INK = "#102c44"
SLATE = "#52697e"
TEAL = "#00766e"
RUST = "#b44623"


def plot():
    data = rows(ARCHIVE / "trajectories.csv")
    fig, axes = plt.subplots(2, 2, figsize=(11, 7), gridspec_kw={"width_ratios": [1.9, 1]})
    fig.subplots_adjust(left=0.18, right=0.95, top=0.77, bottom=0.13, wspace=0.33, hspace=0.47)
    fig.text(0.035, 0.92, "Deskewing reduces loop error on both flights", size=21, weight="bold", color=INK)
    fig.text(
        0.035,
        0.86,
        "NTU VIRAL   /   same points, pairs and ICP seeds   /   no injected drift",
        size=12,
        color=SLATE,
    )
    fig.text(0.18, 0.79, "Trajectory RMSE  (cm)", size=12, color=INK, weight="bold")
    fig.text(0.691, 0.79, "Pair distance error  (cm)", size=12, color=INK, weight="bold")
    for index, name in enumerate(FLIGHTS):
        left, right = axes[index]
        lookup = {
            r["mode"]: float(r["rmse_m"]) * 100 for r in data if r["name"] == name and r["drift"] == "0"
        }
        colors = [INK, RUST, "#6d8799", "#6d8799", TEAL]
        for ax in (left, right):
            ax.spines[:].set_visible(False)
            ax.tick_params(length=0, pad=6, labelcolor=SLATE, labelsize=10)
            ax.grid(axis="x", color="#dfe7ee")
            ax.set_axisbelow(True)
        y = np.arange(5)[::-1]
        vals = [lookup[k] for k in ("odometry", "raw", "translation", "rotation", "both")]
        left.barh(y, vals, height=0.62, color=colors)
        left.set(
            xlim=(0, 19.4),
            xticks=[0, 4, 8, 12, 16],
            yticks=y,
            yticklabels=["Odometry only", "Raw loops", "Translation", "Rotation", "Both"],
        )
        for k, x, color in zip(y, vals, colors):
            left.text(x + 0.24, k, f"{x:.2f}", va="center", color=color, weight="bold")
        left.text(-0.285, 1.02, name, transform=left.transAxes, color=INK, size=12, weight="bold")
        pairs = rows(ARCHIVE / f"{name}-errors.csv")
        a, b = (
            np.array([float(r["abs_error_m"]) * 100 for r in pairs if r["mode"] == mode and r["actual_m"]])
            for mode in ("raw", "both")
        )
        limit = np.ceil(max(a.max(), b.max()) / 5) * 5
        right.plot([0, limit], [0, limit], ls="--", lw=1, color=SLATE)
        right.scatter(a, b, s=17, c=np.where(a > b, TEAL, RUST), alpha=0.78, edgecolors="none")
        right.set(xlim=(0, limit), ylim=(0, limit))
        right.set_ylabel("Deskewed", color=SLATE)
        right.text(
            0.04,
            0.96,
            f"{sum(a > b)}/{len(a)} lower",
            ha="left",
            va="top",
            color=TEAL,
            weight="bold",
            transform=right.transAxes,
            bbox={"facecolor": "white", "edgecolor": "none", "alpha": 0.88},
        )
    axes[-1, 1].set_xlabel("Raw", color=SLATE)
    fig.text(
        0.035,
        0.026,
        "Odometry alone still has the lowest trajectory error. Points below the dashed line improved.",
        size=11,
        color=SLATE,
    )
    fig.savefig(Path("media/deskew.png"), dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    plot()
