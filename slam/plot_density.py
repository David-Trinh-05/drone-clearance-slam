"""Show the predefined five-second comparison and its randomized controls."""

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from slam.cross_data import FLIGHTS
from slam.density_study import ARCHIVE, PRIMARY
from slam.robust_report import rows

INK = "#11324a"
SLATE = "#526d82"
TEAL = "#007168"
RUST = "#ae431c"
LABELS = {
    "odometry": "Odometry only",
    "all": "All loops",
    "density": "Local density",
    "uniform": "Uniform scale",
    "thin": "Thin in time",
}


def plot():
    fig, axes = plt.subplots(1, 2, figsize=(11, 5.3), sharey=True)
    fig.subplots_adjust(left=0.18, right=0.965, top=0.72, bottom=0.24, wspace=0.16)
    fig.text(0.04, 0.90, "Does local loop density improve the trajectory?", color=INK, weight="bold", size=19)
    fig.text(
        0.04,
        0.827,
        "Fixed deskewed pairs    /    5 s neighbourhood    /    position RMSE in cm    /    lower is better",
        color=SLATE,
        size=11,
    )
    records = rows(ARCHIVE / "scores.csv")
    for ax, name, limits in zip(axes, FLIGHTS, [(7, 14), (11, 14)], strict=True):
        selected = [
            r
            for r in records
            if r["source"] == "fixed"
            and r["drift"] == "0"
            and r["name"] == name
            and int(r["window_s"]) in (0, PRIMARY)
        ]
        ax.set_xlim(*limits)
        ax.set_ylim(-0.55, 4.55)
        ax.set_yticks(range(4, -1, -1), LABELS.values())
        ax.set_xticks(range(limits[0], limits[1] + 1))
        ax.set_title(name, color=INK, loc="left", weight="bold", size=13, pad=9)
        ax.spines[:].set_visible(False)
        ax.tick_params(length=0, pad=10, labelcolor=SLATE, labelsize=11)
        ax.grid(axis="x", color="#d9e4eb")
        ax.set_axisbelow(True)
        ax.axhspan(0.5, 2.5, color="#f0f6f7", zorder=-1)
        for y, (key, color) in enumerate(zip(LABELS, [INK, SLATE, RUST, TEAL, SLATE], strict=True)):
            value = next(float(r["rmse_m"]) * 100 for r in selected if r["policy"] == key)
            control = {"density": "shuffle", "thin": "subset"}.get(key)
            if control:
                samples = [float(r["rmse_m"]) * 100 for r in selected if r["policy"] == control]
                ax.scatter(
                    samples,
                    4 - y - 0.27 + np.linspace(-0.065, 0.065, len(samples)),
                    s=16,
                    c="#788da2",
                    alpha=0.6,
                    edgecolor="none",
                )
            ax.scatter(value, 4 - y, color=color, s=105, edgecolors="white", linewidths=1, zorder=4)
            ax.annotate(
                f"{value:.2f}",
                (value, 4 - y),
                xytext=(10, 0),
                textcoords="offset points",
                va="center",
                size=11,
                color=color,
                weight="bold",
            )
    fig.text(
        0.04,
        0.09,
        "Small dots show 32 shuffled weight assignments under local density and 32 equal-size random subsets under thinning.",
        size=10,
        color=SLATE,
    )
    fig.text(
        0.04,
        0.032,
        "The shaded rows have equal total loop weight before switch optimization. Each panel uses its own horizontal scale.",
        size=10,
        color=SLATE,
    )
    fig.savefig(Path("media/loop-density.png"), dpi=145)
    plt.close(fig)


if __name__ == "__main__":
    plot()
