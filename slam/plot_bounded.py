"""Compare emitted accuracy and the size of individual corrections on the three flights."""

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Patch

from slam.bounded_study import ARCHIVE
from slam.cross_data import HOLDOUT, VIRAL
from slam.robust_report import rows

INK = "#153449"
MUTED = "#526d80"
TEAL = "#007469"
OCHRE = "#bb5120"


def plot(source=ARCHIVE, flights=VIRAL, output=Path("media/bounded.png")):
    data = [r for r in rows(source / "scores.csv") if r["case"] == "unit"]
    fig, axes = plt.subplots(2, len(flights), figsize=(12.4, 7))
    fig.subplots_adjust(top=0.74, bottom=0.14, left=0.10, right=0.955, wspace=0.19, hspace=0.56)
    fig.text(
        0.035,
        0.925,
        "What changes when a drone corrects its position earlier?",
        size=17,
        weight="bold",
        color=INK,
    )
    fig.text(
        0.035,
        0.868,
        "NTU VIRAL   /   synthetic unit drift   /   one rigid alignment per emitted trajectory",
        size=11,
        color=MUTED,
    )
    fig.legend(
        handles=[
            Patch(color=c, label=s)
            for c, s in [
                (MUTED, "Immediate correction"),
                (TEAL, "Bounded correction"),
                (OCHRE, "Odometry alone"),
            ]
        ],
        loc="upper right",
        bbox_to_anchor=(0.965, 0.85),
        ncol=3,
        frameon=False,
        labelcolor=INK,
    )
    for col, name in enumerate(flights):
        rec = {(r["gate"], r["mode"]): r for r in data if r["name"] == name}
        axes[0, col].set_title(
            name + ("   /   HELD OUT" if name == HOLDOUT else "   /   DEVELOPMENT"),
            fontsize=11,
            color=INK,
            weight="bold",
            loc="left",
            pad=12,
        )
        for row, (field, title) in enumerate(
            [("rmse_m", "Emitted position RMSE (cm)"), ("max_step_m", "Largest correction (cm)")]
        ):
            ax = axes[row, col]
            ax.spines[:].set_visible(False)
            ax.tick_params(length=0, labelcolor=MUTED, labelsize=9)
            ax.grid(axis="y", color="#e0e8ec")
            ax.set_axisbelow(True)
            if col == 0:
                ax.set_ylabel(title, color=INK, size=10, labelpad=9)
            ax.set_xticks(range(3), ["Always", "Triple", "Pair"])
            ax.set_xlim(-0.52, 2.52)
            ax.set_ylim(0, max(6, max(float(r[field]) * 100 for r in data)) * 1.22)
            if row == 0:
                base = float(rec["never", "immediate"][field]) * 100
                ax.axhline(base, color=OCHRE, linestyle="--", lw=1.5)
                ax.text(
                    2.44,
                    base,
                    f"{base:.2f}",
                    ha="right",
                    va="bottom",
                    color=OCHRE,
                    fontsize=9,
                    bbox={"fc": "white", "ec": "none", "pad": 0.5},
                )
            for m, mode in enumerate(("immediate", "bounded")):
                color = (MUTED, TEAL)[m]
                heights = [100 * float(rec[gate, mode][field]) for gate in ("always", "consensus", "pair")]
                bars = ax.bar(np.arange(3) + (-0.20 if m == 0 else 0.20), heights, width=0.36, color=color)
                ax.bar_label(
                    bars,
                    fmt="%.2f",
                    color=INK,
                    fontsize=8.5,
                    padding=2,
                    bbox={"fc": "white", "ec": "none", "pad": 0.35},
                )
    fig.text(
        0.035,
        0.05,
        "Triple requires two supporting proposals. Pair requires one and checks horizontal drift. "
        "The limiter caps each position adjustment at 5 cm.",
        color=MUTED,
        size=10,
    )
    fig.savefig(output, dpi=175)
    plt.close(fig)


if __name__ == "__main__":
    plot()
