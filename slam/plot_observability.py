"""Separate error changes due to extra loops from those due to geometry weights."""

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from slam.cross_data import VIRAL
from slam.observability_front import ARCHIVE
from slam.robust_report import rows

INK = "#133448"
GRAY = "#506a7e"
GREEN = "#006f68"
ORANGE = "#b44a21"


def plot(folder=ARCHIVE, flights=VIRAL, output=Path("media/observability.png")):
    scores = {
        (r["name"], r["case"], r["policy"]): 100 * float(r["rmse_m"]) for r in rows(folder / "scores.csv")
    }
    fig, (ax, gain) = plt.subplots(1, 2, figsize=(12, 5.8), gridspec_kw={"width_ratios": [1.15, 1]})
    fig.subplots_adjust(top=0.72, bottom=0.21, left=0.105, right=0.96, wspace=0.33)
    fig.text(
        0.035,
        0.91,
        "Separating altitude admission from directional weighting",
        fontsize=18,
        color=INK,
        weight="bold",
    )
    fig.text(
        0.035,
        0.848,
        "NTU VIRAL   /   synthetic vertical drift to +50 cm   /   emitted positions",
        color=GRAY,
        fontsize=11,
    )
    index = np.arange(len(flights))
    ax.set_title("Position RMSE (cm)   ·   lower is better", color=INK, loc="left", pad=13, fontsize=12)
    ax.grid(axis="x", color="#e1e9ed")
    for p, title, offset, color in (
        ("pair", "Horizontal gate", -0.245, GRAY),
        ("extended", "Add altitude", 0, ORANGE),
        ("full", "Add full matrix", 0.245, GREEN),
    ):
        values = [scores[n, "vertical", p] for n in flights]
        bars = ax.barh(index + offset, values, height=0.215, color=color, label=title)
        ax.bar_label(bars, fmt="%.2f", padding=4, fontsize=9, color=INK)
    ax.set_xlim(
        0, max(scores[n, "vertical", p] for n in flights for p in ("pair", "extended", "full")) * 1.18
    )
    ax.set_yticks(index, flights)
    ax.invert_yaxis()
    ax.legend(
        fontsize=9, loc="upper center", bbox_to_anchor=(0.5, -0.10), ncol=3, frameon=False, handlelength=1
    )
    gain.set_title("Effect of full weighting (mm)", color=INK, loc="left", pad=13, fontsize=12)
    controls = (("extended", "Nominal"), ("scalar", "Scalar"), ("diagonal", "Diagonal"))
    changes = np.array(
        [
            [10 * (scores[n, "vertical", "full"] - scores[n, "vertical", p]) for p, _ in controls]
            for n in flights
        ]
    )
    limit = max(0.05, np.max(abs(changes)) * 1.2)
    gain.imshow(changes, cmap="BrBG_r", aspect="auto", vmin=-limit, vmax=limit)
    gain.set_xticks(range(len(controls)), [label for _, label in controls])
    gain.set_yticks(index, flights)
    for (i, j), v in np.ndenumerate(changes):
        label = f"{v:+.3f}" if abs(v) >= 0.0005 else "≈ 0"
        gain.text(
            j,
            i,
            label,
            ha="center",
            va="center",
            size=12,
            weight="bold",
            color="white" if abs(v) > 0.62 * limit else INK,
        )
    gain.text(
        0.5,
        -0.16,
        "Full minus control   /   negative favors full",
        transform=gain.transAxes,
        ha="center",
        color=GRAY,
        fontsize=10,
    )
    for a in (ax, gain):
        a.spines[:].set_visible(False)
        a.tick_params(length=0, pad=6, labelcolor=GRAY)
        a.set_axisbelow(True)
    fig.text(
        0.035,
        0.04,
        "The right panel uses identical loop IDs. Each trajectory is aligned once to the available Leica positions.",
        fontsize=10,
        color=GRAY,
    )
    fig.savefig(output, dpi=170)
    plt.close(fig)


if __name__ == "__main__":
    plot()
