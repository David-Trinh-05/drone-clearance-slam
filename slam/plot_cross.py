"""Render the two flight comparisons in centimetres on a common axis."""

from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.ticker import MultipleLocator

from slam.cross_data import ARCHIVE, FLIGHTS
from slam.robust_report import rows


def plot():
    source = rows(ARCHIVE / "trajectories.csv")
    fig, ax = plt.subplots(figsize=(10, 5.0))
    fig.subplots_adjust(top=0.75, bottom=0.22, left=0.18, right=0.94)
    ink, slate, teal, coral = "#102a43", "#506982", "#007f78", "#bd4528"
    fig.text(
        0.04, 0.90, "The same loops hurt both flights until drift is added", color=ink, weight="bold", size=18
    )
    fig.text(
        0.04,
        0.82,
        "NTU VIRAL   /   Leica prism position RMSE after rigid alignment   /   lower is better",
        color=slate,
        size=11,
    )
    for i, name in enumerate(FLIGHTS):
        for drift in (0, 1):
            pair = [
                float(r["rmse_m"]) * 100
                for r in source
                if r["name"] == name
                and int(r["drift"]) == drift
                and (
                    r["stage"] == "odometry"
                    or (r["stage"], r["noise"], r["kernel"]) == ("motion", "motion", "switch")
                )
            ]
            a, b = pair
            y = 3 - i - 2.5 * drift
            color = teal if b < a else coral
            ax.plot(pair, [y, y], lw=3, color=color)
            for val, other, fill in [(a, b, slate), (b, a, color)]:
                side = 1 if val > other else -1
                ax.scatter(val, y, s=105, c=fill, edgecolors="white", linewidths=1.3, zorder=5)
                ax.text(
                    val + side * 0.34,
                    y,
                    f"{val:.2f}",
                    color=fill,
                    ha="left" if side > 0 else "right",
                    va="center",
                    weight="bold",
                    size=11,
                )
    ax.set(xlim=(0, 22), ylim=(-1, 3.55), yticks=[3, 2, 0.5, -0.5], yticklabels=list(FLIGHTS) * 2)
    ax.xaxis.set_major_locator(MultipleLocator(2))
    ax.tick_params(length=0, colors=slate, pad=8)
    ax.grid(axis="x", color="#e1eaf1")
    ax.set_axisbelow(True)
    ax.spines[:].set_visible(False)
    for y, title in ((2.5, "Recorded"), (0, "Drift added")):
        ax.text(-2.5, y, title, ha="right", va="center", weight="bold", color=ink)
    ax.axhline(1.25, color="#dae4eb", lw=1)
    for x, color, label in (
        (0.04, slate, "●  Odometry"),
        (0.23, coral, "●  Higher error with loops"),
        (0.54, teal, "●  Lower error with loops"),
    ):
        fig.text(x, 0.058, label, color=color, weight="bold", size=10)
    fig.text(0.95, 0.058, "RMSE (cm)", ha="right", color=slate, size=10)
    fig.savefig(Path("media/cross-dataset.png"), dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    plot()
