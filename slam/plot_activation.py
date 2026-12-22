"""Compare final-map and immutable pose errors, with the actual release timeline."""

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from slam.activation_study import ARCHIVE, FLIGHTS
from slam.robust_report import rows

INK = "#143348"
SLATE = "#546b80"
TEAL = "#00726c"
RUST = "#b14320"


def plot():
    scores = rows(ARCHIVE / "scores.csv")
    emitted = rows(ARCHIVE / "emitted.csv")
    events = rows(ARCHIVE / "events.csv")
    trace = rows(ARCHIVE / "trace.csv")
    fig, axes = plt.subplots(2, 2, figsize=(11.7, 6.4), gridspec_kw={"height_ratios": [2.7, 1]})
    fig.subplots_adjust(top=0.74, bottom=0.18, left=0.15, right=0.96, wspace=0.19, hspace=0.51)
    fig.text(
        0.04,
        0.925,
        "Late corrections help the final trajectory more than emitted poses",
        size=16,
        color=INK,
        weight="bold",
    )
    fig.text(
        0.04,
        0.864,
        "NTU VIRAL   /   injected unit drift   /   position RMSE in cm   /   lower is better",
        color=SLATE,
        size=11,
    )
    for k, name in enumerate(FLIGHTS):
        top, line = axes[:, k]
        batch = {
            r["policy"]: float(r["rmse_m"]) * 100
            for r in scores
            if r["name"] == name and r["source"] == "search" and r["case"] == "unit" and r["percent"] == "100"
        }
        online = {
            r["policy"]: float(r["rmse_m"]) * 100
            for r in emitted
            if r["name"] == name and r["case"] == "unit"
        }
        for ax in (top, line):
            ax.spines[:].set_visible(False)
            ax.tick_params(length=0, labelcolor=SLATE, pad=7)
            ax.grid(axis="x", color="#dce5eb")
            ax.set_axisbelow(True)
        top.set_title(name, loc="left", color=INK, size=12, pad=8, weight="bold")
        top.set(xlim=(0, 23.7), ylim=(-0.5, 2.5), xticks=[0, 5, 10, 15, 20])
        top.set_yticks([2, 1, 0], ["Never", "Always", "Consensus"] if not k else [""] * 3)
        for y, policy in enumerate(("consensus", "always", "never")):
            for offset, table, color in ((0.17, batch, TEAL), (-0.17, online, RUST)):
                val = table[policy]
                top.barh(y + offset, val, height=0.27, color=color)
                top.text(
                    val + 0.35, y + offset, f"{val:.2f}", va="center", size=10, color=color, weight="bold"
                )
        selected = [
            r for r in events if r["name"] == name and r["source"] == "search" and r["case"] == "unit"
        ]
        last = max(float(r["t_s"]) for r in trace if r["name"] == name)
        times = np.array([float(r["release_s"]) for r in selected])
        active = np.array([int(r["consensus"]) for r in selected], bool)
        line.vlines(times, 0.77, 1.22, color="#7a8d9d", lw=1)
        line.vlines(times[active], -0.22, 0.22, color=TEAL, lw=1.7)
        first = times[active][0]
        line.text(
            first - 0.035 * last,
            0,
            f"First insertion at {first:.0f} s",
            ha="right",
            va="center",
            color=TEAL,
            size=10,
        )
        line.set(xlim=(0, last), ylim=(-0.36, 1.36), xlabel="Elapsed time (s)")
        line.set_yticks([1, 0], ["Available", "Inserted"] if not k else ["", ""])
        line.xaxis.label.set_color(SLATE)
    fig.text(0.15, 0.067, "■  Final trajectory after graph optimization", color=TEAL, size=10, weight="bold")
    fig.text(0.54, 0.067, "■  Poses as emitted, with no later revisions", color=RUST, size=10, weight="bold")
    fig.savefig(Path("media/loop-activation.png"), dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    plot()
