"""Plot the distributions measured by the two distinct ROS replay clients."""

import csv
import gzip
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from slam.ros_performance import GRAPHS, ROOT, SCANS

INK, MUTED, TEAL, RUST = "#142f47", "#486581", "#00786a", "#b44716"


def series(run, selection):
    with gzip.open(ROOT / "performance" / f"{run}.csv.gz", "rt") as stream:
        rows = list(csv.DictReader(stream))
    if selection == "scans":
        return [float(r["elapsed_ms"]) for r in rows]
    return [int(r["elapsed_ns"]) / 1e6 for r in rows if (int(r["decision"]) >= 2) == (selection == "insert")]


def chart(ax, selection, names, title, note, xmax):
    ax.set_title(title, loc="left", pad=29, fontsize=15, color=INK, weight="bold")
    ax.text(0, 1.065, note, transform=ax.transAxes, color=MUTED, fontsize=10)
    pct = np.linspace(0, 100, 501)
    for label, runs, color in names:
        curves = np.array([np.percentile(series(r, selection), pct) for r in runs])
        med = np.median(curves, axis=0)
        ax.fill_betweenx(pct, curves.min(0), curves.max(0), color=color, alpha=0.14)
        ax.plot(med, pct, label=label, color=color, lw=2.2)
        ax.scatter(med[475], 95, s=40, color=color, zorder=4)
    ax.set(xlim=(0, xmax), ylim=(0, 104), yticks=[0, 25, 50, 75, 95])
    ax.axhline(95, color=MUTED, lw=0.7, linestyle="--")
    ax.set_xlabel("Round trip (ms)", color=MUTED)
    ax.tick_params(colors=MUTED, length=0, pad=6)
    ax.grid(color="#dbe5eb", lw=0.7)
    ax.set_axisbelow(True)
    for spine in ax.spines.values():
        spine.set_visible(False)
    ax.legend(loc="lower right", framealpha=0.95, edgecolor="none", fontsize=10)


def main():
    fig, axes = plt.subplots(1, 3, figsize=(14.5, 5.7))
    fig.subplots_adjust(left=0.055, right=0.98, bottom=0.23, top=0.69, wspace=0.21)
    fig.text(0.042, 0.9, "Where does the ROS 2 pipeline save time?", fontsize=23, color=INK, weight="bold")
    fig.text(
        0.043,
        0.82,
        "Share of requests completed by each time. Dots mark P95. Shading spans repeated runs.",
        fontsize=13,
        color=MUTED,
    )
    batch = [r for r in GRAPHS if r.startswith("batch")]
    inc = [r for r in GRAPHS if r.startswith("isam")]
    graphs = [("Batch", batch, RUST), ("iSAM2", inc, TEAL)]
    scans = [
        ("P6", [SCANS[0], SCANS[-1]], RUST),
        ("P7 · one worker", [SCANS[1], SCANS[-2]], MUTED),
        ("P7 · four workers", SCANS[2:4], TEAL),
    ]
    chart(axes[0], "scans", scans, "Cloud + odometry", "331 keyframes per pass · SBS 01", 600)
    chart(axes[1], "insert", graphs, "Graph with insertion", "1,298 requests per pass · 45 scenarios", 37)
    chart(axes[2], "other", graphs, "Graph without insertion", "11,851 requests per pass · 45 scenarios", 1.6)
    axes[0].set_ylabel("Completed (%)", color=MUTED)
    fig.text(
        0.044,
        0.065,
        "Local Jazzy services on i7-13700H   ·   Different x scales, long tails clipped   ·   NTU VIRAL, Nguyen et al.   ·   CC BY-NC-SA 4.0",
        color=MUTED,
        fontsize=11,
    )
    fig.savefig(Path("media/performance.png"), dpi=145)
    plt.close(fig)


if __name__ == "__main__":
    main()
