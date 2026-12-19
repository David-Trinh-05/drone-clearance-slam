"""Render both figures from the archived CSVs. No raw recordings required."""

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from slam.robust_report import ARCHIVE, rows
from slam.robust_study import KERNELS, SEQUENCES

INK = "#132F48"
COLORS = ["#8C9CAC", "#D97324", "#087D77", "#414EAE"]
plt.rcParams.update(
    {
        "text.color": INK,
        "axes.labelcolor": INK,
        "xtick.color": INK,
        "ytick.color": INK,
        "font.size": 11,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.spines.left": False,
        "axes.edgecolor": "#c9d6e2",
        "ytick.major.size": 0,
    }
)


def plot(folder=ARCHIVE, out=Path("media")):
    table = rows(folder / "summary.csv")
    fig, axes = plt.subplots(1, 5, figsize=(13, 4.6))
    fig.subplots_adjust(left=0.055, right=0.99, top=0.69, bottom=0.21, wspace=0.36)
    fig.text(
        0.025, 0.905, "How much trajectory error remains after a 2 m loop fault?", fontsize=19, weight="bold"
    )
    fig.text(
        0.025,
        0.82,
        "Mean ATE RMSE in metres   /   Original odometry   /   Each panel has its own vertical scale",
        fontsize=12,
    )
    for ax, name, title in zip(
        axes, SEQUENCES, ["NTU · eee_02", "NTU · eee_03", "KITTI · 06", "Oxford · Maths", "TUM · Room"]
    ):
        group = {
            r["kernel"]: r
            for r in table
            if r["sequence"] == name and r["drift"] == "0" and r["bias_m"] == "2.0"
        }
        y = [float(group[k]["mean_ate_m"]) for k in KERNELS]
        bars = ax.bar(range(4), y, color=COLORS, width=0.77)
        ax.bar_label(bars, fmt="%.2f", padding=3, fontsize=10, weight="bold")
        ax.set_title(title, fontsize=12, weight="bold", pad=9)
        ax.set_ylim(0, max(y) * 1.21)
        ax.set_axisbelow(True)
        ax.grid(axis="y", color="#dce6ed")
        ax.set_xticks([])
        ax.tick_params(axis="y", labelsize=9)
        ax.set_xlabel(group["switch"]["cases"] + " cases", fontsize=10, labelpad=8)
    fig.legend(
        bars,
        ["Gaussian", "Cauchy", "Dynamic Covariance Scaling", "Switchable Constraints"],
        loc="lower center",
        ncol=4,
        frameon=False,
        bbox_to_anchor=(0.5, 0.01),
    )
    fig.savefig(out / "robust-transfer.png", dpi=150)
    plt.close(fig)

    table = rows(folder / "yaw.csv")
    fig, ax = plt.subplots(figsize=(9, 4.6))
    fig.subplots_adjust(top=0.74, bottom=0.18, left=0.1, right=0.95)
    fig.text(0.056, 0.89, "A better average can hide a worse failure", fontsize=18, weight="bold")
    fig.text(0.056, 0.80, "KITTI 06    /    Switchable Constraints    /    32 faults of 2 m per setting")
    scales = [1.0, 0.5, 0.25, 0.1]
    for i, scale in enumerate(scales):
        group = [r for r in table if float(r["yaw_scale"]) == scale and r["edge"] != "clean"]
        y = [float(r["ate_rmse_m"]) for r in group]
        worst = next(float(r["ate_rmse_m"]) for r in group if r["edge"] == "4-87" and r["angle_deg"] == "270")
        other = y.copy()
        other.remove(worst)
        ax.scatter(
            i + np.linspace(-0.16, 0.16, len(other)),
            sorted(other),
            color=COLORS[0],
            s=20,
            alpha=0.65,
            label="Other cases" if not i else None,
        )
        ax.scatter(i - 0.045, np.mean(y), marker="D", color=COLORS[2], s=72, label="Mean" if not i else None)
        ax.scatter(i + 0.045, worst, color=COLORS[1], s=84, label="Edge 4–87 at 270°" if not i else None)
        ax.annotate(
            f"{worst:.2f}", (i + 0.045, worst), xytext=(9, 5), textcoords="offset points", weight="bold"
        )
    ax.set_xticks(range(4), ["0.030", "0.015", "0.0075", "0.003"])
    ax.set_xlabel("Assumed yaw standard deviation per odometry edge (rad)", labelpad=10)
    ax.set_ylabel("ATE RMSE (m)")
    ax.set_ylim(0.2, 1.24)
    ax.set_axisbelow(True)
    ax.grid(axis="y", color="#dce6ed")
    ax.legend(loc="upper right", frameon=True, facecolor="white", edgecolor="none", fontsize=10)
    fig.savefig(out / "yaw-sensitivity.png", dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    plot()
