"""Draw the KITTI 07 counterexample from archived measurements only."""

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from slam.robust_report import rows
from slam.yaw_model import ARCHIVE

INK = "#173248"
MUTED = "#536b7d"
TEAL = "#087B76"
RUST = "#C64A1C"
PAPER = "#F6F9FB"


def plot(folder=ARCHIVE, image=Path("media/yaw-calibration.png")):
    data = [
        r
        for r in rows(folder / "kitti07.csv")
        if r["kernel"] == "switch" and r["drift"] == "0" and r["model"] == "motion"
    ]
    control = float(next(r["ate_rmse_m"] for r in data if r["edge"] == "clean"))
    faults = sorted((r for r in data if r["bias_m"] == "2.0"), key=lambda r: int(r["angle_deg"]))
    values = np.array([float(r["ate_rmse_m"]) for r in faults])
    worst = faults[int(np.argmax(values))]
    audit = next(
        r
        for r in rows(folder / "failure.csv")
        if r["bias_m"] == "2.0" and r["angle_deg"] == worst["angle_deg"]
    )
    plt.rcParams.update(
        {
            "font.size": 11,
            "axes.spines.top": False,
            "axes.spines.left": False,
            "axes.spines.right": False,
            "axes.spines.bottom": False,
            "text.color": INK,
            "xtick.color": MUTED,
            "ytick.color": MUTED,
            "xtick.major.size": 0,
            "ytick.major.size": 0,
        }
    )
    fig = plt.figure(figsize=(12, 5.4), facecolor=PAPER)
    fig.text(
        0.045,
        0.91,
        f"Why a bad loop kept {float(worst['weight']):.1%} of its weight",
        fontsize=21,
        weight="bold",
    )
    fig.text(
        0.045,
        0.84,
        "KITTI 07    /    Edge 2–107    /    Switchable constraints    /    Motion-dependent yaw noise",
        color=MUTED,
        fontsize=12,
    )
    fig.text(0.045, 0.72, "Trajectory RMSE for each 2 m bias", weight="bold", fontsize=13)
    fig.text(0.64, 0.72, "Cost at the worst bearing", weight="bold", fontsize=13)
    ax = fig.add_axes([0.088, 0.235, 0.46, 0.43], facecolor=PAPER)
    x = np.arange(len(values))
    ax.set_axisbelow(True)
    ax.grid(axis="y", color="#DCE5EC")
    ax.axhline(control, ls="--", lw=1.4, color=MUTED)
    ax.vlines(x, control, values, color="#9CB7BD", lw=2)
    ax.scatter(x, values, color=TEAL, s=63, zorder=3)
    ax.scatter(values.argmax(), values.max(), s=100, color=RUST, zorder=4)
    ax.text(
        values.argmax(),
        values.max() + 0.05,
        f"{values.max():.3f} m",
        color=RUST,
        weight="bold",
        ha="center",
        fontsize=10,
    )
    ax.set_ylim(0.18, 0.96)
    ax.set_yticks([0.4, 0.6, 0.8], ["0.4 m", "0.6 m", "0.8 m"])
    ax.set_xticks(x, [r["angle_deg"] + "°" for r in faults])
    ax.text(-0.25, control - 0.08, f"Unmodified loop    {control:.3f} m", color=MUTED, fontsize=10)
    cost = fig.add_axes([0.64, 0.28, 0.30, 0.33], facecolor=PAPER)
    cost.set_xlim(0, 9.25)
    cost.set_ylim(-0.1, 2)
    cost.set_axis_off()
    for y, key, value, color in [
        (1.22, "Fit poses and switch", float(audit["total"]), TEAL),
        (0.12, "Force the switch to zero", 8.0, MUTED),
    ]:
        cost.text(0, y + 0.34, key, fontsize=11)
        cost.barh(y, value, height=0.27, color=color)
        cost.text(value + 0.2, y, f"{value:.2f}", va="center", weight="bold")
    fig.text(0.64, 0.21, "Lower cost is preferred by the solver.", fontsize=10.5, color=MUTED)
    fig.text(
        0.045,
        0.075,
        f"At {worst['angle_deg']}°, the largest node shift was {float(audit['peak_shift_m']):.2f} m relative to the unmodified graph.",
        fontsize=12,
        weight="bold",
    )
    fig.savefig(image, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    plot()
