"""Plot the primary RMSE comparison and when the first vertical update arrived."""

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D

from slam.adaptive_front import ARCHIVE
from slam.cross_data import ADAPTIVE_TEST, EVALUATION
from slam.robust_report import rows

INK = "#17344b"
FIXED = "#b34b25"
ADAPTIVE = "#006d64"
MUTED = "#526c82"


def render(folder=ARCHIVE, names=EVALUATION, path=Path("media/adaptive.png")):
    data = {(r["name"], r["case"], r["policy"]): r for r in rows(folder / "scores.csv")}
    fig = plt.figure(figsize=(11, 7.3), facecolor="white")

    def label(x, y, text, size=11, color=INK, bold=False, **kwargs):
        fig.text(x, y, text, color=color, fontsize=size, weight="bold" if bold else "normal", **kwargs)

    label(0.055, 0.936, "How much vertical drift can the graph correct?", 20, bold=True)
    label(
        0.055,
        0.889,
        "NTU VIRAL   /   +50 cm synthetic height drift   •   Same scan matches and correction limits",
        12,
        MUTED,
    )
    label(0.18, 0.813, "Position RMSE  (cm)", 13, bold=True)
    label(0.60, 0.813, "First vertical insertion  (s)", 13, bold=True)
    handles = [
        Line2D([], [], marker=m, color=c, lw=0, ms=8, label=title)
        for m, c, title in (
            ("s", FIXED, "8 cm, both votes checked"),
            ("o", ADAPTIVE, "Adaptive check and weighted height"),
        )
    ]
    fig.legend(
        handles=handles,
        ncol=2,
        loc="center",
        bbox_to_anchor=(0.5, 0.394),
        frameon=False,
        labelcolor=INK,
        fontsize=11,
    )
    for x, metric, factor in ((0.18, "rmse_m", 100), (0.60, "first_z_s", 1)):
        ax = fig.add_axes([x, 0.475, 0.275, 0.302])
        ax.spines[:].set_visible(False)
        ax.tick_params(length=0, pad=6, labelcolor=MUTED, labelsize=10)
        ax.set_yticks([])
        ax.set_ylim(len(names) - 0.5, -0.5)
        ax.grid(axis="x", color="#e0e9ee")
        ax.set_axisbelow(True)
        points = []
        for i, n in enumerate(names):
            values = [data[n, "vertical", p][metric] for p in ("verified", "adaptive")]
            a, b = [float(v) * factor if v != "" else np.nan for v in values]
            points.extend([v for v in (a, b) if np.isfinite(v)])
            if n == ADAPTIVE_TEST:
                ax.axhspan(i - 0.45, i + 0.45, facecolor="#e6f4f0", zorder=0)
            if metric == "rmse_m":
                ax.text(
                    -0.09,
                    i,
                    n + ("  *" if n == ADAPTIVE_TEST else ""),
                    transform=ax.get_yaxis_transform(),
                    va="center",
                    ha="right",
                    color=INK,
                    weight="bold",
                )
            ax.plot([a, b], [i, i], color="#98a9b7", lw=2.5)
            ax.scatter(a, i, marker="s", s=76, color=FIXED, zorder=3)
            ax.scatter(b, i, marker="o", s=40, color=ADAPTIVE, edgecolor="white", zorder=4)
            fmt = ".2f" if metric == "rmse_m" else ".0f"
            text = " / ".join(format(v, fmt) if np.isfinite(v) else "—" for v in (a, b))
            ax.text(1.045, i, text, transform=ax.get_yaxis_transform(), va="center", color=INK, fontsize=9.5)
        if points:
            lo, hi = min(points), max(points)
            pad = max(0.1, (hi - lo) * 0.07)
            ax.set_xlim(lo - pad, hi + pad)
            ax.locator_params(axis="x", nbins=5)
    label(0.055, 0.31, "Original recording and downward drift", 14, bold=True)
    label(
        0.055,
        0.258,
        "Each pair shows the fixed rule followed by the adaptive method. Lower RMSE is better.",
        10.5,
        MUTED,
    )
    for k, n in enumerate(names):
        x = 0.245 + k * 0.149
        label(x, 0.201, n + ("  *" if n == ADAPTIVE_TEST else ""), 11, INK, True)
        for y, case in ((0.155, "recorded"), (0.114, "down")):
            vals = [float(data[n, case, p]["rmse_m"]) * 100 for p in ("verified", "adaptive")]
            label(x, y, " / ".join(f"{v:.2f}" for v in vals), 10, INK)
    label(0.055, 0.155, "Recorded (cm)", 10, MUTED, True)
    label(0.055, 0.114, "−50 cm drift (cm)", 10, MUTED, True)
    label(
        0.055,
        0.05,
        "* Held-out flight. Times are relative to the first keyframe.   •   NTU VIRAL, Nguyen et al.   •   CC BY-NC-SA 4.0",
        9,
        MUTED,
    )
    fig.savefig(path, dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    render()
