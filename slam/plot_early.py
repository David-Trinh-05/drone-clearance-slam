"""Plot paired query-to-reply latency and insertion outcomes on SBS 01."""

import matplotlib.pyplot as plt
import numpy as np

from slam.early_report import ROOT
from slam.robust_report import rows

INK, MUTED = "#152f46", "#52697a"
COLORS = {"fixed": "#456a89", "past": "#a6491a", "strict": "#8363a6", "adaptive": "#00796c"}


def main():
    timing = rows(ROOT / "timing.csv")
    pairs = rows(ROOT / "pairs.csv")
    scores = [r for r in rows(ROOT / "scores.csv") if r["case"] == "vertical"]
    fig, (a, b) = plt.subplots(1, 2, figsize=(13, 4.9))
    fig.subplots_adjust(left=0.064, right=0.97, bottom=0.2, top=0.78, wspace=0.25)
    for ax, title, note in [
        (
            a,
            "Time to a loop decision",
            f"SBS 01 at 1×   /   {timing[0]['matched_all']} pairs common to all policies",
        ),
        (b, "What changes in the graph?", "Same clouds with a 50 cm vertical odometry ramp"),
    ]:
        ax.set_title(title, loc="left", fontsize=15, color=INK, weight="bold", pad=28)
        ax.text(0, 1.055, note, transform=ax.transAxes, color=MUTED, fontsize=10)
        ax.grid(axis="x", color="#dce6eb", lw=0.8)
        ax.set_axisbelow(True)
        ax.tick_params(colors=MUTED, length=0, pad=6)
        for spine in ax.spines.values():
            spine.set_visible(False)
    for row in timing:
        mode = row["policy"]
        ages = sorted(float(p["age_ms"]) / 1000 for p in pairs if p["policy"] == mode and int(p["common"]))
        a.step(
            ages,
            np.arange(1, len(ages) + 1) * 100 / len(ages),
            where="post",
            lw=2.3,
            color=COLORS[mode],
            label=f"{mode.title()}   {float(row['matched_p95_ms']) / 1000:.2f} s",
        )
        a.scatter(np.percentile(ages, 95), 95, color=COLORS[mode], s=35, zorder=4)
    a.set(
        xlim=(0, None),
        ylim=(0, 104),
        yticks=[0, 25, 50, 75, 95],
        ylabel="Decisions returned (%)",
        xlabel="Time from scheduled query (s)",
    )
    a.axhline(95, ls="--", lw=0.8, color=MUTED)
    a.legend(title="P95", loc="lower right", framealpha=0.95, edgecolor="none", fontsize=9)
    for i, r in enumerate(scores):
        value = 100 * float(r["rmse_m"])
        b.barh(i, value, color=COLORS[r["policy"]], height=0.54)
        b.text(
            value + 0.22,
            i,
            f"{value:.2f} cm   ·   {r['inserted']} loops",
            va="center",
            color=INK,
            fontsize=10,
        )
    b.set_yticks(range(4), [r["policy"].title() for r in scores])
    b.invert_yaxis()
    b.set(
        xlim=(0, max(float(r["rmse_m"]) * 158 for r in scores)),
        xlabel="Position RMSE after rigid alignment (cm)",
    )
    fig.text(
        0.064,
        0.032,
        "NTU VIRAL   /   ROS 2 Jazzy   ·   One local run per policy and condition   ·   Timings use recorded odometry. Accuracy uses injected drift.",
        color=MUTED,
        fontsize=10,
    )
    fig.savefig("media/early-release.png", dpi=160)


if __name__ == "__main__":
    main()
