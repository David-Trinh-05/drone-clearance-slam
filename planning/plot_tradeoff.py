"""Draw the held-out completion/violation trade-off from a benchmark report."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import PercentFormatter


def plot(report, output):
    fixed = report["fixed_sweep"]
    paired = report["fixed_match"]
    adaptive = report["calibrated"]["adaptive"]
    fig, ax = plt.subplots(figsize=(7.5, 4.3), layout="constrained")
    ax.plot([x["completion"] for x in fixed], [x["violation_rate"] for x in fixed],
            color="#365fa5", marker="o", markersize=4, label="Body-aware fixed-margin sweep")
    ax.scatter(paired["completion"], paired["violation_rate"], marker="s", s=70,
               facecolors="none", edgecolors="#143565", linewidths=1.5,
               label=f"Fixed margin selected on tuning split ({100 * paired['margin_m']:g} cm)")
    ax.scatter(adaptive["completion"], adaptive["violation_rate"], marker="D", s=65, color="#c74426",
               label="Body-aware calibrated margin", zorder=5)
    ax.set_title(f"Warehouse policy benchmark · {adaptive['missions']} held-out missions",
                 loc="left", weight="semibold")
    ax.set_xlabel("Mission completion")
    ax.set_ylabel("Clearance violations per mission")
    ax.xaxis.set_major_formatter(PercentFormatter(1.0))
    ax.yaxis.set_major_formatter(PercentFormatter(1.0))
    ax.grid(color="#dbe1e8", linewidth=0.7)
    ax.set_axisbelow(True)
    ax.legend(loc="best", frameon=True, framealpha=0.98, fontsize=8)
    fig.savefig(output, dpi=170)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("report", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    plot(json.loads(args.report.read_text()), args.output)
