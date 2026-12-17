"""Render the signed effect of loop closure for both frozen graphs."""
import csv
from pathlib import Path
import matplotlib.pyplot as plt


def main():
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.8), sharey=True)
    for ax, name in zip(axes, ("eee_03", "eee_02")):
        with (Path("results/slam/solver") / (name + ".csv")).open() as f:
            rows = list(csv.DictReader(f))
        raw = {r["drift"]: float(r["ate_rmse_m"]) for r in rows if r["method"] == "raw"}
        for scale, color in zip(("0.5", "1", "2", "4"), ("#a64921", "#116b65", "#4056ac", "#886597")):
            series = [r for r in rows if r["method"] == "batch" and r["mode"] == "yaw"
                      and r["kernel"] == "cauchy" and r["loop_sigma"] == scale]
            diff = [100*(float(r["ate_rmse_m"])-raw[r["drift"]]) for r in series]
            ax.plot([float(r["drift"]) for r in series], diff, ".-", color=color, label=scale+"× σ",
                    lw=2.6 if scale == "1" else 1.3, markersize=8)
        ax.axhline(0, color="#435568", linewidth=1, linestyle="--")
        ax.set_title(f"{name}   /   {series[0]['loops']} frozen loops", loc="left", fontsize=12)
        ax.grid(axis="y", alpha=.17)
        ax.spines[["top", "right"]].set_visible(False)
        ax.set_xlabel("Injected drift multiplier")
    axes[0].set_ylabel("Change in trajectory RMSE (cm)")
    fig.text(.055, .925, "When do the same loop constraints help?", size=16, weight="bold", color="#14344a")
    fig.text(.055, .855, "Below zero means lower error than raw odometry. Larger σ gives the loops less weight.",
             color="#44556a")
    fig.legend(*axes[0].get_legend_handles_labels(), loc="lower center", frameon=False, ncol=4)
    fig.subplots_adjust(left=.09, right=.97, bottom=.23, top=.72, wspace=.14)
    fig.savefig("media/solver-study.png", dpi=160)


if __name__ == "__main__":
    main()
