"""Generate the comparison figures in the repository landing page."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def replay_plot(report, destination):
    field = "ate_rmse_m"
    regimes = ("Recorded odometry", "Injected drift")
    raw = [100*report[key]["odometry"][field] for key in ("recorded", "drift")]
    corrected = [100*report[key]["optimized"][field] for key in ("recorded", "drift")]
    fig, ax = plt.subplots(figsize=(8.2,3.5), layout="constrained")
    center = np.arange(2)
    for values, dx, color, label in ((raw,-.17,"#365fa5","FAST-LIO2"),
                                     (corrected,.17,"#138568","Pose graph")):
        bars = ax.bar(center+dx,values,.32,color=color,label=label)
        ax.bar_label(bars, fmt="%.1f", padding=4)
    ax.set_xticks(center, regimes)
    ax.set_ylabel("SE(3)-aligned ATE RMSE (cm)")
    ax.set_ylim(0, max(raw+corrected)*1.22)
    ax.set_title("Real Ouster + IMU replay · NTU VIRAL eee_03", loc="left", weight="semibold")
    ax.legend(frameon=False, loc="upper left")
    ax.grid(axis="y", color="#dce4eb")
    ax.set_axisbelow(True)
    for edge in ("top","right"):
        ax.spines[edge].set_visible(False)
    fig.savefig(destination, dpi=170, facecolor="white")
    plt.close(fig)


def timing_plot(report, destination):
    categories = ("elapsed_ms", "map_integration_ms", "setpoint_rpc_ms", "scan_reception_to_dispatch_ms")
    names = ("Plan & body check", "Voxel integration", "MAVSDK RPC", "Scan callback → dispatch")
    fig, ax = plt.subplots(figsize=(8.2,3.7), layout="constrained")
    y = np.arange(len(categories))
    for trial, offset, color, label in (("nominal",-.13,"#365fa5","Nominal"),
                                        ("loaded",.13,"#ae492f","Competing CPU load")):
        stats = report[trial]["metrics_ms"]
        p50 = np.array([stats[name]["p50"] for name in categories])
        p95 = np.array([stats[name]["p95"] for name in categories])
        ax.hlines(y + offset, p50, p95, color=color, lw=2.4)
        ax.scatter(p50, y+offset, color=color, s=21, marker="o")
        ax.scatter(p95, y+offset, color=color, s=32, marker="D", label=label)
    ax.set_yticks(y, names)
    ax.set_xscale("log")
    ax.invert_yaxis()
    ax.grid(axis="x", color="#e1e6ec", which="both")
    ax.set_xlabel("Wall-clock milliseconds from p50 (circle) to p95 (diamond)")
    ax.set_title("PX4 SITL · Runtime profile at the control boundary", loc="left", weight="semibold")
    ax.legend(loc="upper right", frameon=False)
    for edge in ("top","right"):
        ax.spines[edge].set_visible(False)
    fig.savefig(destination, dpi=170, facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reports", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    replay_plot(json.loads((args.reports/"replay-profile.json").read_text()), args.output/"ntu-replay.png")
    if (args.reports/"flight-profile.json").exists():
        timing_plot(json.loads((args.reports/"flight-profile.json").read_text()), args.output/"latency.png")
