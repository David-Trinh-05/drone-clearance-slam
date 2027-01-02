"""Plot decision age and the number of later frames already due at each response."""

import matplotlib.pyplot as plt
import numpy as np

from slam.ros_latency import ROOT, load

INK, MUTED, TEAL, BLUE, RUST = "#142f47", "#486581", "#00786a", "#3568ac", "#b44716"


def panel(ax, title, caption, units):
    ax.set_title(title, loc="left", pad=28, fontsize=15, color=INK, weight="bold")
    ax.text(0, 1.055, caption, transform=ax.transAxes, color=MUTED, fontsize=10)
    ax.tick_params(colors=MUTED, length=0, pad=6)
    ax.set_ylabel(units, color=MUTED)
    ax.grid(axis="y", color="#dbe5eb", lw=0.8)
    ax.set_axisbelow(True)
    for spine in ax.spines.values():
        spine.set_visible(False)


def main():
    base = load(ROOT, "x1")
    fig, (latency, queue) = plt.subplots(1, 2, figsize=(13, 4.9))
    fig.subplots_adjust(left=0.065, right=0.98, wspace=0.23, bottom=0.20, top=0.78)
    panel(latency, "When is a decision available?", "205 loop proposals at recorded speed", "Seconds")
    x = np.arange(len(base["age_ms"]))
    order = np.argsort(base["age_ms"])
    window = base["window_ms"][order] / 1000
    age = base["age_ms"][order] / 1000
    latency.fill_between(x, 0, window, label="Wait for two keyframes", color=TEAL)
    latency.fill_between(x, window, age, label="From release to reply", color=RUST)
    latency.set(
        xlim=(0, x[-1]), ylim=(0, max(age) * 1.08), xlabel="Proposal rank by decision age (short to long)"
    )
    latency.legend(loc="upper left", frameon=False, labelcolor=INK)
    panel(
        queue,
        "Can the client keep up?",
        "331 keyframes per run, same recorded sequence",
        "Later frames already due",
    )
    for rate, color in [(8, RUST), (4, BLUE), (1, TEAL)]:
        backlog = load(ROOT, f"x{rate}")["backlog"]
        queue.step(
            np.arange(len(backlog)),
            backlog,
            where="mid",
            color=color,
            lw=1.9,
            label=f"{rate}×  ·  peak {max(backlog)}",
        )
    queue.set(xlim=(0, len(backlog) - 1), xlabel="Keyframe index at response")
    queue.legend(loc="upper left", frameon=False, labelcolor=INK)
    fig.text(
        0.065,
        0.037,
        "NTU VIRAL  /  SBS 01     •     ROS 2 Jazzy     •     Scheduled playback with saved odometry     •     One local pass per speed",
        color=MUTED,
        fontsize=10,
    )
    fig.savefig("media/decision-age.png", dpi=160)


if __name__ == "__main__":
    main()
