"""Compare similar polar signatures with independently measured map separation."""

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import LinearSegmentedColormap

from slam.place_data import ARCHIVE
from slam.robust_report import rows

INK, TEAL, RUST = "#112f46", "#00766d", "#b74217"


def main():
    cmap = LinearSegmentedColormap.from_list("height", [INK, "#126681", "#1fb3a4", "#f6cd58", "#fff6c8"])
    plt.rcParams.update({"text.color": INK, "font.size": 11})
    fig = plt.figure(figsize=(12, 7))
    fig.text(0.04, 0.925, "A higher similarity score can pick the wrong street", fontsize=21, weight="bold")
    fig.text(
        0.04,
        0.863,
        "KITTI LiDAR    /    Circularly aligned height images    /    Reference positions used only for scoring",
    )
    records = rows(ARCHIVE / "queries.csv")
    for row, (n, j) in enumerate([("08", 145), ("00", 156)]):
        match = next(
            r for r in records if r["route"] == n and r["method"] == "context" and int(r["query"]) == j
        )
        i = int(match["best"])
        angle = float(match["yaw_deg"])
        distance = float(match["distance_m"])
        correct = int(match["first_hit"]) == 1
        color = TEAL if correct else RUST
        with np.load(ARCHIVE / f"{n}-features.npz") as f:
            a, b = f["images"][[i, j]]
        b = np.roll(b, int(angle / 6), axis=1)
        with np.load(ARCHIVE / f"{n}-reference.npz") as f:
            xy = f["xyz"][: j + 1, :2]
        bottom = 0.5 - row * 0.385
        fig.text(0.04, bottom + 0.24, f"KITTI {n}  /  {i}–{j}", size=13, weight="bold")
        fig.text(0.04, bottom + 0.175, f"Score  {float(match['score']):.3f}", size=14)
        fig.text(0.04, bottom + 0.115, f"{distance:.2f} m apart", size=14, weight="bold", color=color)
        fig.text(0.04, bottom + 0.062, "Correct place" if correct else "Wrong place", size=12, color=color)
        for col, (pts, title) in enumerate([(a, "Historical scan"), (b, f"Query rotated {angle:+.0f}°")]):
            ax = fig.add_axes([0.226 + col * 0.274, bottom + 0.051, 0.257, 0.215])
            ax.imshow(pts, origin="lower", interpolation="nearest", vmin=0, vmax=5, cmap=cmap, aspect="auto")
            ax.set_axis_off()
            ax.set_title(title, color=INK, fontsize=11)
        ax = fig.add_axes([0.777, bottom + 0.014, 0.195, 0.278])
        ax.set_aspect("equal")
        ax.plot(*xy.T, lw=2, c="#8fa6b5")
        ax.plot(*xy[[i, j]].T, lw=1.6, ls="--", c=color)
        ax.scatter(*xy[i], s=170, facecolors="white", edgecolors=color, lw=2.5, zorder=3)
        ax.scatter(*xy[j], s=40, c=INK, zorder=4)
        ax.set_axis_off()
        ax.set_title("Reference path", color=INK, fontsize=11)
    fig.text(0.04, 0.042, "Height increases from navy to yellow    •    20 rings × 60 sectors", fontsize=10)
    fig.text(0.673, 0.042, "○  Retrieved frame      ●  Query", fontsize=10)
    fig.savefig("media/place-recognition.png", dpi=155)


if __name__ == "__main__":
    main()
