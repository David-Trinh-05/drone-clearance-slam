"""Render the failure and the cost of requiring two verified height votes."""

from pathlib import Path

import matplotlib.pyplot as plt

from slam.cross_data import ALL_FLIGHTS, VALIDATION
from slam.height_front import ARCHIVE
from slam.robust_report import rows

INK = "#17344b"
OLD = "#b24522"
NEW = "#007468"
GREY = "#5b7086"


def render(folder=ARCHIVE, names=ALL_FLIGHTS, path=Path("media/height.png")):
    data = {(r["name"], r["case"], r["policy"]): r for r in rows(folder / "scores.csv")}
    fig = plt.figure(figsize=(11.2, 7.5), facecolor="white")

    def label(x, y, s, size=11, color=INK, bold=False, **kwargs):
        fig.text(x, y, s, color=color, fontsize=size, weight="bold" if bold else "normal", **kwargs)

    label(0.055, 0.94, "Can unused LiDAR returns catch a bad height estimate?", 20, bold=True)
    label(
        0.055,
        0.892,
        "NYA 01   /   Original recording     •     Relative height between two scans, in centimetres",
        12,
        GREY,
    )
    a = fig.add_axes([0.205, 0.686, 0.575, 0.164])
    a.set_xlim(-108, -58)
    a.set_ylim(-0.48, 2.48)
    a.set_yticks([2, 1, 0], ["123–213   peer", "140–219", "144–221"])
    a.spines[:].set_visible(False)
    a.tick_params(length=0, pad=9, labelcolor=INK, labelsize=11)
    a.grid(axis="x", color="#e3e9ef", zorder=0)
    a.set_axisbelow(True)
    records = [
        r for r in rows(folder / "diagnosis.csv") if float(r["seed_z"]) == 0 and int(r["reciprocal"]) == 0
    ]
    for y, r in zip([2, 1, 0], records, strict=True):
        v, z, ref = [100 * float(r[k]) for k in ("vote_z", "icp_z", "proxy_z")]
        a.hlines(y, v - 8, v + 8, lw=12, color="#d3eee8")
        a.plot(ref, y, marker="|", linestyle="none", ms=18, mew=2.3, color=INK, label="Leica proxy" if y == 2 else None)
        a.plot(v, y, "o", ms=9, color=NEW, label="Reserved returns" if y == 2 else None)
        a.plot(z, y, "D", ms=8, color=OLD, label="ICP" if y == 2 else None)
        a.text(
            -55,
            y,
            f"{abs(v - z):.1f} cm gap",
            ha="left",
            va="center",
            color=OLD,
            weight="bold",
            fontsize=11,
            clip_on=False,
        )
    a.legend(
        loc="upper left", bbox_to_anchor=(-0.27, -0.25), frameon=False, ncol=3, fontsize=10, labelcolor=INK
    )
    label(0.60, 0.602, "Green band shows the ±8 cm tolerance.", 10, GREY)
    label(0.055, 0.518, "Position RMSE in replay", 16, bold=True)
    label(
        0.055,
        0.474,
        "Each cell compares the horizontal baseline, the old altitude rule and the new check. Lower is better.",
        11,
        GREY,
    )
    columns = (("recorded", "Original"), ("vertical", "+50 cm drift"), ("down", "−50 cm drift"))
    for x, (case, title) in zip((0.27, 0.515, 0.76), columns, strict=True):
        label(x, 0.407, title, 12, bold=True)
        for i, n in enumerate(names):
            y = 0.35 - i * 0.066
            if x == 0.27:
                label(0.056, y, n, 12, bold=True)
                if n == VALIDATION:
                    label(0.15, y, "NEW", 9, NEW, True)
            for k, (p, color) in enumerate(zip(("pair", "full", "verified"), (GREY, OLD, NEW), strict=True)):
                val = float(data[n, case, p]["rmse_m"]) * 100
                label(x + 0.073 * k, y, f"{val:.2f}", 11, color, p == "verified", family="DejaVu Sans Mono")
    for x, s, c in (
        (0.055, "Baseline", GREY),
        (0.175, "Altitude rule", OLD),
        (0.33, "Both votes checked", NEW),
    ):
        label(x, 0.078, s, 10, c, True)
    label(0.59, 0.078, "Aligned 3D position error in centimetres", 10, GREY)
    label(
        0.055,
        0.025,
        "NTU VIRAL  /  Nguyen et al.  •  CC BY-NC-SA 4.0  •  Derived from recorded sweeps and synthetic graph perturbations",
        9,
        GREY,
    )
    fig.savefig(path, dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    render()
