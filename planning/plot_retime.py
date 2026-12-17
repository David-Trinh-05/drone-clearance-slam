"""Plot the saved diagonal query and its analytically integrated speed."""
import json

import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
import numpy as np

from planning.retime import DATA, load


def main():
    record = json.loads((DATA / "retiming.json").read_text())["routes"]["diagonal"]
    points = np.array(record["points"])
    field, _, _, _ = load("wide")
    grid = field.grid
    k = grid.indices(np.array([0., 0., 1.5]))[2]
    x, y = grid.origin[:2]
    w, h = grid.resolution * np.array(grid.shape[:2])
    ink, teal, rust = "#18344c", "#007e77", "#bd4f2a"
    plt.rcParams.update({"axes.spines.top": False, "axes.spines.right": False,
                         "text.color": ink, "font.size": 10, "axes.labelcolor": ink})
    fig, (left, right) = plt.subplots(1, 2, figsize=(11, 3.8), layout="constrained",
                                    gridspec_kw={"width_ratios": [1.45, 1]})
    raster = np.where(field.occupied, 2, field.free.astype(int))
    left.imshow(raster[:, :, k].T, origin="lower", interpolation="nearest",
                extent=(x, x+w, y, y+h), cmap=ListedColormap(["#dde4e9", "white", ink]))
    left.plot(*points[[0,-1],:2].T, "--", color=rust, lw=2, label="Blocked direct path")
    left.plot(*points[:,:2].T, "o-", color=teal, lw=2.5, label="Checked route")
    left.set(xlabel="East (m)", ylabel="North (m)")
    left.legend(loc="lower center", framealpha=1, ncol=2, fontsize=9)
    left.set_title("A   |   Occupancy at 1.5 m", loc="left", weight="bold")
    t = v = a = 0.
    for i, leg in enumerate(record["motions"]):
        for dt, jerk in leg["phases"]:
            u = np.linspace(0., dt, 50)
            right.plot(t+u, v + a*u + jerk*u**2/2, color=teal, lw=2.4)
            v += a*dt + jerk*dt**2/2
            a += jerk*dt
            t += dt
        if i == 0:
            right.axvline(t, color=ink, ls=":", lw=1)
            right.annotate("Stop at turn", (t, 0), (3, 0.1), arrowprops={"arrowstyle":"->"})
    right.set(xlabel="Planned time (s)", ylabel="Speed (m/s)", ylim=(-0.02, 0.42))
    right.set_title("B   |   S-curve reference", loc="left", weight="bold")
    fig.savefig(DATA.parents[1] / "media/retiming.png", dpi=145)


if __name__ == "__main__":
    main()
