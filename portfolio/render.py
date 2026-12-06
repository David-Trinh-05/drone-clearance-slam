"""Render a video, poster and SLAM plot from an audited SITL recording."""
import argparse
import gzip
import json
from pathlib import Path
import subprocess

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FFMpegWriter
from matplotlib.patches import Rectangle
import numpy as np
from scipy.spatial.transform import Rotation

from planning.clearance import MISSION_CLEARANCE, X500_CENTERS, X500_RADII
from planning.score_body import load_trace, warehouse_reference
from slam.graph import rotate

BACKGROUND = "#101a2b"
PANEL = "#17263b"
TEXT = "#eef4fa"
MUTED = "#a6bacd"
MINT = "#55e0b8"
AMBER = "#ffc56d"
BLUE = "#7cbaff"


def style(axis):
    axis.set_facecolor(PANEL)
    axis.tick_params(colors=MUTED, labelsize=8)
    for spine in axis.spines.values():
        spine.set_color("#31475a")
    axis.grid(color="#304258", alpha=0.55)
    axis.set_axisbelow(True)


def map_cloud(graph, key):
    poses, cloud, offsets = graph[key], graph["cloud"], graph["offsets"]
    points = np.concatenate([rotate(cloud[a:b], yaw) + xyz
                             for (*xyz, yaw), a, b in zip(poses, offsets, offsets[1:])])
    point_voxels = np.unique(np.rint(points / 0.09).astype(int), axis=0) * 0.09
    return point_voxels


def setup_map(axis, world, cloud):
    style(axis)
    axis.set_aspect("equal")
    axis.set_xlim(-2.2, 12.2)
    axis.set_ylim(-3.2, 5.7)
    axis.set_xlabel("East (m)", color=MUTED)
    axis.set_ylabel("North (m)", color=MUTED)
    points = cloud[(cloud[:, 2] > 0.50) & (cloud[:, 2] < 2.6)]
    axis.scatter(*points[::2, :2].T, c=points[::2,2], cmap="Blues_r", s=1.8, alpha=0.45, zorder=0)
    for center, extent in zip(world.centers[:-1], world.half_extents[:-1]):
        axis.add_patch(Rectangle(center[:2] - extent[:2], * (2*extent[:2]),
                                 fill=False, edgecolor=MUTED, lw=0.7, zorder=1))
    axis.scatter([0, 10], [0, 0], c=[MINT, AMBER], s=42, linewidths=0, zorder=4)
    axis.text(0.12, -0.45, "Launch / return", color=MINT, fontsize=8)
    axis.text(9.95, -0.45, "Inspection", color=AMBER, fontsize=8, ha="right")


def scene(trace, plans, graph, events):
    world = warehouse_reference()
    stamp = trace[:, 0]
    second = (stamp - stamp[0]) * 1e-9
    xyz = trace[:, 1:4]
    centers = xyz[:, None, :] + np.einsum(
        "sij,bj->sbi", Rotation.from_quat(trace[:, 4:]).as_matrix(), X500_CENTERS,
    )
    distances = world.query(centers.reshape(-1, 3)).reshape(centers.shape[:2]) - X500_RADII
    clearance = distances.min(axis=1)
    stamp_plan = np.array([p.get("pose_stamp_ns", p["scan_stamp_ns"]) for p in plans])
    cloud = map_cloud(graph, "optimized")

    fig = plt.figure(figsize=(12.8, 7.2), facecolor=BACKGROUND)
    fig.text(.055,.94,"DRONE CLEARANCE SLAM", color=TEXT, size=23, weight="bold")
    fig.text(.055,.885,"PX4 SITL  /  recorded Gazebo truth, FAST-LIO2, occupancy + ESDF", color=MUTED, size=10)
    fig.text(.945,.937,"WAREHOUSE INSPECTION", ha="right", color=MINT, size=11, weight="bold")
    ax = fig.add_axes([.07,.21,.59,.61])
    setup_map(ax, world, cloud)
    ax.set_title("Final LiDAR map and flown trajectory", color=TEXT, loc="left", size=11)
    track, = ax.plot([], [], color=MINT, lw=2.4, label="Gazebo truth", zorder=5)
    path, = ax.plot([], [], color=AMBER, lw=1.2, ls="--", label="A* path", zorder=3)
    live, = ax.plot([], [], marker="o", color=TEXT, ms=7, mec=MINT, mew=2, zorder=6)
    arrow, = ax.plot([], [], "-o", color=AMBER, lw=1, ms=2, zorder=5)
    legend = ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.14), ncols=2,
                       labelcolor=TEXT, facecolor=PANEL, edgecolor="#31475a", fontsize=8)
    legend.get_frame().set_alpha(1)

    timing = fig.add_axes([.72,.46,.225,.31])
    style(timing)
    timing.set_title("Body clearance along the flight", loc="left", color=TEXT, size=10)
    timing.set_xlim(0, second[-1])
    timing.set_ylim(0, max(clearance) * 1.07)
    timing.set_xlabel("Simulation time (s)", color=MUTED, size=8)
    timing.set_ylabel("Distance (m)", color=MUTED, size=8)
    timing.plot(second[::5], clearance[::5], color="#658ea2", lw=1.2, alpha=.6)
    timing.axhline(MISSION_CLEARANCE, color=AMBER, lw=1, ls="--")
    for event in events:
        timing.axvline((event["stamp_ns"] - stamp[0]) * 1e-9, color=BLUE, alpha=.28, lw=.8)
    cursor = timing.axvline(0, color=MINT)
    point, = timing.plot([], [], "o", color=MINT, ms=4)
    hud = fig.text(.724,.395,"", color=TEXT, size=12.5, linespacing=1.55, va="top")
    fig.text(.055,.041,"Flight log replay  •  world outlines shown for evaluation  •  clearance uses the nine-sphere X500 proxy",
             color=MUTED, size=9)
    fig.text(.945,.041,"PARTIAL / HOLD decisions remain in the log", color=MUTED, size=8, ha="right")

    def update(t):
        i = min(len(second)-1, np.searchsorted(second, t))
        m = max(0, np.searchsorted(stamp_plan, stamp[i], side="right") - 1)
        plan = plans[m]
        track.set_data(*xyz[:i+1:2, :2].T)
        live.set_data([xyz[i,0]], [xyz[i,1]])
        path.set_data(*np.array(plan.get("path_enu", [plan["start_enu"]]))[:, :2].T)
        arrow.set_data([xyz[i,0], plan["target_enu"][0]], [xyz[i,1], plan["target_enu"][1]])
        cursor.set_xdata([t, t])
        point.set_data([t], [clearance[i]])
        revision = plan.get("loop_revision", 0)
        graph_note = f"{revision} published loop corrections"
        hud.set_text(f"{t:5.1f} s  ·  {plan['status'].upper()}\n"
                     f"{clearance[i]:.2f} m body clearance\n"
                     f"{graph_note}")
    return fig, second, update


def render_graph(graph, trace, events, destination):
    """Show height, optimized keyframes and registered loop edges together."""
    points = map_cloud(graph, "optimized")
    points = points[(points[:, 2] > 0.35) & (points[:, 2] < 3.8)]
    fig = plt.figure(figsize=(10.8, 6.0), facecolor=BACKGROUND)
    ax = fig.add_axes([.03,.02,.94,.86], projection="3d", facecolor=BACKGROUND)
    ax.view_init(elev=32, azim=-124)
    ax.set_box_aspect((14,9,5))
    ax.set_xlim(-2.4,12.6)
    ax.set_ylim(-3.3,5.8)
    ax.set_zlim(-0.1,3.9)
    ax.set_xlabel("East (m)", color=MUTED)
    ax.set_ylabel("North (m)", color=MUTED)
    ax.set_zlabel("Up (m)", color=MUTED)
    ax.tick_params(colors=MUTED, labelsize=8)
    for axis in (ax.xaxis,ax.yaxis,ax.zaxis):
        axis.pane.set_facecolor("#15253a")
        axis.pane.set_alpha(.82)
    ax.scatter(*points[::2].T, c=points[::2,2], cmap="winter", s=1.0, alpha=.26, depthshade=False)
    ax.plot(*trace[::5,1:4].T, color=MINT, lw=2.5, label="Flown trajectory")
    keys = graph["optimized"][:,:3]
    ax.scatter(*keys.T, c=TEXT, s=6, alpha=.7, label=f"{len(keys)} optimized keyframes")
    shown = False
    for edge in events:
        a, b = keys[[edge["anchor"],edge["keyframe"]]]
        ax.plot(*np.stack((a,b)).T, color=AMBER, lw=2.8,
                label="Verified loop edge" if not shown else None)
        ax.scatter(*a, c=AMBER, s=25, depthshade=False)
        shown = True
    ax.legend(loc="upper right", fontsize=9, facecolor=PANEL, labelcolor=TEXT, framealpha=1)
    fig.text(.06,.93,"Warehouse LiDAR reconstruction", color=TEXT, size=19, weight="bold")
    fig.text(.06,.882,"Recorded PX4 SITL keyframes after pose-graph optimization", color=MUTED, size=10)
    fig.savefig(destination, dpi=140, facecolor=BACKGROUND)
    plt.close(fig)


def render(directory, label, output, seconds_per_video=4.0):
    trace = load_trace(directory / f"{label}-truth-pose.json.gz")
    with gzip.open(directory / f"{label}-plan.jsonl.gz","rt") as f:
        plans = [row for line in f if "status" in (row := json.loads(line))]
    graph = np.load(directory / f"{label}-pose-graph.npz")
    with gzip.open(directory / f"{label}-loop-report.json.gz","rt") as f:
        events = [e for e in json.load(f)["candidates"] if e["result"] == "accepted"]
    output.mkdir(parents=True, exist_ok=True)
    render_graph(graph, trace, events, output / "warehouse-map.png")
    fig, time, update = scene(trace, plans, graph, events)
    update(time[-1] * 0.75)
    fig.savefig(output / "warehouse-replay.png", dpi=125, facecolor=BACKGROUND)
    fps = 20
    video = output / "warehouse-replay.mp4"
    writer = FFMpegWriter(fps=fps, codec="libx264",
                          extra_args=["-pix_fmt","yuv420p","-movflags","+faststart","-crf","22"])
    with writer.saving(fig, video, dpi=100):
        for t in np.arange(0,time[-1],seconds_per_video/fps):
            update(t)
            writer.grab_frame(facecolor=BACKGROUND)
        update(time[-1])
        for _ in range(2 * fps):
            writer.grab_frame(facecolor=BACKGROUND)
    plt.close(fig)
    clip_start = max(0, min(20, time[-1] / seconds_per_video - 6))
    subprocess.run([
        "ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-ss", str(clip_start),
        "-t", "6", "-i", str(video),
        "-vf", "fps=8,scale=768:-1:flags=lanczos,split[a][b];[a]palettegen[p];[b][p]paletteuse=dither=sierra2_4a",
        "-loop", "0", str(output / "warehouse-preview.gif"),
    ], check=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reports", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--label", default="nominal")
    args = parser.parse_args()
    render(args.reports, args.label, args.output)
