"""Ground truth of the two 3D paths, for the method chapter.

The 3D counterpart of plot_ground_truth_paths.py. Reads truth.csv of the 3D
comparison runs and draws, for the four-corner test and the figure-eight side
by side, the true path in 3D over the whole run (straights and arcs in the same
colours as the 2D figure), the depth and the pitch. The roll of the coordinated
turns stays within about 1.2 deg at 2 m/s, so it is left to the caption.

Usage: python3 scripts/plot_ground_truth_paths_3d.py [output.pdf]
"""

import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mpl_toolkits
import numpy as np
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from matplotlib.ticker import FuncFormatter

# an older system-wide mpl_toolkits can shadow the one that ships with the installed
# matplotlib, so the 3-D axes are taken from next to matplotlib itself
mpl_toolkits.__path__ = [str(Path(matplotlib.__file__).parent.parent / "mpl_toolkits")]
from matplotlib.projections import register_projection  # noqa: E402
from mpl_toolkits.mplot3d import Axes3D  # noqa: E402

register_projection(Axes3D)

ROOT = Path(__file__).resolve().parents[1]
CASE = ROOT / "results/INS3D/exaggerated_poor_initialization/comparison"
RUNS = {"Four-corner test": CASE / "rounded_rectangle", "Figure-eight": CASE / "figure_eight"}
DEFAULT_OUTPUT = ROOT.parent / "docs/possible_results/3d_ins/ins3d_ground_truth_paths.pdf"

STRAIGHT = "#3d3d3a"
ARC = "#2a78d6"
GRID = "#8a8984"
DENIED = "#EFEBE3"
DT = 0.01
TURNING = 1e-3  # yaw rate above this counts as an arc [rad/s]
DENIED_WINDOW = (45.0, 255.0)  # GNSS outage, the vehicle is submerged in it [s]


def load_truth(case_dir):
    """Position in NED, and yaw and pitch from the attitude quaternion [w, x, y, z]."""
    table = np.loadtxt(case_dir / "data/truth.csv", delimiter=",", skiprows=1)
    position = table[:, 1:4]
    w, x, y, z = table[:, 7:11].T
    yaw = np.unwrap(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    pitch = np.arcsin(np.clip(2 * (w * y - x * z), -1, 1))
    return position, yaw, pitch


def draw_path(axis, position, arc, depth_label=True):
    """East to the right, north into the page and depth downwards, one line per
    run of straight or arc steps so the colours switch cleanly."""
    p = np.column_stack([position[:, 1], position[:, 0], -position[:, 2]])
    edges = np.flatnonzero(np.diff(arc.astype(int))) + 1
    for lo, hi in zip(np.r_[0, edges], np.r_[edges, len(p) - 1]):
        axis.plot(*p[lo:hi + 1].T, color=ARC if arc[lo] else STRAIGHT, linewidth=1.6)
    axis.scatter(*p[0], s=26, color=STRAIGHT, depthshade=False, zorder=5)

    low, high = p.min(axis=0), p.max(axis=0)
    axis.set_xlim(low[0] - 4, high[0] + 4)
    axis.set_ylim(low[1] - 4, high[1] + 4)
    axis.set_zlim(low[2] - 1, 1)
    axis.set_xticks(np.arange(-80, 81, 20))
    axis.set_yticks(np.arange(-80, 81, 20))
    axis.set_zticks(np.arange(0, -17, -4))
    every_40 = FuncFormatter(lambda v, _: f"{v:g}" if round(v) % 40 == 0 else "")
    axis.xaxis.set_major_formatter(every_40)
    axis.yaxis.set_major_formatter(every_40)
    axis.zaxis.set_major_formatter(FuncFormatter(lambda v, _: f"{-v + 0.0:g}"))
    axis.set_xlabel("east [m]", labelpad=-4)
    axis.set_ylabel("north [m]", labelpad=-4)
    axis.set_zlabel("depth [m]" if depth_label else "", labelpad=-6)
    axis.tick_params(pad=-2, labelsize=8)
    axis.view_init(elev=22, azim=-58)
    axis.set_xlim(low[0] - 4, high[0] + 4)  # the ticks above widen the limits again
    axis.set_ylim(low[1] - 4, high[1] + 4)
    axis.set_box_aspect((np.ptp(p[:, 0]) + 8, np.ptp(p[:, 1]) + 8, 2.6 * (np.ptp(p[:, 2]) + 2)),
                        zoom=0.88)
    axis.patch.set_alpha(0)
    for pane in (axis.xaxis.pane, axis.yaxis.pane, axis.zaxis.pane):
        pane.set_facecolor("#F6F4EF")
        pane.set_edgecolor("#D9D6CF")
        pane.set_linewidth(0.6)
    for a in (axis.xaxis, axis.yaxis, axis.zaxis):
        a._axinfo["grid"].update(color="#DEDAD2", linewidth=0.5, linestyle="-")


def draw_time(axis, t, values, ylabel, invert=False):
    axis.axvspan(*DENIED_WINDOW, color=DENIED, linewidth=0, zorder=0)
    axis.plot(t, values, color=STRAIGHT, linewidth=1.3)
    axis.set_xlim(0, t[-1])
    axis.set_ylabel(ylabel)
    axis.grid(color=GRID, alpha=0.2, linewidth=0.6)
    if invert:
        axis.invert_yaxis()


def main():
    output = Path(sys.argv[1]) if len(sys.argv) > 1 else DEFAULT_OUTPUT
    # drawn at the printed size, about 15 cm wide, so the text keeps its size
    plt.rcParams.update({"font.size": 9, "axes.titlesize": 10, "pdf.fonttype": 42,
                         "axes.spines.top": False, "axes.spines.right": False})
    figure = plt.figure(figsize=(5.9, 6.6))
    # the 3-D panels are placed by hand, a gridspec leaves wide margins around them
    grid = figure.add_gridspec(2, 2, hspace=0.12, wspace=0.42, top=0.42, bottom=0.13)
    for column, (title, case_dir) in enumerate(RUNS.items()):
        position, yaw, pitch = load_truth(case_dir)
        t = np.arange(len(position)) * DT
        arc = np.abs(np.gradient(yaw, DT)) > TURNING

        # the depth axis is drawn on the right, so only the right panel labels it
        path = figure.add_axes([0.47 * column - 0.03, 0.45, 0.52, 0.55], projection="3d")
        draw_path(path, position, arc, depth_label=column == 1)
        path.text2D(0.5, 0.97, title, transform=path.transAxes, ha="center", fontsize=10)

        depth = figure.add_subplot(grid[0, column])
        draw_time(depth, t, position[:, 2], "depth [m]", invert=True)
        depth.tick_params(labelbottom=False)
        pitch_axis = figure.add_subplot(grid[1, column], sharex=depth)
        draw_time(pitch_axis, t, np.degrees(pitch), "pitch [deg]")
        pitch_axis.axhline(0, color=GRID, linewidth=0.6)
        pitch_axis.set_xlabel("time [s]")

        print(f"{title}: depth {position[:, 2].min():.1f} to {position[:, 2].max():.1f} m, "
              f"pitch {np.degrees(pitch).min():.1f} to {np.degrees(pitch).max():.1f} deg")
    figure.legend(handles=[Line2D([], [], color=STRAIGHT, lw=2, label="straight"),
                           Line2D([], [], color=ARC, lw=2, label="arc"),
                           Patch(color=DENIED, label="submerged, no GNSS")],
                  loc="lower center", frameon=False, fontsize=10, ncol=3,
                  bbox_to_anchor=(0.5, -0.01))
    output.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(output, bbox_inches="tight")
    figure.savefig(output.with_suffix(".png"), bbox_inches="tight", dpi=200)
    print(f"wrote {output}")


if __name__ == "__main__":
    main()
