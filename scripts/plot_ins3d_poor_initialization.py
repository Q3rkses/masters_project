#!/usr/bin/env python3
"""Figures for the 3-D exaggerated poor initialization, figure-eight, all three estimator families.

usage: plot_ins3d_poor_initialization.py [--ukf <variant>] [single_run_data] [monte_carlo_summary] [summary_2d] [out_dir]

--ukf <variant> draws every figure again with the UKF and URTSS of
monte_carlo/ukf_spread/<variant> (for example alpha_0.3) into out_dir/ukf_<variant>.

The filter starts with an attitude error of 89 deg (86 deg of it in yaw) and the
magnetometer fires only every 30 to 60 s. The single-run figures need the csv
files of one run of the comparison case, the rest read the summary.npy of
monte_carlo_ins_3d.py, and the last one also the 2-D heading-stress summary of
monte_carlo_ins_2d.py. Every figure is a PDF drawn at its printed width:

    single_<pair>.pdf      one run, truth against the filter and the smoother seen from above, and the yaw error
    mc_yaw_transient.pdf   yaw RMSE over the runs in the first 60 s, how each estimator leaves the prior
    mc_rmse_vs_spread.pdf  position RMSE over the runs against the reported sqrt(tr P), one estimator per panel
    mc_nees_position.pdf   position NEES averaged over the runs
    mc_per_run.pdf         position RMSE and ANEES of every run, the spread between seeds
    mc_paired.pdf          per-run RMSE of the UKF and the IEKF against the EKF, and the same for the smoothers
    mc_2d_vs_3d_ratio.pdf  RMSE of the UKF over the EKF in the 2-D and the 3-D case
    mc_attitude_axes_<filters|smoothers>.pdf  attitude error about each body axis against the reported sigma
    mc_position_axes.pdf   position RMSE north, east and down
    mc_consistency_overview.pdf  ANEES per degree of freedom for position, velocity, attitude and the full state
    mc_nis_overview.pdf    ANIS per measurement dimension of every sensor and filter
    mc_ukf_spread_*.pdf    the UKF with three sigma-point spreads against the EKF, when the
                           summaries of monte_carlo/ukf_spread/<variant> exist
    single_scenario.pdf    the true path in 3-D, its depth and when each sensor fired
    single_paths_3d.pdf    every estimator against the truth in 3-D
"""

import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mpl_toolkits
import numpy as np

# an older system-wide mpl_toolkits can shadow the one that ships with the installed
# matplotlib, so the 3-D axes are taken from next to matplotlib itself
mpl_toolkits.__path__ = [str(Path(matplotlib.__file__).parent.parent / "mpl_toolkits")]
from matplotlib.projections import register_projection  # noqa: E402
from mpl_toolkits.mplot3d import Axes3D  # noqa: E402

register_projection(Axes3D)
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from matplotlib.ticker import FixedLocator, FormatStrFormatter, FuncFormatter, LogLocator, NullFormatter
from scipy.stats import chi2

sys.path.insert(0, str(Path(__file__).resolve().parent))
import monte_carlo_ins_3d as mc  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
CASE = ROOT / "results/INS3D/exaggerated_poor_initialization/comparison/figure_eight"
SINGLE_RUN = CASE / "data"
SUMMARY = CASE / "monte_carlo/summary.npy"
SUMMARY_2D = ROOT / "results/INS2D_tau200/ukf/figure_eight_heading_stress/monte_carlo/matched/summary.npy"
OUT_DIR = ROOT.parent / "docs/possible_results/3d_ins"
NAME = "ins3d_poor_init_figure_eight"

# filters warm/cool/violet, smoothers in darker hues, each triple checked for colour-blind separation
COLORS = {"EKF": "#D8683F", "UKF": "#2A9D8F", "IEKF": "#8E5BB5",
          "ERTS": "#9C2F55", "URTSS": "#3D5A99", "IEKS": "#5E8C31"}
FILTERS = ("EKF", "UKF", "IEKF")
SMOOTHERS = ("ERTS", "URTSS", "IEKS")
PAIRS = (("EKF", "ERTS"), ("UKF", "URTSS"), ("IEKF", "IEKS"))
PREFIX = {"EKF": "ekf_", "UKF": "ukf_", "IEKF": "ieks_"}
TRUTH = "#2B2B2B"
MUTED = "#8A8984"
DENIED = "#EFEBE3"
DASHED = (0, (4, 2))
DOTTED = (0, (1.5, 1.5))

WIDTH = 6.1  # inches, the 155 mm text width of the report
FONT = 9
plt.rcParams.update({
    "font.size": FONT, "axes.titlesize": FONT, "axes.labelsize": FONT,
    "xtick.labelsize": FONT - 0.5, "ytick.labelsize": FONT - 0.5, "legend.fontsize": FONT,
    "axes.linewidth": 0.6, "pdf.fonttype": 42,
})
LEGEND = dict(frameon=False, handlelength=2.0, columnspacing=1.6)

# UKF runs that differ from the case only in the sigma-point spread, by folder below
# monte_carlo/ukf_spread, as (alpha, kappa)
SPREAD_VARIANTS = {"alpha_1": (1.0, 0.0), "kappa_3_minus_n": (1.0, -12.0)}

TRANSIENT = 60.0  # s, how long the yaw panels show
CONFIDENCE = 0.95


# --- helpers -----------------------------------------------------------------------

def style(axis, denied=None):
    if denied:
        axis.axvspan(*denied, color=DENIED, linewidth=0, zorder=0)
    axis.grid(color=MUTED, alpha=0.25, linewidth=0.5)
    axis.set_axisbelow(True)
    axis.spines[["top", "right"]].set_visible(False)


def denied_label(axis, denied, right=None, inside=False):
    """Names the shaded GNSS outage, just above the axis or at the top inside it."""
    lo, hi = denied[0], min(denied[1], right) if right else denied[1]
    y, va = (0.97, "top") if inside else (1.01, "bottom")
    axis.text((lo + hi) / 2, y, "GNSS denied", color=MUTED, ha="center", va=va,
              fontsize=FONT - 0.5, transform=axis.get_xaxis_transform())


def log_ticks(axis, which="y"):
    target = axis.yaxis if which == "y" else axis.xaxis
    target.set_major_locator(LogLocator(subs=(1.0, 2.0, 5.0)))
    target.set_major_formatter(FormatStrFormatter("%g"))
    target.set_minor_formatter(NullFormatter())


def line(name, **kw):
    """A legend handle in the colour of the named estimator, charcoal otherwise."""
    kw.setdefault("color", COLORS.get(name, TRUTH))
    kw.setdefault("linewidth", 1.6)
    kw.setdefault("label", name)
    return Line2D([], [], **kw)


def chi2_bounds(dof, runs):
    return chi2.ppf([(1 - CONFIDENCE) / 2, (1 + CONFIDENCE) / 2], dof * runs) / runs


def moving_average(values, window):
    kernel = np.ones(window) / window
    padded = np.pad(values, (window // 2, window - 1 - window // 2), mode="edge")
    return np.convolve(padded, kernel, mode="valid")


# --- single run ---------------------------------------------------------------------

def load_single_run(data):
    _, truth = mc.read_table(data / "truth.csv")
    x_true = truth[:, 1:mc.STATE_DIM + 1]
    estimates = {}
    for filter_name, smoother_name in PAIRS:
        prefix = PREFIX[filter_name]
        for kind, name, file in (("updated", filter_name, "filter"),
                                 ("smoothed", smoother_name, "smoother")):
            x, _ = mc.estimate(data / f"{prefix}{file}.csv", kind)
            yaw_error = mc.yaw(x[:, mc.QUATERNION]) - mc.yaw(x_true[:, mc.QUATERNION])
            estimates[name] = {"p": x[:, :2], "p3": x[:, :3],
                               "yaw_error": np.degrees(np.angle(np.exp(1j * yaw_error)))}
    return x_true, estimates


def single_run_figure(t, x_true, estimates, pair, limits):
    """Truth against the filter and the smoother seen from above, east to the
    right and north up, and the yaw error of both underneath."""
    figure = plt.figure(figsize=(WIDTH, 5.6), layout="constrained")
    grid = figure.add_gridspec(2, 2, height_ratios=[1.45, 1])
    paths = [figure.add_subplot(grid[0, 0])]
    paths.append(figure.add_subplot(grid[0, 1], sharex=paths[0], sharey=paths[0]))
    heading = figure.add_subplot(grid[1, :])

    for path, name in zip(paths, pair):
        path.plot(x_true[:, 1], x_true[:, 0], color=TRUTH, linewidth=2.4, zorder=2)
        path.plot(estimates[name]["p"][:, 1], estimates[name]["p"][:, 0], color=COLORS[name],
                  linewidth=1.0, zorder=3)
        path.set_aspect("equal")
        path.set_xlabel("east [m]")
        path.set_title(f"truth and {name}", loc="left")
        style(path)
    paths[0].set_xlim(limits["east"])
    paths[0].set_ylim(limits["north"])
    paths[0].set_ylabel("north [m]")
    paths[1].tick_params(labelleft=False)

    within = t <= TRANSIENT
    heading.axhline(0, color=MUTED, linewidth=0.6)
    for name in pair:
        heading.plot(t[within], estimates[name]["yaw_error"][within], color=COLORS[name], linewidth=1.1)
    heading.set_xlim(0, TRANSIENT)
    heading.set_ylim(limits["yaw"])
    heading.set_xlabel("time [s]")
    heading.set_ylabel("yaw error [deg]")
    heading.set_title("yaw error", loc="left")
    style(heading)

    figure.legend(handles=[line("truth", linewidth=2.4)] + [line(name) for name in pair],
                  loc="outside upper center", ncol=3, **LEGEND)
    return figure


def single_run_limits(x_true, estimates, t):
    points = np.vstack([x_true[:, :2]] + [e["p"] for e in estimates.values()])
    low, high = points.min(axis=0) - 3, points.max(axis=0) + 3
    within = (t > 0.5) & (t <= TRANSIENT)
    errors = np.concatenate([e["yaw_error"][within] for e in estimates.values()])
    return {"north": (low[0], high[0]), "east": (low[1], high[1]),
            "yaw": (min(-30, 1.1 * errors.min()), 95)}



# --- the full 3-D picture, single run ------------------------------------------------

SENSOR_ROWS = (("GNSS", "gnss"), ("magnetometer", "magnetometer"), ("DVL", "dvl"),
               ("altimeter", "altimeter"))


def fix_times(data, dt):
    return {name: np.loadtxt(data / f"ekf_{file}_fixes.csv", delimiter=",", skiprows=1,
                             usecols=0, ndmin=1) * dt
            for name, file in SENSOR_ROWS}


def path_3d(axis, x, **kw):
    """East to the right, north into the page, depth downwards."""
    axis.plot(x[:, 1], x[:, 0], -x[:, 2], **kw)


def style_3d(axis, limits, zoom=1.0):
    axis.set_xlim(limits["east"])
    axis.set_ylim(limits["north"])
    axis.set_zlim(limits["up"])
    axis.set_xticks([-40, 0, 40])
    axis.set_yticks([-50, 0, 50])
    axis.set_zticks([0, -8, -16])
    axis.zaxis.set_major_formatter(FuncFormatter(lambda v, _: f"{-v + 0.0:g}"))
    axis.set_xlabel("east [m]", labelpad=-4)
    axis.set_ylabel("north [m]", labelpad=-4)
    axis.set_zlabel("depth [m]", labelpad=-6)
    axis.tick_params(pad=-2, labelsize=FONT - 1)
    axis.view_init(elev=22, azim=-58)
    axis.set_box_aspect((np.ptp(limits["east"]), np.ptp(limits["north"]), 2.0 * np.ptp(limits["up"])),
                        zoom=zoom)
    for pane in (axis.xaxis.pane, axis.yaxis.pane, axis.zaxis.pane):
        pane.set_facecolor("white")
        pane.set_edgecolor(MUTED)
    for a in (axis.xaxis, axis.yaxis, axis.zaxis):
        a._axinfo["grid"].update(color=MUTED, linewidth=0.4)


def limits_3d(points):
    low, high = points.min(axis=0), points.max(axis=0)
    return {"north": (low[0] - 3, high[0] + 3), "east": (low[1] - 3, high[1] + 3),
            "up": (-high[2] - 1, -low[2] + 1)}


def scenario_figure(t, x_true, fixes, denied):
    """The true path in 3-D with the dive, its depth over time, and when each sensor fired."""
    figure = plt.figure(figsize=(WIDTH, 5.6))
    path = figure.add_axes([0.0, 0.40, 1.0, 0.60], projection="3d")
    depth = figure.add_axes([0.10, 0.08, 0.36, 0.26])
    timeline = figure.add_axes([0.60, 0.08, 0.33, 0.26])

    surface = (t < denied[0]) | (t > denied[1])
    path_3d(path, np.where(surface[:, None], np.nan, x_true), color=TRUTH, linewidth=1.6)
    path_3d(path, np.where(surface[:, None], x_true, np.nan), color=MUTED, linewidth=1.6)
    path.scatter(x_true[0, 1], x_true[0, 0], -x_true[0, 2], s=20, color=TRUTH, depthshade=False)
    style_3d(path, limits_3d(x_true[:, :3]), zoom=1.15)
    path.legend(handles=[line("x", color=MUTED, label="at the surface, GNSS"),
                         line("x", label="submerged, no GNSS"),
                         line("x", linewidth=0, marker="o", markersize=4, label="start")],
                loc="upper left", bbox_to_anchor=(0.02, 0.98), **LEGEND)

    depth.plot(t, x_true[:, 2], color=TRUTH, linewidth=1.3)
    depth.invert_yaxis()
    depth.set_xlim(t[0], t[-1])
    depth.set_xlabel("time [s]")
    depth.set_ylabel("depth [m]")
    style(depth, denied)
    denied_label(depth, denied)

    for row, (name, _) in enumerate(SENSOR_ROWS):
        times = fixes[name]
        timeline.vlines(times, row - 0.32, row + 0.32, color=TRUTH,
                        linewidth=1.2 if len(times) < 60 else 0.3)
        timeline.text(t[-1] * 1.01, row, f"{len(times)}", va="center", fontsize=FONT - 1, color=MUTED)
    timeline.set_yticks(range(len(SENSOR_ROWS)), [name for name, _ in SENSOR_ROWS])
    timeline.set_ylim(len(SENSOR_ROWS) - 0.4, -0.6)
    timeline.set_xlim(t[0], t[-1])
    timeline.set_xlabel("time [s]")
    style(timeline, denied)
    denied_label(timeline, denied)
    timeline.grid(axis="y", visible=False)
    return figure


def paths_3d_figure(x_true, estimates):
    """Every estimator against the truth in 3-D, one family per row, filter left and smoother right."""
    points = np.vstack([x_true[:, :3]] + [e["p3"] for e in estimates.values()])
    limits = limits_3d(points)
    figure = plt.figure(figsize=(WIDTH, 8.4))
    height = 0.92 / 3
    for row, pair in enumerate(PAIRS):
        for col, name in enumerate(pair):
            axis = figure.add_axes([0.47 * col - 0.01, 0.93 - (row + 1) * height, 0.49, height],
                                   projection="3d")
            path_3d(axis, x_true, color=TRUTH, linewidth=1.8)
            path_3d(axis, estimates[name]["p3"], color=COLORS[name], linewidth=0.8)
            style_3d(axis, limits, zoom=0.98)
            axis.text2D(0.06, 0.9, name, transform=axis.transAxes, fontsize=FONT + 0.5)
    figure.legend(handles=[line("truth", linewidth=1.8)] + [line(n) for n in FILTERS + SMOOTHERS],
                  loc="upper center", ncol=7, columnspacing=1.0, handlelength=1.4, frameon=False)
    return figure


# --- Monte Carlo -----------------------------------------------------------------

def time_axis(summary):
    return np.arange(summary["timesteps"]) * summary["dt"]


def yaw_transient_figure(summary):
    """How quickly each estimator leaves the 86 deg yaw error of the prior, over all runs."""
    t, denied = time_axis(summary), summary["denied"]
    within = t <= TRANSIENT
    figure, axes = plt.subplots(1, 2, figsize=(WIDTH, 2.9), sharey=True, layout="constrained")
    for axis, group in zip(axes, (FILTERS, SMOOTHERS)):
        for name in group:
            axis.plot(t[within], summary[name]["yaw_rmse_t"][within], color=COLORS[name],
                      linewidth=1.1, label=name)
        style(axis, (denied[0], TRANSIENT))
        denied_label(axis, denied, right=TRANSIENT)
        axis.set_xlim(0, TRANSIENT)
        axis.set_xlabel("time [s]")
        axis.legend(handles=[line(name) for name in group], loc="upper right", **LEGEND)
    axes[0].set_ylim(0, 95)
    axes[0].set_ylabel("yaw RMSE [deg]")
    return figure


def rmse_vs_spread_figure(summary):
    """Position RMSE over the runs against the spread each estimator reports."""
    t, denied = time_axis(summary), summary["denied"]
    figure, axes = plt.subplots(3, 2, figsize=(WIDTH, 6.2), sharex=True, sharey=True,
                                layout="constrained")
    for row, pair in zip(axes, PAIRS):
        for axis, name in zip(row, pair):
            axis.plot(t, summary[name]["rmse_t"], color=COLORS[name], linewidth=1.0)
            axis.plot(t, summary[name]["sigma_t"], color=COLORS[name], linewidth=1.4, linestyle=DASHED)
            style(axis, denied)
            axis.set_title(name, loc="left")
    for axis in axes[0]:
        denied_label(axis, denied)
    for axis in axes[-1]:
        axis.set_xlabel("time [s]")
    for axis in axes[:, 0]:
        axis.set_ylabel("position [m]")
    axes[0, 0].set_xlim(t[0], t[-1])
    axes[0, 0].set_ylim(0, None)
    figure.legend(handles=[line("RMSE over the runs", linewidth=1.0),
                           line("x", linewidth=1.4, linestyle=DASHED,
                                label=r"reported $\sqrt{\mathrm{tr}\,P_p}$")],
                  loc="outside upper center", ncol=2, **LEGEND)
    return figure


def nees_figure(summary):
    t, denied, runs = time_axis(summary), summary["denied"], summary["runs"]
    bounds = chi2_bounds(3, runs)
    figure, axes = plt.subplots(1, 2, figsize=(WIDTH, 2.9), sharey=True, layout="constrained")
    for axis, group in zip(axes, (FILTERS, SMOOTHERS)):
        for name in group:
            axis.plot(t, summary[name]["nees_position_t"], color=COLORS[name], linewidth=0.9, label=name)
        for bound in bounds:
            axis.axhline(bound, color=TRUTH, linewidth=0.8, linestyle=DOTTED)
        style(axis, denied)
        denied_label(axis, denied)
        axis.set_xlim(t[0], t[-1])
        axis.set_xlabel("time [s]")
        handles = [line(name) for name in group] + [line("x", linewidth=0.8, linestyle=DOTTED,
                                                        label="95% bounds")]
        axis.legend(handles=handles, loc="upper right", ncol=2, columnspacing=1.0,
                    **{k: v for k, v in LEGEND.items() if k != "columnspacing"})
    axes[0].set_yscale("log")
    axes[0].set_ylim(0.8, 1000)
    log_ticks(axes[0])
    axes[0].set_ylabel("position NEES")
    return figure


def per_run_figure(summary):
    """Every run as a dot, so the spread between seeds shows next to the mean."""
    names = FILTERS + SMOOTHERS
    rows = np.arange(len(names))[::-1]
    jitter = np.random.default_rng(0).uniform(-0.18, 0.18, summary["runs"])
    figure, (rmse, anees) = plt.subplots(1, 2, figsize=(WIDTH, 3.0), sharey=True, layout="constrained")
    for row, name in zip(rows, names):
        for axis, values in ((rmse, summary[name]["rmse"]), (anees, summary[name]["anees_position"])):
            axis.scatter(values, row + jitter, s=14, color=COLORS[name], alpha=0.75, linewidths=0)
            centre = np.mean(values)
            axis.plot([centre, centre], [row - 0.32, row + 0.32], color=TRUTH, linewidth=1.6)
    rmse.set_yticks(rows, names)
    rmse.set_ylim(-0.6, len(names) - 0.4)
    rmse.set_xlim(0, None)
    rmse.set_xlabel("position RMSE of a run [m]")
    anees.set_xscale("log")
    log_ticks(anees, "x")
    anees.axvline(3, color=TRUTH, linewidth=0.8, linestyle=DOTTED)
    anees.set_xlabel("position ANEES of a run (expected 3)")
    for axis in (rmse, anees):
        style(axis)
        axis.axhline(2.5, color=MUTED, linewidth=0.6)
        axis.grid(axis="y", visible=False)
    figure.legend(handles=[line("x", linewidth=0, marker="o", markersize=4, markerfacecolor=MUTED,
                                markeredgewidth=0, label="one run"),
                           line("x", linewidth=1.6, label="mean over the runs")],
                  loc="outside upper center", ncol=2, **LEGEND)
    return figure


def paired_figure(summary):
    """Per-run RMSE of each alternative against the EKF-based estimator on the same seed.
    Above the diagonal the alternative did worse on that seed."""
    figure, axes = plt.subplots(1, 2, figsize=(WIDTH, 3.3), layout="constrained")
    for axis, (reference, others) in zip(axes, (("EKF", ("UKF", "IEKF")), ("ERTS", ("URTSS", "IEKS")))):
        x = summary[reference]["rmse"]
        top = 1.05 * max(x.max(), *(summary[o]["rmse"].max() for o in others))
        axis.plot([0, top], [0, top], color=MUTED, linewidth=0.8)
        handles = []
        for other in others:
            y = summary[other]["rmse"]
            axis.scatter(x, y, s=18, color=COLORS[other], alpha=0.85, linewidths=0)
            handles.append(line(other, linewidth=0, marker="o", markersize=5, markeredgewidth=0,
                                markerfacecolor=COLORS[other],
                                label=f"{other}, worse in {np.sum(y > x)} of {len(x)}"))
        axis.set_xlim(0, top)
        axis.set_ylim(0, top)
        axis.set_aspect("equal")
        axis.set_xlabel(f"{reference} position RMSE [m]")
        axis.set_ylabel(f"{others[0]} or {others[1]} position RMSE [m]")
        axis.legend(handles=handles, loc="upper left", handletextpad=0.3, frameon=False)
        style(axis)
    return figure


def ukf_parameters(case_dir):
    """The alpha and kappa a case's UKF runs with."""
    text = (case_dir / "config.yaml").read_text()
    return mc.number(text, "ukf_alpha"), mc.number(text, "ukf_kappa")


def ratio_figure(summary, summary_2d, alpha_3d, alpha_2d):
    """RMSE of the sigma-point estimator over the linearising one, in 2-D and in 3-D.
    Below one the UKF or URTSS is the more accurate."""
    t, denied = time_axis(summary), summary["denied"]
    entry_2d = {key[1]: summary_2d[key] for key in summary_2d["estimators"]}
    window = int(round(2.0 / summary["dt"]))  # 2 s moving average, the filter curves jump at every fix
    figure, axes = plt.subplots(1, 2, figsize=(WIDTH, 2.9), sharey=True, layout="constrained")
    for axis, (sigma, linear) in zip(axes, (("UKF", "EKF"), ("URTSS", "ERTS"))):
        axis.axhline(1, color=MUTED, linewidth=0.8)
        for source, linestyle, label in ((entry_2d, DASHED, rf"2D, $\alpha={alpha_2d:g}$"),
                                         (summary, "-", rf"3D, $\alpha={alpha_3d:g}$")):
            ratio = moving_average(source[sigma]["rmse_t"], window) / \
                moving_average(source[linear]["rmse_t"], window)
            axis.plot(t, ratio, color=COLORS[sigma], linewidth=1.2, linestyle=linestyle, label=label)
        style(axis, denied)
        denied_label(axis, denied, inside=True)
        axis.set_title(f"{sigma} over {linear}", loc="left")
        axis.set_xlim(t[0], t[-1])
        axis.set_xlabel("time [s]")
        axis.legend(loc="lower right", **LEGEND)
    axes[0].set_yscale("log")
    axes[0].set_ylim(0.2, 5)
    axes[0].yaxis.set_major_locator(FixedLocator([0.2, 0.5, 1, 2, 5]))
    axes[0].yaxis.set_major_formatter(FormatStrFormatter("%g"))
    axes[0].yaxis.set_minor_formatter(NullFormatter())
    axes[0].set_ylabel("position RMSE ratio")
    return figure



# --- per-axis and consistency overviews, Monte Carlo --------------------------------

ATTITUDE_AXES = ((6, "roll axis"), (7, "pitch axis"), (8, "yaw axis"))
POSITION_AXES = ((0, "north"), (1, "east"), (2, "down"))
BLOCKS = (("position", 3), ("velocity", 3), ("attitude", 3), ("full state", 15))


def attitude_axes_figure(summary, group):
    """Attitude error about each body axis against the reported standard deviation, one
    estimator per column. Gravity keeps roll and pitch observable, the yaw is not."""
    t, denied = time_axis(summary), summary["denied"]
    figure, axes = plt.subplots(3, 3, figsize=(WIDTH, 6.0), sharex=True, sharey=True,
                                layout="constrained")
    for col, name in enumerate(group):
        rmse = np.degrees(summary[name]["component_rmse_t"])
        sigma = np.degrees(summary[name]["component_sigma_t"])
        for row, (index, label) in enumerate(ATTITUDE_AXES):
            axis = axes[row, col]
            axis.plot(t, rmse[:, index], color=COLORS[name], linewidth=0.9)
            axis.plot(t, sigma[:, index], color=COLORS[name], linewidth=1.3, linestyle=DASHED)
            style(axis, denied)
            if row == 0:
                axis.set_title(name, loc="left")
            if col == 0:
                axis.set_ylabel(f"{label} [deg]")
    for axis in axes[-1]:
        axis.set_xlabel("time [s]")
    axes[0, 0].set_yscale("log")
    axes[0, 0].set_ylim(0.03, 150)
    log_ticks(axes[0, 0])
    axes[0, 0].yaxis.set_major_locator(FixedLocator([0.1, 1, 10, 100]))
    axes[0, 0].set_xlim(t[0], t[-1])
    figure.legend(handles=[line("RMSE over the runs", linewidth=1.0),
                           line("x", linewidth=1.4, linestyle=DASHED, label="reported standard deviation"),
                           Patch(color=DENIED, label="GNSS denied")],
                  loc="outside upper center", ncol=3, **LEGEND)
    return figure


def position_axes_figure(summary):
    """Position RMSE along north, east and down. The altimeter keeps the depth error small,
    the horizontal error is where the estimators differ."""
    t, denied = time_axis(summary), summary["denied"]
    figure, axes = plt.subplots(2, 3, figsize=(WIDTH, 4.4), sharex=True, sharey=True,
                                layout="constrained")
    for row, group in enumerate((FILTERS, SMOOTHERS)):
        for col, (index, label) in enumerate(POSITION_AXES):
            axis = axes[row, col]
            for name in group:
                axis.plot(t, summary[name]["component_rmse_t"][:, index], color=COLORS[name],
                          linewidth=0.9)
            style(axis, denied)
            if row == 0:
                axis.set_title(label, loc="left")
        axes[row, 0].set_ylabel("position RMSE [m]")
        axes[row, -1].legend(handles=[line(name) for name in group], loc="upper right",
                             **{**LEGEND, "handlelength": 1.4})
    for axis in axes[-1]:
        axis.set_xlabel("time [s]")
    axes[0, 0].set_yscale("log")
    axes[0, 0].set_ylim(0.01, 60)
    log_ticks(axes[0, 0])
    axes[0, 0].yaxis.set_major_locator(FixedLocator([0.01, 0.1, 1, 10]))
    axes[0, 0].set_xlim(t[0], t[-1])
    return figure


def interval_rows(axis, rows, per_run_values, colors):
    """Mean over the runs with its 95% t-interval, one row per estimator."""
    for row, values, color in zip(rows, per_run_values, colors):
        mean, lo, hi = mc.t_interval(np.asarray(values, float))
        axis.plot([max(lo, 1e-3), hi], [row, row], color=color, linewidth=2.2, solid_capstyle="round")
        axis.scatter([mean], [row], s=30, color=color, zorder=3, edgecolors="white", linewidths=0.8)


def consistency_overview_figure(summary):
    """ANEES divided by its expected value for each part of the state. One is consistent,
    above is overconfident."""
    names = FILTERS + SMOOTHERS
    rows = np.arange(len(names))[::-1]
    keys = {"position": "anees_position", "velocity": "anees_velocity",
            "attitude": "anees_attitude", "full state": "anees_full"}
    figure, axes = plt.subplots(1, 4, figsize=(WIDTH, 2.9), sharey=True, sharex=True,
                                layout="constrained")
    for axis, (block, dof) in zip(axes, BLOCKS):
        axis.axvline(1, color=TRUTH, linewidth=0.8, linestyle=DOTTED)
        interval_rows(axis, rows, [summary[n][keys[block]] / dof for n in names],
                      [COLORS[n] for n in names])
        axis.set_title(block, loc="left")
        style(axis)
        axis.grid(axis="y", visible=False)
        axis.axhline(2.5, color=MUTED, linewidth=0.6)
    axes[0].set_xscale("log")
    axes[0].set_xlim(0.5, 20)
    axes[0].xaxis.set_major_locator(FixedLocator([0.5, 1, 2, 5, 10, 20]))
    axes[0].xaxis.set_major_formatter(FormatStrFormatter("%g"))
    axes[0].xaxis.set_minor_formatter(NullFormatter())
    axes[0].set_yticks(rows, names)
    axes[0].set_ylim(-0.6, len(names) - 0.4)
    figure.supxlabel("ANEES / degrees of freedom (1 is consistent)", fontsize=FONT)
    return figure


def nis_overview_figure(summary):
    """ANIS divided by the measurement dimension for each sensor and filter."""
    sensors = (("GNSS", 3), ("magnetometer", 1), ("DVL", 3), ("altimeter", 1))
    rows = np.arange(len(FILTERS))[::-1]
    figure, axes = plt.subplots(1, 4, figsize=(WIDTH, 2.0), sharey=True, sharex=True,
                                layout="constrained")
    for axis, (sensor, dim) in zip(axes, sensors):
        axis.axvline(1, color=TRUTH, linewidth=0.8, linestyle=DOTTED)
        interval_rows(axis, rows, [summary["nis"][(n, sensor)] / dim for n in FILTERS],
                      [COLORS[n] for n in FILTERS])
        axis.set_title(sensor, loc="left")
        style(axis)
        axis.grid(axis="y", visible=False)
    axes[0].set_xscale("log")
    axes[0].set_xlim(0.5, 30)
    axes[0].xaxis.set_major_locator(FixedLocator([0.5, 1, 3, 10, 30]))
    axes[0].xaxis.set_major_formatter(FormatStrFormatter("%g"))
    axes[0].xaxis.set_minor_formatter(NullFormatter())
    axes[0].set_yticks(rows, FILTERS)
    axes[0].set_ylim(-0.6, len(FILTERS) - 0.4)
    figure.supxlabel("ANIS / measurement dimension (1 is consistent)", fontsize=FONT)
    return figure


# --- UKF sigma-point spread ------------------------------------------------------------

def spread_label(alpha, kappa, n=15):
    offset = np.sqrt(alpha ** 2 * (n + kappa))
    return rf"UKF, $\alpha={alpha:g}$, $\kappa={kappa:g}$ ($\pm{offset:.1f}\sigma$)"


SPREAD_STYLES = ("-", DASHED, DOTTED)


def spread_transient_figure(summary, variants):
    """Yaw RMSE in the first 60 s for the EKF and the UKF with three sigma-point spreads."""
    t, denied = time_axis(summary), summary["denied"]
    within = t <= TRANSIENT
    figure, axis = plt.subplots(figsize=(WIDTH, 2.9), layout="constrained")
    axis.plot(t[within], summary["EKF"]["yaw_rmse_t"][within], color=COLORS["EKF"], linewidth=1.2,
              label="EKF")
    for (label, entry), linestyle in zip(variants, SPREAD_STYLES):
        axis.plot(t[within], entry["UKF"]["yaw_rmse_t"][within], color=COLORS["UKF"], linewidth=1.3,
                  linestyle=linestyle, label=label)
    style(axis, (denied[0], TRANSIENT))
    denied_label(axis, denied, right=TRANSIENT)
    axis.set_xlim(0, TRANSIENT)
    axis.set_ylim(0, 95)
    axis.set_xlabel("time [s]")
    axis.set_ylabel("yaw RMSE [deg]")
    axis.legend(loc="upper right", **LEGEND)
    return figure


def spread_per_run_figure(summary, variants):
    """Per-run position RMSE and ANEES of the EKF, the IEKF and the UKF with three spreads."""
    entries = [("EKF", summary["EKF"], COLORS["EKF"])] + \
              [(label, entry["UKF"], COLORS["UKF"]) for label, entry in variants] + \
              [("IEKF", summary["IEKF"], COLORS["IEKF"])]
    rows = np.arange(len(entries))[::-1]
    jitter = np.random.default_rng(0).uniform(-0.18, 0.18, summary["runs"])
    figure, (rmse, anees) = plt.subplots(1, 2, figsize=(WIDTH, 2.9), sharey=True, layout="constrained")
    for row, (_, entry, color) in zip(rows, entries):
        for axis, values in ((rmse, entry["rmse"]), (anees, entry["anees_position"])):
            axis.scatter(values, row + jitter, s=14, color=color, alpha=0.75, linewidths=0)
            centre = np.mean(values)
            axis.plot([centre, centre], [row - 0.32, row + 0.32], color=TRUTH, linewidth=1.6)
    labels = [label.replace("UKF, ", "UKF\n") if label.startswith("UKF") else label
              for label, _, _ in entries]
    rmse.set_yticks(rows, labels, fontsize=FONT - 1)
    rmse.set_ylim(-0.6, len(entries) - 0.4)
    rmse.set_xlim(0, None)
    rmse.set_xlabel("position RMSE of a run [m]")
    anees.set_xscale("log")
    log_ticks(anees, "x")
    anees.axvline(3, color=TRUTH, linewidth=0.8, linestyle=DOTTED)
    anees.set_xlabel("position ANEES of a run (expected 3)")
    for axis in (rmse, anees):
        style(axis)
        axis.grid(axis="y", visible=False)
    return figure


# --- driver ------------------------------------------------------------------------

def save(figure, out_dir, suffix):
    figure.savefig(out_dir / f"{NAME}_{suffix}.pdf")
    plt.close(figure)


def with_ukf_variant(summary, variant):
    """The case's summary with the UKF and URTSS taken from a run that only changed
    the sigma-point spread, the other estimators as they are."""
    merged = dict(summary)
    for name in ("UKF", "URTSS"):
        merged[name] = variant[name]
    merged["nis"] = dict(summary["nis"])
    for (filter_name, sensor), values in variant["nis"].items():
        if filter_name == "UKF":
            merged["nis"][(filter_name, sensor)] = values
    return merged


def main():
    arguments = sys.argv[1:]
    ukf_variant = None
    if "--ukf" in arguments:
        i = arguments.index("--ukf")
        ukf_variant = arguments[i + 1]
        del arguments[i:i + 2]
    data = Path(arguments[0]) if len(arguments) > 0 else SINGLE_RUN
    summary_path = Path(arguments[1]) if len(arguments) > 1 else SUMMARY
    summary_2d_path = Path(arguments[2]) if len(arguments) > 2 else SUMMARY_2D
    out_dir = Path(arguments[3]) if len(arguments) > 3 else OUT_DIR

    summary = np.load(summary_path, allow_pickle=True).item()
    summary_2d = np.load(summary_2d_path, allow_pickle=True).item()
    if ukf_variant:
        # every figure again with the UKF of that variant, in a folder of its own. The
        # single-run data has to hold the ukf_ files of a run with the same spread
        variant = np.load(summary_path.parent / "ukf_spread" / ukf_variant / "summary.npy",
                          allow_pickle=True).item()
        summary = with_ukf_variant(summary, variant)
        out_dir = out_dir / f"ukf_{ukf_variant}"
    out_dir.mkdir(parents=True, exist_ok=True)

    save(yaw_transient_figure(summary), out_dir, "mc_yaw_transient")
    save(rmse_vs_spread_figure(summary), out_dir, "mc_rmse_vs_spread")
    save(nees_figure(summary), out_dir, "mc_nees_position")
    save(per_run_figure(summary), out_dir, "mc_per_run")
    save(paired_figure(summary), out_dir, "mc_paired")
    if not ukf_variant:  # the 2-D UKF was run with alpha 1 only
        save(ratio_figure(summary, summary_2d, ukf_parameters(summary_path.parents[1])[0],
                          ukf_parameters(summary_2d_path.parents[2])[0]), out_dir, "mc_2d_vs_3d_ratio")
    save(attitude_axes_figure(summary, FILTERS), out_dir, "mc_attitude_axes_filters")
    save(attitude_axes_figure(summary, SMOOTHERS), out_dir, "mc_attitude_axes_smoothers")
    save(position_axes_figure(summary), out_dir, "mc_position_axes")
    save(consistency_overview_figure(summary), out_dir, "mc_consistency_overview")
    save(nis_overview_figure(summary), out_dir, "mc_nis_overview")

    # the UKF with the case's own spread, and the variants run with only the spread changed
    spread_dir = summary_path.parent / "ukf_spread"
    variants = [(spread_label(*ukf_parameters(summary_path.parents[1])), summary)]
    for folder, (alpha, kappa) in SPREAD_VARIANTS.items():
        path = spread_dir / folder / "summary.npy"
        if path.exists():
            variants.append((spread_label(alpha, kappa), np.load(path, allow_pickle=True).item()))
    if len(variants) > 1 and not ukf_variant:
        save(spread_transient_figure(summary, variants), out_dir, "mc_ukf_spread_yaw_transient")
        save(spread_per_run_figure(summary, variants), out_dir, "mc_ukf_spread_per_run")

    x_true, estimates = load_single_run(data)
    t = time_axis(summary)[:len(x_true)]
    limits = single_run_limits(x_true, estimates, t)
    for pair in PAIRS:
        save(single_run_figure(t, x_true, estimates, pair, limits), out_dir,
             f"single_{pair[0].lower()}_{pair[1].lower()}")
    save(scenario_figure(t, x_true, fix_times(data, summary["dt"]), summary["denied"]), out_dir,
         "single_scenario")
    save(paths_3d_figure(x_true, estimates), out_dir, "single_paths_3d")


if __name__ == "__main__":
    main()
