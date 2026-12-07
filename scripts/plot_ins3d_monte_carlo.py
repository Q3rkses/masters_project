#!/usr/bin/env python3
"""Report figures of the 3-D INS Monte Carlo, from the summary.npy files that
monte_carlo_ins_3d.py writes.

usage: plot_ins3d_monte_carlo.py [--out DIR] case_dir [case_dir ...]

Every figure is a vector PDF drawn at the text width of the report, so it is
included with width=\\linewidth and its text keeps its size. Each case gets its own
folder out_dir/<scenario>_<trajectory>/ with

    position_rmse.pdf    position RMSE over the runs against the reported spread,
                         one panel per family, filter and smoother together
    nees.pdf             position and attitude NEES over the runs with the 95% band
                         for M runs, one column per family
    per_run.pdf          distribution over the runs of each run's position and attitude
                         RMSE, all six estimators
    table.tex/.pdf       accuracy and consistency, mean and 95% t-interval over the runs,
                         a booktabs table to \\input

and with more than one case, out_dir/scenarios.pdf compares them: position RMSE,
attitude RMSE and position ANEES of every estimator in every case, in the order given, each
case over its first WINDOW seconds so a long dive is compared on the same window.

Curves over time are averaged in blocks down to about 2000 points before they are
drawn, the squared errors and variances for RMSE and spread, so the PDFs stay light
whatever the length of the run. Every estimator keeps the color it has in the thesis, and
the smoothers are drawn thicker than the filters.
"""

import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from matplotlib.ticker import FixedLocator, FormatStrFormatter, NullFormatter
from scipy.stats import chi2

sys.path.insert(0, str(Path(__file__).resolve().parent))
import monte_carlo_ins_3d as mc  # noqa: E402
from plot_ins3d_method_comparison import (COLORS, DASHED, FONT, LEGEND, MUTED, TRUTH,  # noqa: E402
                                          WIDTH, compile_table, style_time, time_axis)

ROOT = Path(__file__).resolve().parents[1]
OUT_DIR = ROOT / "figures/ins3d_monte_carlo"
SCENARIO_LABELS = {"base_case": "base",
                   "poor_initialization": "poor init.",
                   "exaggerated_poor_initialization": "poor\ninit.",
                   "post_initialization": "cali-\nbrated",
                   "realistic_long_dive": "dive,\n0–300 s"}
SCENARIO_TITLES = {"base_case": "the base case",
                   "poor_initialization": "the poor initialization",
                   "exaggerated_poor_initialization": "the poor initialization with a sparse magnetometer",
                   "post_initialization": "the post-initialization case with calibrated biases",
                   "realistic_long_dive": "the realistic 30 minute dive"}

FAMILIES = (("Extended", "EKF", "ERTS"), ("Unscented", "UKF", "URTSS"), ("Iterated", "IEKF", "IEKS"))
NAMES = [n for _, f, s in FAMILIES for n in (f, s)]
FILTER_WIDTH, SMOOTHER_WIDTH = 1.0, 1.7
POINTS = 2000
WINDOW = 300.0  # seconds, the cases are compared over the first WINDOW seconds of each


def width(name):
    return SMOOTHER_WIDTH if name in ("ERTS", "URTSS", "IEKS") else FILTER_WIDTH


def load(case_dir):
    return np.load(case_dir / "monte_carlo/summary.npy", allow_pickle=True).item()


def case_name(case_dir):
    """scenario and trajectory of results/INS3D/<scenario>/comparison/<trajectory>"""
    return case_dir.parents[1].name, case_dir.name


# --- helpers ----------------------------------------------------------------------------------

def thin(t, values, squared=False):
    """Block averages of a curve over time, at most POINTS of them. A root mean square is
    averaged as its square, so the thinned curve is still a root mean square."""
    block = max(1, len(t) // POINTS)
    n = len(t) // block * block
    t_thin = t[:n].reshape(-1, block).mean(axis=1)
    v = values[:n].reshape(-1, block)
    with np.errstate(invalid="ignore"):
        v_thin = np.sqrt(np.nanmean(v ** 2, axis=1)) if squared else np.nanmean(v, axis=1)
    return t_thin, v_thin


def log_ticks(low, high):
    """1-2-5 ticks inside [low, high], or 1-3 when that range spans many decades."""
    decades = range(int(np.floor(np.log10(low))), int(np.ceil(np.log10(high))) + 1)
    # a narrow range gets finer steps, so there are always at least two labels
    for steps in ([(1, 3)] if high / low > 300 else []) + [(1, 2, 5), (1, 1.5, 2, 3, 5, 7)]:
        ticks = [s * 10.0 ** d for d in decades for s in steps if low <= s * 10.0 ** d <= high]
        if len(ticks) >= 2:
            return ticks
    return ticks


def auto_log_axis(axis, curves, low_floor=None, axis_name="y"):
    """Log scale fitted to the curves, with a little room above and below."""
    values = np.concatenate([np.asarray(c)[np.isfinite(c) & (np.asarray(c) > 0)] for c in curves])
    low, high = np.percentile(values, 0.5) / 1.4, values.max() * 1.4
    if low_floor is not None:
        low = min(low, low_floor)
    set_scale = axis.set_yscale if axis_name == "y" else axis.set_xscale
    set_lim = axis.set_ylim if axis_name == "y" else axis.set_xlim
    target = axis.yaxis if axis_name == "y" else axis.xaxis
    set_scale("log")
    set_lim(low, high)
    target.set_major_locator(FixedLocator(log_ticks(low, high)))
    target.set_major_formatter(FormatStrFormatter("%g"))
    target.set_minor_formatter(NullFormatter())


def crop(summary, seconds):
    """The summary over the first seconds of the run only, for comparing cases of different
    length on the same window. Only the curves over time are cut, they are averaged over the
    runs already; the per-run numbers still cover the whole run."""
    steps = min(summary["timesteps"], int(round(seconds / summary["dt"])))
    cropped = {**summary, "timesteps": steps}
    if summary["denied"]:
        start, end = summary["denied"]
        cropped["denied"] = (start, min(end, steps * summary["dt"])) if start < steps * summary["dt"] else None
    for name in summary["estimators"]:
        cropped[name] = {key: (value[:steps] if key.endswith("_t") else value)
                         for key, value in summary[name].items()}
    return cropped


def nees_band(summary, dof):
    """The 95% interval of the NEES at one timestep averaged over the M runs."""
    M = summary["runs"]
    return chi2.ppf([0.025, 0.975], dof * M) / M


def family_legend(figure, rows):
    """One legend above the panels, the colors in pairs and the meaning of the line styles."""
    entries = [Line2D([], [], color=COLORS[n], linewidth=width(n) + 0.4, label=n) for n in NAMES]
    entries += rows
    columns = len(entries) if len(entries) <= 7 else (len(entries) + 1) // 2
    figure.legend(handles=entries, loc="outside upper center", ncol=columns,
                  **{**LEGEND, "handlelength": 1.6, "columnspacing": 1.1})


# --- position RMSE against the reported spread ------------------------------------------------

def position_rmse_figure(summary):
    t = time_axis(summary)
    figure, axes = plt.subplots(1, 3, figsize=(WIDTH, 2.7), sharey=True, layout="constrained")
    curves = []
    for axis, (family, f, s) in zip(axes, FAMILIES):
        style_time(axis, summary, label_denied=True)
        for name in (f, s):
            for key, style in (("rmse_t", "-"), ("sigma_t", DASHED)):
                tt, v = thin(t, summary[name][key], squared=True)
                axis.plot(tt, v, color=COLORS[name], linestyle=style,
                          linewidth=width(name) - (0.2 if style != "-" else 0))
                curves.append(v)
        axis.set_title(family, loc="left", fontweight="bold", pad=12)
        axis.set_xlabel("time [s]")
    auto_log_axis(axes[0], curves)
    axes[0].set_ylabel("position error [m]")
    family_legend(figure, [Line2D([], [], color=TRUTH, linewidth=1.0, label="RMSE"),
                           Line2D([], [], color=TRUTH, linewidth=1.0, linestyle=DASHED,
                                  label=r"reported $\sqrt{\mathrm{tr}\,P_p}$")])
    return figure


# --- NEES -------------------------------------------------------------------------------------

def nees_figure(summary):
    t = time_axis(summary)
    parts = (("position", "nees_position_t", 3), ("attitude", "nees_attitude_t", 3))
    figure, axes = plt.subplots(2, 3, figsize=(WIDTH, 4.3), sharex=True, sharey=True,
                                layout="constrained")
    curves = []
    for row, (part, key, dof) in enumerate(parts):
        low, high = nees_band(summary, dof)
        for col, (family, f, s) in enumerate(FAMILIES):
            axis = axes[row, col]
            style_time(axis, summary, label_denied=row == 0)
            axis.axhspan(low, high, color=MUTED, alpha=0.35, linewidth=0, zorder=1)
            axis.axhline(dof, color=TRUTH, linewidth=0.6, zorder=1)
            for name in (f, s):
                tt, v = thin(t, summary[name][key])
                axis.plot(tt, v, color=COLORS[name], linewidth=width(name), zorder=2)
                curves.append(v)
            if row == 0:
                axis.set_title(family, loc="left", fontweight="bold", pad=12)
            if row == 1:
                axis.set_xlabel("time [s]")
        axes[row, 0].set_ylabel(f"{part} NEES")
    auto_log_axis(axes[0, 0], curves + [np.array([low * 0.8, high * 1.2])])
    family_legend(figure, [Patch(color=MUTED, alpha=0.35, linewidth=0,
                                 label=f"95% band, {summary['runs']} runs")])
    return figure


# --- per-run distributions --------------------------------------------------------------------

def ecdf(values):
    values = np.sort(np.asarray(values, float))
    return values, np.arange(1, len(values) + 1) / len(values)


def per_run_figure(summary):
    panels = (("position RMSE of a run [m]", "rmse"), ("attitude RMSE of a run [deg]", "attitude_rmse"))
    figure, axes = plt.subplots(1, 2, figsize=(WIDTH, 2.8), sharey=True, layout="constrained")
    for axis, (label, key) in zip(axes, panels):
        for name in NAMES:
            x, y = ecdf(summary[name][key])
            axis.step(np.r_[x[0], x], np.r_[0, y], where="post", color=COLORS[name],
                      linewidth=width(name))
        auto_log_axis(axis, [summary[n][key] for n in NAMES], axis_name="x")
        axis.set_xlabel(label)
        axis.set_ylim(0, 1)
        axis.set_yticks([0, 0.25, 0.5, 0.75, 1])
        axis.grid(color=MUTED, alpha=0.25, linewidth=0.5)
        axis.spines[["top", "right"]].set_visible(False)
    axes[0].set_ylabel("share of runs at or below")
    family_legend(figure, [])
    return figure


# --- the cases side by side -------------------------------------------------------------------

def scenario_figure(summaries, labels):
    """One slope per estimator across the cases, the smoother of each family drawn thicker.
    Every case is taken over its first WINDOW seconds, so a long dive is compared on the same
    footing as the short ones: the RMSE over all runs and those timesteps, and the NEES
    averaged over the same."""
    x = np.arange(len(summaries))
    summaries = [crop(s, WINDOW) for s in summaries]
    panels = (("position RMSE [m]", lambda e: np.sqrt(np.mean(e["rmse_t"] ** 2)), None),
              ("attitude RMSE [deg]", lambda e: np.sqrt(np.mean(e["attitude_rmse_t"] ** 2)), None),
              ("position ANEES", lambda e: np.nanmean(e["nees_position_t"]), 3))
    figure, axes = plt.subplots(1, 3, figsize=(WIDTH, 3.0), layout="constrained")
    # each estimator is shifted a little sideways, so the intervals do not overlap
    offsets = dict(zip(NAMES, np.linspace(-0.15, 0.15, len(NAMES))))
    for axis, (label, value, expected) in zip(axes, panels):
        curves = []
        for name in NAMES:
            mean = np.array([value(s[name]) for s in summaries])
            axis.plot(x + offsets[name], mean, color=COLORS[name], linewidth=width(name),
                      marker="o", markersize=4.5 if width(name) == SMOOTHER_WIDTH else 3.5,
                      markeredgecolor="white", markeredgewidth=0.6, zorder=3)
            curves.append(mean)
        if expected is not None:
            axis.axhline(expected, color=TRUTH, linewidth=0.7, linestyle=DASHED, zorder=1)
            curves.append(np.array([expected]))
            axis.annotate("expected", (1, expected), xycoords=("axes fraction", "data"),
                          xytext=(0, 2), textcoords="offset points", ha="right", va="bottom",
                          fontsize=FONT - 2, color=TRUTH)
        auto_log_axis(axis, curves)
        if expected is not None:
            low, high = axis.get_ylim()
            axis.yaxis.set_major_locator(FixedLocator(
                [v for v in (1, 2, 3, 5, 10, 20, 50, 100) if low <= v <= high]))
        axis.set_xticks(x, labels, fontsize=FONT - 1)
        axis.set_xlim(x[0] - 0.35, x[-1] + 0.35)
        axis.set_title(label, loc="left", fontsize=FONT)
        axis.grid(axis="y", color=MUTED, alpha=0.25, linewidth=0.5)
        axis.spines[["top", "right"]].set_visible(False)
    family_legend(figure, [])
    return figure


# --- table ------------------------------------------------------------------------------------

def table_tex(summary, scenario, trajectory):
    """Mean over the runs with its 95% t-interval as plus/minus the half-width. The digits
    follow the size of the errors, so centimetre and metre errors both read well."""
    M = summary["runs"]

    def digits(values):
        return int(np.clip(2 - np.floor(np.log10(max(np.mean(values), 1e-9))), 1, 4))

    columns = ("rmse", "outage_rmse", "attitude_rmse", "yaw_rmse",
               "anees_position", "anees_attitude", "anees_full")
    title = SCENARIO_TITLES.get(scenario, scenario.replace("_", " "))
    path = trajectory.replace("_", "-")
    lines = [r"\begin{table}[htbp]", r"    \centering",
             rf"    \caption[3D estimators, {title}, {trajectory.replace('_', ' ')}]{{Accuracy and"
             rf" consistency of the six estimators on {title}, {trajectory.replace('_', ' ')}, mean"
             rf" and 95\% interval over {M} Monte Carlo runs. The ANEES has expected value 3 for"
             r" position and attitude and 15 for the full state.}",
             rf"    \label{{tab:ins3d-mc-{scenario.replace('_', '-')}-{path}}}",
             r"    \small",
             r"    \begin{tabular}{l cc cc ccc}", r"        \toprule",
             r"        & \multicolumn{2}{c}{Position RMSE [m]} & \multicolumn{2}{c}{RMSE [$^\circ$]}"
             r" & \multicolumn{3}{c}{ANEES} \\",
             r"        \cmidrule(lr){2-3} \cmidrule(lr){4-5} \cmidrule(lr){6-8}",
             r"        Estimator & all & outage & attitude & yaw & position & attitude & full \\"]
    width_of = {key: digits(np.concatenate([np.asarray(summary[n][key], float) for n in NAMES]))
                for key in columns}
    for group in (("EKF", "UKF", "IEKF"), ("ERTS", "URTSS", "IEKS")):
        lines.append(r"        \midrule")
        for name in group:
            cells = []
            for key in columns:
                mean, lo, hi = mc.t_interval(np.asarray(summary[name][key], float))
                d = width_of[key]
                cells.append(rf"${mean:.{d}f} \pm {(hi - lo) / 2:.{d}f}$")
            lines.append(f"        {name:6} & " + " & ".join(cells) + r" \\")
    lines += [r"        \bottomrule", r"    \end{tabular}", r"\end{table}"]
    return "\n".join(lines) + "\n"


def save(figure, path):
    figure.savefig(path)
    plt.close(figure)
    print(path)


def main():
    arguments = sys.argv[1:]
    out_dir = OUT_DIR
    if "--out" in arguments:
        i = arguments.index("--out")
        out_dir = Path(arguments[i + 1])
        del arguments[i:i + 2]
    cases = [Path(a).resolve() for a in arguments]
    if not cases:
        sys.exit(__doc__)
    summaries, labels = [], []
    for case_dir in cases:
        scenario, trajectory = case_name(case_dir)
        summary = load(case_dir)
        summaries.append(summary)
        labels.append(SCENARIO_LABELS.get(scenario, scenario))
        folder = out_dir / f"{scenario}_{trajectory}"
        folder.mkdir(parents=True, exist_ok=True)
        save(position_rmse_figure(summary), folder / "position_rmse.pdf")
        save(nees_figure(summary), folder / "nees.pdf")
        save(per_run_figure(summary), folder / "per_run.pdf")
        tex = table_tex(summary, scenario, trajectory)
        (folder / "table.tex").write_text(tex)
        compile_table(tex, folder / "table.pdf")
        print(folder / "table.tex")
    if len(summaries) > 1:
        save(scenario_figure(summaries, labels), out_dir / "scenarios.pdf")


if __name__ == "__main__":
    main()
