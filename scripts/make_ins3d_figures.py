#!/usr/bin/env python3
"""Every 3-D INS result figure in one go, sorted into the folders of Proposed_Figures.

usage: make_ins3d_figures.py [--out DIR]

Runs plot_ins3d_monte_carlo.py, plot_ins3d_story.py, plot_ins3d_pairs.py and
plot_ins3d_views.py on the three cases, poor initialization, calibrated and the realistic
dive, then sorts what they wrote into

    1_poor_initialization/  2_calibrated/  3_realistic_dive/  4_comparing_cases/

with 00_overview.pdf, every figure with a heading and what to look at, and README.md. What
is not sorted in goes to _older_versions/. Every case needs its monte_carlo/summary.npy, and
the seed-42 figures its data/ folder, the csv files of the executable or the single_run.npz
of plot_ins3d_views.save_compact_run. The tables need pdflatex.

The default out is ~/Desktop/Proposed_Figures. The four folders, the overview and
_older_versions there are replaced.
"""

import argparse
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from plot_ins3d_method_comparison import (attitude_axes_figure, paths_figure,  # noqa: E402
                                          yaw_vs_reported_figure)
from plot_ins3d_monte_carlo import load  # noqa: E402
from plot_ins3d_views import NAMES, read_run  # noqa: E402

CASES = [HERE.parent / f"results/INS3D/{name}/comparison/figure_eight"
         for name in ("exaggerated_poor_initialization", "post_initialization",
                      "realistic_long_dive")]

P, B, C = ("views/exaggerated_poor_initialization", "views/post_initialization",
           "views/realistic_long_dive")
PA, BA, CA = ("exaggerated_poor_initialization_figure_eight", "post_initialization_figure_eight",
              "realistic_long_dive_figure_eight")

SECTIONS = [
    ("1_poor_initialization", "1. Poor initialization: where UKF and IEKF are stronger",
     "86 deg heading error at the start, a magnetometer fix only every 30--60 s, GNSS denied "
     "45--255 s. The only case where the methods differ. 100 runs unless marked seed 42.", [
        ("comparisons/5_all_three.pdf", "01_all_three_over_time.pdf", "All three methods over time",
         "Left filters, right smoothers. Rows: yaw error, position error, and actual error divided by "
         "the reported error (1 = honest). Order is EKF worst, UKF middle, IEKF best; the IEKS is the "
         "only one at 1."),
        ("comparisons/1_ekf_vs_ukf.pdf", "02_ekf_vs_ukf_over_time.pdf", "EKF vs UKF over time",
         "Same layout, two lines per panel. The UKF recovers heading faster and reaches 17 m peak "
         "position error instead of 28 m."),
        ("comparisons/2_ekf_vs_ukf_runs.pdf", "03_ekf_vs_ukf_per_run.pdf", "EKF vs UKF, run by run",
         "One point per run. Below the diagonal the UKF beat the EKF in that run (85/100 position, "
         "95/100 attitude). The points far above are the UKF's own bad runs."),
        ("comparisons/3_ukf_vs_iekf.pdf", "04_ukf_vs_iekf_over_time.pdf", "UKF vs IEKF over time",
         "The IEKF is ahead during the outage, and the IEKS is far ahead of the URTSS."),
        ("comparisons/4_ukf_vs_iekf_runs.pdf", "05_ukf_vs_iekf_per_run.pdf", "UKF vs IEKF, run by run",
         "IEKF better in 71/100 runs on position; IEKS better than URTSS in 86/100 and in ANEES 98/100. "
         "The IEKF has no bad tail."),
        ("comparisons/6_all_three_runs.pdf", "06_spread_over_runs.pdf", "Spread over the 100 runs",
         "A box per method: median, quartiles, 5--95 %. The boxes shrink from EKF to IEKF; the IEKS "
         "box sits on ANEES = 3."),
        (f"{PA}/position_rmse.pdf", "07_position_error_vs_reported.pdf",
         "Position error against the reported error",
         "Solid: actual RMSE, dashed: what the method reports. A gap means overconfidence."),
        (f"{PA}/yaw_vs_reported.pdf", "08_yaw_vs_reported.pdf", "Yaw error against the reported yaw error",
         "One panel per method, the same reading as above for heading."),
        (f"{PA}/nees.pdf", "09_nees_over_time.pdf", "Consistency (NEES) over time",
         "Grey band: where a consistent method lies. Only the IEKS stays in it."),
        (f"{PA}/attitude_per_axis.pdf", "10_attitude_per_axis.pdf", "Attitude error per axis",
         "Roll and pitch are fine for all; the problem is entirely in yaw."),
        (f"{P}/axes_extended.pdf", "11_every_axis_extended.pdf", "Every axis, EKF and ERTS",
         "Position, velocity and attitude per axis, actual (solid) against reported (dashed)."),
        (f"{P}/axes_iterated.pdf", "12_every_axis_iterated.pdf", "Every axis, IEKF and IEKS",
         "The same for the iterated methods; the solid and dashed lines are much closer."),
        (f"{P}/path_plan.pdf", "13_path_from_above_seed42.pdf", "Path from above, seed 42",
         "Top: whole path per family. Bottom: zoom on the moment of the largest EKF error, with 95 % "
         "ellipses."),
        (f"{PA}/paths_extended_vs_unscented_seed42.pdf", "14_paths_3d_ekf_vs_ukf_seed42.pdf",
         "Paths in 3-D, EKF and UKF, seed 42", "Truth in black."),
        (f"{PA}/paths_unscented_vs_iterated_seed42.pdf", "15_paths_3d_ukf_vs_iekf_seed42.pdf",
         "Paths in 3-D, UKF and IEKF, seed 42", "Truth in black."),
        (f"{P}/errors_extended.pdf", "16_errors_ekf_seed42.pdf", "Error per axis with 95 % band, EKF and ERTS, seed 42",
         "Single run in the report's layout."),
        (f"{P}/errors_unscented.pdf", "17_errors_ukf_seed42.pdf", "Error per axis, UKF and URTSS, seed 42", ""),
        (f"{P}/errors_iterated.pdf", "18_errors_iekf_seed42.pdf", "Error per axis, IEKF and IEKS, seed 42", ""),
        (f"{P}/biases.pdf", "19_biases_seed42.pdf", "Bias estimates, seed 42",
         "True (dashed) and estimated accelerometer and gyro biases, EKF and ERTS."),
        (f"{PA}/table.pdf", "20_table.pdf", "Table: all six methods",
         "Accuracy and consistency, mean and 95 % interval over the runs. The .tex is next to it."),
    ]),
    ("2_calibrated", "2. Calibrated: every method performs well",
     "Correct start drawn from a small calibration uncertainty, a magnetometer every 0.2--0.5 s, "
     "GNSS denied 45--255 s. All six methods are consistent and within 1 % of each other, so most "
     "figures show the extended pair only.", [
        ("story/4_calibrated.pdf", "01_overview.pdf", "Overview",
         "Columns: the three families. Rows: position error, yaw error (solid actual, dashed reported) "
         "and position NEES in its band. The three columns look the same: that is the result."),
        (f"{B}/path_plan.pdf", "02_path_from_above_seed42.pdf", "Path from above, seed 42",
         "The zoom at 229 s: about 1.5--2 m off, truth inside the 95 % ellipses."),
        (f"{B}/paths_3d.pdf", "03_paths_3d_seed42.pdf", "Paths in 3-D, seed 42", ""),
        (f"{B}/axes_extended.pdf", "04_every_axis.pdf", "Every axis, EKF and ERTS",
         "Only the horizontal position grows in the outage; depth stays at 0.07 m."),
        (f"{B}/errors_extended.pdf", "05_errors_seed42.pdf", "Error per axis with 95 % band, seed 42",
         "EKF and ERTS; the unscented and iterated versions are in _older_versions and look the same."),
        (f"{B}/biases.pdf", "06_biases_seed42.pdf", "Bias estimates, seed 42",
         "Note the drift of the true biases: this case keeps the exaggerated IMU, so the biases still "
         "have to be estimated during the dive."),
        (f"{BA}/table.pdf", "07_table.pdf", "Table: all six methods", ""),
    ]),
    ("3_realistic_dive", "3. Realistic 30 min dive: barely any difference",
     "STIM300 IMU, Nucleus1000 DVL, standalone GNSS, calibrated start, GNSS denied 60--1740 s. "
     "Full 1800 s in this folder.", [
        ("story/5_realistic.pdf", "01_overview.pdf", "Overview, full 1800 s",
         "Same layout as the calibrated overview. The position error stays flat at about 0.35 m over "
         "the 28 min outage."),
        (f"{C}/path_plan.pdf", "02_path_from_above_seed42.pdf", "Path from above, seed 42",
         "The zoom at 1265 s: about 0.6 m off, inside the ellipses."),
        (f"{C}/paths_3d.pdf", "03_paths_3d_seed42.pdf", "Paths in 3-D, seed 42", ""),
        (f"{C}/axes_extended.pdf", "04_every_axis.pdf", "Every axis, EKF and ERTS", ""),
        (f"{C}/errors_extended.pdf", "05_errors_seed42.pdf", "Error per axis with 95 % band, seed 42",
         "The yaw error leaves its band around 1000--1500 s: the reason the attitude ANEES is a little "
         "high (3.5 and 4.1)."),
        (f"{C}/biases.pdf", "06_biases_seed42.pdf", "Bias estimates, seed 42", ""),
        (f"{CA}/table.pdf", "07_table.pdf", "Table: all six methods", ""),
    ]),
    ("4_comparing_cases", "4. The three cases side by side",
     "The realistic dive is cut to its first 300 s here, so all three are read on the same window.", [
        ("scenarios.pdf", "01_cases_side_by_side.pdf", "The three cases side by side",
         "Position error, attitude error and position ANEES of every method in every case."),
        ("story/6_difference.pdf", "02_difference_to_ekf.pdf", "Difference to the EKF / ERTS over time",
         "In percent. Poor initialization on a -100 to +50 % scale; calibrated and realistic share "
         "±3 %, where the lines sit on 0."),
        ("views/phases.pdf", "03_phases.pdf", "Before, during and after the outage",
         "One column per case; the realistic dive's worst phase is the first minute, not the outage."),
        ("views/phases_table.pdf", "04_phases_table.pdf", "Table: the three phases",
         "Position RMSE, attitude RMSE and position ANEES per phase, every method, every case."),
        ("views/smoother_gain.pdf", "05_smoother_gain.pdf", "What the smoother adds",
         "Smoother error divided by filter error; below 1 the smoother helps."),
        ("views/anis.pdf", "06_measurement_consistency.pdf", "Measurement consistency (ANIS)",
         "Per sensor, divided by its expected value. Poor initialization: GNSS and magnetometer are "
         "off, most for the EKF. Other cases: every dot on 1."),
        ("views/bias_learning.pdf", "07_bias_errors.pdf", "Bias errors over time",
         "Lines of identical methods lie on top of each other, so only the last one drawn shows: "
         "the IEKF for the filters and the IEKS for the smoothers."),
        ("story/7_table.pdf", "08_summary_table.pdf", "Table: the three cases",
         "Every method, with the median change against the extended method and the runs won."),
        ("comparisons/7_pairs_table.pdf", "09_pairs_table.pdf", "Table: the methods in pairs",
         "EKF to UKF, UKF to IEKF and EKF to IEKF in every case, with the paired test."),
    ]),
]


def tex_escape(text):
    return text.replace("%", r"\%").replace("&", r"\&").replace("_", r"\_")


def organize(root):
    """Sorts the figures written to root by the plotting scripts into the four folders,
    moves the rest to _older_versions, and writes 00_overview.pdf and README.md."""
    used = set()
    for folder, _, _, items in SECTIONS:
        (root / folder).mkdir(exist_ok=True)
        for source, target, _, _ in items:
            src = root / source
            shutil.move(src, root / folder / target)
            used.add(source)
            tex = src.with_suffix(".tex")
            if tex.exists():
                shutil.move(tex, root / folder / Path(target).with_suffix(".tex"))
                used.add(str(Path(source).with_suffix(".tex")))

    # everything left over goes to _older_versions, keeping its old path
    old = root / "_older_versions"
    for path in sorted(p for p in root.rglob("*") if p.is_file()):
        relative = path.relative_to(root)
        if relative.parts[0] in [s[0] for s in SECTIONS] + ["_older_versions"]:
            continue
        destination = old / relative
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.move(path, destination)
    for directory in sorted((d for d in root.rglob("*") if d.is_dir()), reverse=True):
        if not any(directory.iterdir()):
            directory.rmdir()

    # the overview, every figure with its title and what to look at
    body = []
    for folder, title, intro, items in SECTIONS:
        body.append(rf"\section*{{{tex_escape(title)}}}")
        body.append(rf"\noindent\textit{{Folder {tex_escape(folder)}/.}} {tex_escape(intro)}")
        for _, target, heading, text in items:
            body.append(r"\begin{figure}[H]\centering")
            body.append(rf"\includegraphics[width=\linewidth,height=0.62\textheight,keepaspectratio]"
                        rf"{{{folder}/{target}}}")
            body.append(rf"\caption*{{\textbf{{{tex_escape(heading)}}} \quad "
                        rf"\texttt{{\small {tex_escape(target)}}}\\ {tex_escape(text)}}}")
            body.append(r"\end{figure}")
        body.append(r"\clearpage")
    document = "\n".join([
        r"\documentclass[11pt]{article}",
        r"\usepackage[a4paper,margin=25mm]{geometry}",
        r"\usepackage{graphicx,float,caption}",
        r"\captionsetup{justification=raggedright,singlelinecheck=false,font=small}",
        r"\setlength{\parindent}{0pt}",
        r"\begin{document}",
        r"{\LARGE 3D INS results, all figures}\par\medskip",
        r"Monte Carlo of 100 runs (seeds 42--141) on the figure-eight, unless a figure says seed 42. "
        r"Colours as in the thesis: EKF orange, ERTS red, UKF teal, URTSS blue, IEKF purple, "
        r"IEKS green; smoothers are drawn thicker than filters.\par\medskip",
        r"\begin{enumerate}",
        *[rf"\item {tex_escape(t)} \hfill \texttt{{{tex_escape(f)}/}}" for f, t, _, _ in SECTIONS],
        r"\end{enumerate}",
        r"Older and duplicate versions are kept in \texttt{\_older\_versions/}.",
        r"\clearpage",
        *body,
        r"\end{document}", ""])
    with tempfile.TemporaryDirectory() as scratch:
        source = Path(scratch) / "overview.tex"
        source.write_text(document)
        for _ in range(2):
            subprocess.run(["pdflatex", "-interaction=nonstopmode", "-halt-on-error",
                            f"-output-directory={scratch}", str(source)], cwd=root, check=True,
                           stdout=subprocess.DEVNULL)
        shutil.move(Path(scratch) / "overview.pdf", root / "00_overview.pdf")

    readme = ["# 3D INS figures", "",
              "Open `00_overview.pdf` first: every figure with a heading and what to look at.", ""]
    for folder, title, intro, items in SECTIONS:
        readme += [f"## {folder}/ — {title.split('. ', 1)[1]}", "", intro.replace("--", "–"), ""]
        readme += [f"- `{target}` — {heading}" for _, target, heading, _ in items]
        readme.append("")
    readme += ["`_older_versions/` holds duplicates and superseded versions, nothing in it is needed.", "",
               "`_regenerate/` holds the scripts and data to redraw everything, see its README.md.", ""]
    (root / "README.md").write_text("\n".join(readme))


def poor_case_extras(case_dir, root):
    """The figures of the poor case that come from plot_ins3d_method_comparison."""
    out = root / PA
    out.mkdir(parents=True, exist_ok=True)
    summary = load(case_dir)
    for name, figure in (("yaw_vs_reported", yaw_vs_reported_figure(summary)),
                         ("attitude_per_axis", attitude_axes_figure(summary))):
        figure.savefig(out / f"{name}.pdf")
        plt.close(figure)
    truth, runs = read_run(case_dir / "data", NAMES)
    paths = {n: runs[n]["x"][:, :3] for n in NAMES}
    for name, grid in (("paths_extended_vs_unscented_seed42", (("EKF", "UKF"), ("ERTS", "URTSS"))),
                       ("paths_unscented_vs_iterated_seed42", (("UKF", "IEKF"), ("URTSS", "IEKS")))):
        figure = paths_figure(truth[:, :3], paths, grid)
        figure.savefig(out / f"{name}.pdf")
        plt.close(figure)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--out", type=Path, default=Path.home() / "Desktop/Proposed_Figures")
    args = parser.parse_args()
    cases = [str(c) for c in CASES]
    with tempfile.TemporaryDirectory() as scratch:
        root = Path(scratch)
        for script, out in (("plot_ins3d_monte_carlo.py", root), ("plot_ins3d_story.py", root / "story"),
                            ("plot_ins3d_pairs.py", root / "comparisons"),
                            ("plot_ins3d_views.py", root / "views")):
            print(f"{script}", flush=True)
            subprocess.run([sys.executable, str(HERE / script), "--out", str(out), *cases],
                           check=True, stdout=subprocess.DEVNULL)
        poor_case_extras(CASES[0], root)
        organize(root)
        args.out.mkdir(parents=True, exist_ok=True)
        for item in [s[0] for s in SECTIONS] + ["_older_versions", "00_overview.pdf", "README.md"]:
            target = args.out / item
            if target.is_dir():
                shutil.rmtree(target)
            elif target.exists():
                target.unlink()
            shutil.move(root / item, target)
    print(f"figures in {args.out}, open 00_overview.pdf")


if __name__ == "__main__":
    main()
