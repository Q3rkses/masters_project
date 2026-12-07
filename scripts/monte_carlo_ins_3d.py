#!/usr/bin/env python3
"""Monte Carlo over seeds for the 3-D strapdown INS cases.

Every case (a folder with a config.yaml) is run once per seed, and every
estimator the case runs is logged, filters and smoothers alike. Only the seed
changes between runs, so a prior error that a case sets on purpose (the 89 deg
attitude error of the poor initialization cases) is the same in every run.

A single run writes about 750 MB of csv, so each run is reduced to the numbers
below as soon as it finishes and its csv files are deleted. What is kept per
case goes to <case>/monte_carlo/: stats.txt, data/per_run.csv with one row per
seed, and summary.npy with the per-timestep averages, from which --skip-run
rebuilds the report.

Per estimator and timestep the summary holds, averaged over the runs, the
position RMSE, the root of the mean position trace(P), the attitude and yaw
RMSE, the RMSE and reported standard deviation of each of the 15 error-state
components, and the NEES of the position, the velocity, the attitude and the
full 15-D error state.

usage: monte_carlo_ins_3d.py [--skip-run] [--jobs N] [--runs N] case_dir [case_dir ...]

--runs N runs the seeds 42 up to 42 + N - 1 (default 100, so 42 to 141). The executable is build/kalman_filtering_and_smoothing
unless KF_EXECUTABLE names another, and the runs are written to a temporary folder
under TMPDIR, which should be on disk: a run is 750 MB, times --jobs.
"""

import os
import re
import subprocess
import sys
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy.stats import chi2, t as student_t

PROJECT = Path(__file__).resolve().parent.parent
EXECUTABLE = Path(os.environ.get("KF_EXECUTABLE", PROJECT / "build" / "kalman_filtering_and_smoothing"))
FIRST_SEED = 42
RUNS = 100  # seeds 42 up to and including 141

STATE_DIM = 16
ERROR_DIM = 15
POSITION = slice(0, 3)
VELOCITY = slice(3, 6)
QUATERNION = slice(6, 10)
ACCEL_BIAS = slice(10, 13)
GYRO_BIAS = slice(13, 16)
POSITION_ERR = slice(0, 3)
ATTITUDE_ERR = slice(6, 9)
CONFIDENCE = 0.95

# filter and smoother of each csv prefix
PAIRS = {"ekf_": ("EKF", "ERTS"), "ukf_": ("UKF", "URTSS"),
         "iekf_": ("IEKF", "ERTS (IEKF)"), "ieks_": ("IEKF", "IEKS")}
SENSORS = {"GNSS": ("gnss_fixes", 3), "magnetometer": ("magnetometer_fixes", 1),
           "DVL": ("dvl_fixes", 3), "altimeter": ("altimeter_fixes", 1)}
NEES_PARTS = {"position": (POSITION_ERR, 3), "velocity": (slice(3, 6), 3),
              "attitude": (ATTITUDE_ERR, 3), "full": (slice(0, ERROR_DIM), ERROR_DIM)}


# --- configs -----------------------------------------------------------------

def number(text, key):
    match = re.search(rf"^{key}:\s*([-+0-9.eE]+)", text, flags=re.M)
    return float(match.group(1)) if match else None


def denied_window(text):
    start, end = number(text, "gnss_denied_start"), number(text, "gnss_denied_end")
    return (start, end) if start is not None and end is not None else None


# --- geometry ----------------------------------------------------------------

def quaternion_product(a, b):
    """Hamilton product of quaternions [w, x, y, z], row by row."""
    aw, av = a[:, :1], a[:, 1:]
    bw, bv = b[:, :1], b[:, 1:]
    return np.hstack([aw * bw - np.sum(av * bv, axis=1, keepdims=True),
                      aw * bv + bw * av + np.cross(av, bv)])


def attitude_error(q_true, q_est):
    """Rotation vector Log(q_est^* q_true), the body-frame attitude error the
    covariance describes, taking the shorter of q and -q."""
    delta = quaternion_product(q_est * np.array([1.0, -1.0, -1.0, -1.0]), q_true)
    delta = np.where(delta[:, :1] < 0, -delta, delta)
    vector_norm = np.linalg.norm(delta[:, 1:], axis=1, keepdims=True)
    angle = 2 * np.arctan2(vector_norm, delta[:, :1])
    return angle * delta[:, 1:] / np.maximum(vector_norm, 1e-15)


def yaw(q):
    w, x, y, z = q.T
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def error_state(x_true, x):
    """The 15-D error [dp, dv, dtheta, db_a, db_g] of an estimate."""
    return np.hstack([x_true[:, POSITION] - x[:, POSITION],
                      x_true[:, VELOCITY] - x[:, VELOCITY],
                      attitude_error(x_true[:, QUATERNION], x[:, QUATERNION]),
                      x_true[:, ACCEL_BIAS] - x[:, ACCEL_BIAS],
                      x_true[:, GYRO_BIAS] - x[:, GYRO_BIAS]])


def nees(error, P):
    """NEES at every step, NaN where P is not positive definite."""
    values = np.full(len(error), np.nan)
    valid = np.linalg.eigvalsh(P).min(axis=-1) > 0
    values[valid] = np.einsum("ti,ti->t", error[valid],
                              np.linalg.solve(P[valid], error[valid][..., None])[..., 0])
    return values


# --- one run -----------------------------------------------------------------

def read_table(path):
    with open(path) as handle:
        header = handle.readline().strip().split(",")
    data = np.loadtxt(path, delimiter=",", skiprows=1, ndmin=2)
    return {name: i for i, name in enumerate(header)}, data


def estimate(path, kind):
    index, data = read_table(path)
    x = data[:, [index[f"x_{kind}_{i}"] for i in range(STATE_DIM)]]
    P = data[:, [index[f"P_{kind}_{i}_{j}"] for i in range(ERROR_DIM) for j in range(ERROR_DIM)]]
    return x, P.reshape(-1, ERROR_DIM, ERROR_DIM)


def statistics(x_true, x, P):
    error = error_state(x_true, x)
    result = {
        "distance": np.linalg.norm(error[:, POSITION_ERR], axis=1),
        "attitude": np.degrees(np.linalg.norm(error[:, ATTITUDE_ERR], axis=1)),
        "yaw": np.degrees(np.angle(np.exp(1j * (yaw(x[:, QUATERNION]) - yaw(x_true[:, QUATERNION]))))),
        "trace": np.trace(P[:, POSITION_ERR, POSITION_ERR], axis1=1, axis2=2),
        # every error-state component and its reported variance, for per-axis figures
        "error_components": error,
        "variance_components": np.diagonal(P, axis1=1, axis2=2).copy(),
    }
    for part, (block, _) in NEES_PARTS.items():
        result[f"nees_{part}"] = nees(error[:, block], P[:, block, block])
    return result


def nis_of(path, dim):
    if not path.exists():
        return np.zeros(0)
    index, data = read_table(path)
    if len(data) == 0 or data.shape[1] == 0:
        return np.zeros(0)
    nu = data[:, [index[f"innovation_{i}"] for i in range(dim)]]
    S = data[:, [index[f"S_{i}_{j}"] for i in range(dim) for j in range(dim)]].reshape(-1, dim, dim)
    return np.einsum("ti,ti->t", nu, np.linalg.solve(S, nu[..., None])[..., 0])


def reduce_run(result, inside):
    """One estimator of one run, cut down to what the summary needs: the per-run
    averages over time, and the per-timestep terms that are averaged over the runs.
    Keeping whole runs instead would take 55 MB each."""
    distance, attitude, heading = result["distance"], result["attitude"], result["yaw"]
    reduced = {
        "terms": {"distance_sq": distance ** 2, "trace": result["trace"],
                  "attitude_sq": attitude ** 2, "yaw_sq": heading ** 2,
                  "components_sq": result["error_components"] ** 2,
                  "variances": result["variance_components"]},
        "rmse": np.sqrt(np.mean(distance ** 2)),
        "mae": np.mean(distance),
        "outage_rmse": np.sqrt(np.mean(distance[inside] ** 2)) if inside.any() else None,
        "attitude_rmse": np.sqrt(np.mean(attitude ** 2)),
        "attitude_mae": np.mean(attitude),
        "yaw_rmse": np.sqrt(np.mean(heading ** 2)),
    }
    for part in NEES_PARTS:
        values = result[f"nees_{part}"]
        valid = ~np.isnan(values)
        reduced["terms"][f"nees_{part}"] = np.where(valid, values, 0.0)
        reduced["terms"][f"nees_{part}_count"] = valid.astype(float)
        reduced[f"anees_{part}"] = np.mean(values[valid]) if valid.any() else np.nan
        reduced[f"dropped_{part}"] = int(np.sum(~valid))
    return reduced


def run_one(job):
    """Runs one seed of one case, and keeps only what is needed."""
    case_dir, seed = job
    base = (case_dir / "config.yaml").read_text()
    dt, denied = number(base, "dt"), denied_window(base)
    with tempfile.TemporaryDirectory(prefix="mc_ins3d_") as scratch:
        run_dir = Path(scratch)
        (run_dir / "config.yaml").write_text(re.sub(r"^seed:.*$", f"seed: {seed}", base, flags=re.M))
        subprocess.run([EXECUTABLE, run_dir], check=True,
                       stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
        data = run_dir / "data"
        _, truth = read_table(data / "truth.csv")
        x_true = truth[:, 1:STATE_DIM + 1]
        t = np.arange(len(x_true)) * dt
        inside = (t >= denied[0]) & (t <= denied[1]) if denied else np.zeros(len(t), bool)

        estimators, nis = {}, {}
        for prefix, (filter_name, smoother_name) in PAIRS.items():
            if not (data / f"{prefix}filter.csv").exists():
                continue
            for kind, name, file in (("updated", filter_name, "filter"),
                                     ("smoothed", smoother_name, "smoother")):
                x, P = estimate(data / f"{prefix}{file}.csv", kind)
                estimators[name] = reduce_run(statistics(x_true, x, P), inside)
            nis[filter_name] = {}
            for sensor, (file, dim) in SENSORS.items():
                values = nis_of(data / f"{prefix}{file}.csv", dim)
                nis[filter_name][sensor] = np.mean(values) if len(values) else np.nan
    print(f"  seed {seed} done", flush=True)
    return {"estimators": estimators, "nis": nis}


# --- statistics --------------------------------------------------------------

def t_interval(per_run):
    per_run = per_run[~np.isnan(per_run)]
    mean = per_run.mean()
    se = per_run.std(ddof=1) / np.sqrt(len(per_run))
    half = student_t.ppf(0.5 + CONFIDENCE / 2, len(per_run) - 1) * se
    return mean, mean - half, mean + half


def verdict(low, high, expected):
    if high < expected:
        return "underconfident"
    if low > expected:
        return "overconfident"
    return "consistent"


PER_RUN_FIELDS = ["rmse", "mae", "outage_rmse", "attitude_rmse", "attitude_mae", "yaw_rmse"] + \
                 [f"anees_{part}" for part in NEES_PARTS]


def summarise(runs, dt, denied):
    """Averages the reduced runs as they come in, so only one is held at a time."""
    sums, per_run, dropped, nis, count = {}, {}, {}, {}, 0
    for run in runs:
        count += 1
        for name, reduced in run["estimators"].items():
            if name not in sums:
                sums[name] = {field: np.zeros_like(term) for field, term in reduced["terms"].items()}
                per_run[name] = {field: [] for field in PER_RUN_FIELDS}
                dropped[name] = dict.fromkeys(NEES_PARTS, 0)
            for field, term in reduced["terms"].items():
                sums[name][field] += term
            for field in PER_RUN_FIELDS:
                per_run[name][field].append(reduced[field])
            for part in NEES_PARTS:
                dropped[name][part] += reduced[f"dropped_{part}"]
        for filter_name, sensors in run["nis"].items():
            for sensor, value in sensors.items():
                nis.setdefault((filter_name, sensor), []).append(value)

    names = list(sums)
    timesteps = len(sums[names[0]]["distance_sq"])
    summary = {"dt": dt, "runs": count, "timesteps": timesteps,
               "estimators": names, "denied": denied}
    for name in names:
        mean = {field: total / count for field, total in sums[name].items()}
        entry = {
            # per timestep, over the runs
            "rmse_t": np.sqrt(mean["distance_sq"]),
            "sigma_t": np.sqrt(mean["trace"]),
            "attitude_rmse_t": np.sqrt(mean["attitude_sq"]),
            "yaw_rmse_t": np.sqrt(mean["yaw_sq"]),
            # timesteps x 15, per error-state component
            "component_rmse_t": np.sqrt(mean["components_sq"]),
            "component_sigma_t": np.sqrt(mean["variances"]),
        }
        # per run, over time
        for field in PER_RUN_FIELDS:
            entry[field] = None if field == "outage_rmse" and not denied else np.array(per_run[name][field])
        for part in NEES_PARTS:
            with np.errstate(invalid="ignore", divide="ignore"):
                entry[f"nees_{part}_t"] = sums[name][f"nees_{part}"] / sums[name][f"nees_{part}_count"]
            entry[f"dropped_{part}"] = dropped[name][part]
        summary[name] = entry
    summary["nis"] = {key: np.array(values) for key, values in nis.items()}
    return summary


def report(summary, case_dir):
    M, denied = summary["runs"], summary["denied"]
    names = summary["estimators"]
    lines = [f"{case_dir.parent.name}/{case_dir.name}",
             f"{M} runs (seeds {summary['seeds'][0]} to {summary['seeds'][-1]}), "
             f"{summary['timesteps']} timesteps, dt {summary['dt']} s", ""]

    def mean_std(values):
        return f"{np.mean(values):8.4f} +- {np.std(values, ddof=1):7.4f}"

    lines.append("accuracy, mean +- std over runs of each run's time average:")
    header = f"  {'':14}{'RMSE pos [m]':>22}{'MAE pos [m]':>22}"
    if denied:
        header += f"{'outage RMSE pos [m]':>24}"
    header += f"{'RMSE att [deg]':>22}{'MAE att [deg]':>22}{'RMSE yaw [deg]':>22}"
    lines.append(header)
    for name in names:
        e = summary[name]
        row = f"  {name:14}{mean_std(e['rmse']):>22}{mean_std(e['mae']):>22}"
        if denied:
            row += f"{mean_std(e['outage_rmse']):>24}"
        row += f"{mean_std(e['attitude_rmse']):>22}{mean_std(e['attitude_mae']):>22}{mean_std(e['yaw_rmse']):>22}"
        lines.append(row)

    for part, (_, dof) in NEES_PARTS.items():
        low, high = chi2.ppf([(1 - CONFIDENCE) / 2, (1 + CONFIDENCE) / 2], dof * M) / M
        lines += ["", f"{part} NEES (dof {dof}): ANEES mean and 95% t-interval over runs, "
                      f"and the share of timesteps the run-averaged NEES is inside [{low:.3f}, {high:.3f}]:"]
        for name in names:
            e = summary[name]
            mean, lo, hi = t_interval(e[f"anees_{part}"])
            curve = e[f"nees_{part}_t"]
            share = np.mean((curve >= low) & (curve <= high)) * 100
            dropped = f", {e[f'dropped_{part}']} steps dropped" if e[f"dropped_{part}"] else ""
            lines.append(f"  {name:14}{mean:9.4f}  [{lo:8.4f}, {hi:8.4f}]  {share:5.1f}% inside"
                         f"  -> {verdict(lo, hi, dof)}{dropped}")

    lines += ["", "ANIS (expected = measurement dimension), mean and 95% t-interval over runs:"]
    for (filter_name, sensor), per_run in summary["nis"].items():
        if np.all(np.isnan(per_run)):
            continue
        dim = SENSORS[sensor][1]
        mean, lo, hi = t_interval(per_run)
        lines.append(f"  {sensor + ' ' + filter_name:22}{mean:9.4f}  [{lo:8.4f}, {hi:8.4f}]"
                     f"  expected {dim}  -> {verdict(lo, hi, dim)}")
    return "\n".join(lines) + "\n"


def write_per_run(summary, path):
    slug = lambda name: re.sub(r"[^a-z0-9]+", "_", name.lower()).strip("_")
    header, columns = ["seed"], [np.array(summary["seeds"])]
    fields = ["rmse", "mae"] + (["outage_rmse"] if summary["denied"] else []) + \
             ["attitude_rmse", "attitude_mae", "yaw_rmse"] + [f"anees_{part}" for part in NEES_PARTS]
    for name in summary["estimators"]:
        for field in fields:
            header.append(f"{slug(name)}_{field}")
            columns.append(summary[name][field])
    for (filter_name, sensor), per_run in summary["nis"].items():
        if not np.all(np.isnan(per_run)):
            header.append(f"{slug(filter_name)}_anis_{slug(sensor)}")
            columns.append(per_run)
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savetxt(path, np.column_stack(columns), delimiter=",", header=",".join(header),
               comments="", fmt=["%d"] + ["%.6g"] * (len(header) - 1))


# --- driver ------------------------------------------------------------------

def option(arguments, flag, default):
    if flag not in arguments:
        return default
    i = arguments.index(flag)
    value = int(arguments[i + 1])
    del arguments[i:i + 2]
    return value


def main():
    arguments = sys.argv[1:]
    skip_run = "--skip-run" in arguments
    jobs = option(arguments, "--jobs", 6)
    runs = option(arguments, "--runs", RUNS)
    seeds = list(range(FIRST_SEED, FIRST_SEED + runs))
    cases = [Path(a).resolve() for a in arguments if not a.startswith("--")]
    if not cases:
        sys.exit(__doc__)

    with ProcessPoolExecutor(max_workers=jobs) as pool:
        for case_dir in cases:
            text = (case_dir / "config.yaml").read_text()
            out_dir = case_dir / "monte_carlo"
            summary_path = out_dir / "summary.npy"
            if skip_run:
                summary = np.load(summary_path, allow_pickle=True).item()
            else:
                print(f"{case_dir}: {len(seeds)} runs", flush=True)
                results = pool.map(run_one, [(case_dir, seed) for seed in seeds])
                summary = summarise(results, number(text, "dt"), denied_window(text))
                summary["seeds"] = seeds
                out_dir.mkdir(parents=True, exist_ok=True)
                np.save(summary_path, summary, allow_pickle=True)
            text = report(summary, case_dir)
            (out_dir / "stats.txt").write_text(text)
            write_per_run(summary, out_dir / "data" / "per_run.csv")
            print(text, flush=True)


if __name__ == "__main__":
    main()
