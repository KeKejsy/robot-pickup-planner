"""Validate --run-comparisons tables and summarize independent seeds or paired differences."""

import argparse
from itertools import product
from pathlib import Path

import numpy as np
import pandas as pd
from scipy.stats import t


GREEDY = "MultiGreedy + 2-opt"
SA = "SimulatedAnnealing"
GA = "MemeticGA"
ALGORITHMS = [GREEDY, SA, GA]
TYPES = ["heavy_top", "light_bottom", "random"]
COMPONENTS = ["nn_2opt", "ga_local_search", "sa_polish", "pruning", "warm_start"]


def require(condition, message):
    if not condition:
        raise ValueError(message)


def check_grid(df, **axes):
    keys = list(axes)
    expected = set(product(*axes.values()))
    actual = set(df[keys].itertuples(index=False, name=None))
    require(len(df) == len(expected) and actual == expected, f"Missing or duplicate trials for {keys}")


def statistics(series):
    """Two-sided 95% Student interval for the mean. Missing deadlines stay missing."""
    values = series.dropna().to_numpy(dtype=float)
    require(np.isfinite(values).all(), "Non-finite observation")
    n = len(values)
    mean = values.mean() if n else np.nan
    sd = values.std(ddof=1) if n >= 2 else np.nan
    if n >= 2 and np.ptp(values) == 0:
        mean, sd = values[0], 0.0
    half = t.ppf(0.975, n - 1) * sd / np.sqrt(n) if n >= 2 else np.nan
    return dict(valid=n, total=len(series), mean=mean, sample_sd=sd,
                ci95_low=mean - half, ci95_high=mean + half)


def analyze(directory):
    def load(stem):
        return pd.read_csv(directory / f"{stem}.csv", comment="#")

    rows = []

    def add(study, group, method, metric, series):
        rows.append(dict(study=study, group=group, method=method, metric=metric, **statistics(series)))

    def compare_energy(study, group, data):
        paired = data.pivot(index="seed", columns="algorithm", values="energy")
        for name in ALGORITHMS:
            add(study, group, name, "energy", paired[name])
            if name != GREEDY:
                gain = 100 * (paired[GREEDY] - paired[name]) / paired[GREEDY]
                add(study, group, name, "saving_vs_greedy_pct", gain)
        add(study, group, "SA_minus_GA", "energy_difference", paired[SA] - paired[GA])

    runs = load("seeds")
    check_grid(runs, seed=range(42, 54), algorithm=ALGORITHMS)
    require((runs[["energy", "elapsed_ms"]] > 0).all().all(), "Invalid full run")
    require(runs.loc[runs.algorithm == GREEDY, "energy"].nunique() == 1, "Greedy baseline changed")
    compare_energy("seeds", "n200", runs)
    for name in ALGORITHMS:
        add("seeds", "n200", name, "elapsed_ms", runs.loc[runs.algorithm == name, "elapsed_ms"])

    budgets = load("budgets")
    check_grid(budgets, seed=range(42, 54), algorithm=ALGORITHMS, budget_ms=[75, 150, 300])
    joined = budgets.merge(runs, on=["seed", "algorithm"], suffixes=("", "_final"), validate="m:1")
    columns = ["observed_ms", "energy", "iteration"]
    missing = joined.status == "unavailable"
    available = joined[~missing]
    require(joined.loc[missing, columns].isna().all().all() and
            np.isfinite(available[columns]).all().all(), "Inconsistent missing checkpoints")
    require(available.status.isin(["checkpoint", "finished"]).all(), "Invalid checkpoint status")
    require(available.observed_ms.between(0, available.budget_ms).all(), "Post-deadline result")
    require(((joined.status == "finished") == (joined.elapsed_ms <= joined.budget_ms)).all(),
            "Incorrect completion status")
    require((available.energy >= available.energy_final - 1e-6).all(), "Final incumbent regressed")
    finished = joined[joined.status == "finished"]
    require(np.allclose(finished.energy, finished.energy_final, rtol=1e-10), "Incorrect final energy")
    for _, trace in joined.groupby(["seed", "algorithm"]):
        history = trace.sort_values("budget_ms").energy.fillna(np.inf).to_numpy()
        require((history[1:] <= history[:-1] + 1e-6).all(), "Energy regressed across deadlines")
    for ms, data in budgets.groupby("budget_ms"):
        compare_energy("budget", f"{ms}ms", data)

    priority = load("priority")
    require(priority.n.isin([16, 100]).all(), "Unexpected priority case")
    require(np.allclose(100 * (priority.priority_energy / priority.free_energy - 1),
                        priority.penalty_pct, atol=1e-7), "Incorrect priority penalty")
    require(np.allclose(priority["count"] / priority.n, priority.fraction), "Incorrect fraction")
    for n, counts in [(16, [2, 3, 5, 8]), (100, [10, 20, 30, 50])]:
        cases = priority[priority.n == n]
        check_grid(cases, seed=range(1000, 1012), type=TYPES, count=counts)
        require((cases.groupby("seed")[["free_energy", "w_base"]].nunique() == 1).all().all(),
                "Unconstrained baseline changed in the same block")
        for _, group in cases.groupby(["seed", "type"]):
            previous = set()
            for item in group.sort_values("count").itertuples():
                current = {int(i) for i in item.ids.split("|")}
                require(previous < current and len(current) == item.count and
                        min(current) >= 1 and max(current) <= n, "Non-nested priority sets")
                previous = current
        for count, data in cases.groupby("count"):
            group = f"n{n}_k{count}"
            penalties = data.pivot(index="seed", columns="type", values="penalty_pct")
            for name in TYPES:
                add("priority", group, name, "penalty_pct", penalties[name])
            add("priority", group, "heavy_minus_light", "difference_pp",
                penalties["heavy_top"] - penalties["light_bottom"])

    ablations = load("ablation")
    check_grid(ablations, seed=range(2000, 2012), component=COMPONENTS)
    for component, data in ablations.groupby("component"):
        group = f"n{data.n.iloc[0]}"
        require((data[["off_energy", "on_energy", "off_ms", "on_ms"]] > 0).all().all(),
                "Invalid ablation data")
        if component in ("pruning", "warm_start"):
            require(np.allclose(data.on_energy, data.off_energy, rtol=1e-10), "DFS optima differ")
            require((data[["off_nodes", "on_nodes"]] > 0).all().all(), "Missing DFS nodes")
            add("ablation", group, component, "nodes_saved_pct", 100 * (1 - data.on_nodes / data.off_nodes))
        else:
            add("ablation", group, component, "energy_saved_pct", 100 * (1 - data.on_energy / data.off_energy))
        add("ablation", group, component, "extra_ms", data.on_ms - data.off_ms)
    return pd.DataFrame(rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, nargs="?", default=Path("results/comparisons"))
    args = parser.parse_args()
    summary = analyze(args.directory)
    path = args.directory / "summary.csv"
    summary.to_csv(path, index=False, float_format="%.9f", lineterminator="\n")
    print(f"Validated inputs. Wrote {len(summary)} estimates to {path}")
