"""Plot one or more experiment CSV files with a headless backend."""
import argparse
from collections import defaultdict
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from nav_experiment_lib import read_results


def plot(paths, out):
    groups = defaultdict(list)
    for path in paths:
        for row in read_results(path):
            groups[row.controller].append(row)
    if not groups:
        raise ValueError("No experiment rows")
    fig, axes = plt.subplots(1, 3, figsize=(12, 4), constrained_layout=True)
    names = sorted(groups)
    for i, name in enumerate(names, 1):
        successes = [r for r in groups[name] if r.status == "SUCCEEDED"]
        axes[0].bar(i, 100 * len(successes) / len(groups[name]))
        for ax, metric in zip(axes[1:], ("sim_s", "xy_err_m")):
            values = [getattr(r, metric) for r in successes if getattr(r, metric) is not None]
            if values:
                ax.boxplot(values, positions=[i])
    axes[0].set_ylim(0, 100)
    for ax, title in zip(axes, ("Success (%)", "Successful travel time (sim s)", "Successful position error (m)")):
        ax.set_title(title)
        ax.set_xticks(range(1, len(names)+1), names)
        ax.set_xlim(.5, len(names)+.5)
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", nargs="+", type=Path)
    parser.add_argument("--out", type=Path, default=Path("results/nav/comparison.png"))
    args = parser.parse_args()
    plot(args.csv, args.out)
