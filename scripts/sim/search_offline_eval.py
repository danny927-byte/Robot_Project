"""Compare search strategies using geometric estimates (기하 모델 기준 예상치).

From the repository root run python3 scripts/sim/search_offline_eval.py.
Gazebo measurements are needed to compare real visibility and travel.
"""
import argparse
import csv
import math
from pathlib import Path
import random
from statistics import mean, median
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import yaml

from nav_experiment_lib import LAYOUT

# Allow direct execution without building a ROS workspace.
sys.path.insert(0, str(LAYOUT.parents[2] / "delivery_mission"))
from delivery_mission.core.search import STRATEGIES, SearchPlanner, layout_geometry


def simulate(layout, geometry, strategy, target, rounds=2):
    points, seats, walls = geometry
    planner = SearchPlanner(points, strategy, points=points, seats=seats, walls=walls,
                            search_rounds=rounds)
    xy = layout["locations"]["waiting_room"][:2]
    travel = 0.0
    found = False
    while (name := planner.next_point(xy)) is not None:
        destination = points[name][:2]
        travel += math.dist(xy, destination)
        xy = destination
        planner.observe()
        if target in planner.coverage[name]:
            found = True
            break
    return dict(strategy=strategy, target_seat=target, found=found,
                points_visited=len(planner.visited), travel_m=travel,
                rounds=planner.round + 1 if found else planner.round)


def evaluate(layout, trials=None, seed=0):
    geometry = layout_geometry(layout)
    targets = list(geometry[1])
    if not targets:
        raise ValueError("layout has no candidate seats")
    if trials is not None:
        targets = random.Random(seed).choices(targets, k=trials)
    return [simulate(layout, geometry, strategy, target) for strategy in STRATEGIES
            for target in targets]


def report(rows, out):
    out.mkdir(parents=True, exist_ok=True)
    with (out / "comparison.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print("기하 모델 기준 예상치 · Geometric estimates")
    print("strategy found% travel_m(mean/median) points(mean/median)")
    fig, axes = plt.subplots(1, 3, figsize=(10, 3.5), layout="constrained")
    fig.suptitle("Geometric estimates")
    for index, strategy in enumerate(STRATEGIES, 1):
        group = [row for row in rows if row["strategy"] == strategy]
        rate = 100 * mean(row["found"] for row in group)
        distances = [row["travel_m"] for row in group]
        points = [row["points_visited"] for row in group]
        print(f"{strategy} {rate:.1f} {mean(distances):.3f}/{median(distances):.3f} "
              f"{mean(points):.3f}/{median(points):.3f}")
        axes[0].bar(index, rate)
        axes[1].boxplot(distances, positions=[index])
        axes[2].boxplot(points, positions=[index])
    axes[0].set_ylim(0, 100)
    for ax, title in zip(axes, ("Found (%)", "Travel (m)", "Points visited")):
        ax.set_title(title)
        ax.set_xticks([1, 2], STRATEGIES)
        ax.set_xlim(.5, 2.5)
    fig.savefig(out / "comparison.png")
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--layout", type=Path, default=LAYOUT)
    parser.add_argument("--trials", type=int)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--out", type=Path, default=Path("results/search"))
    args = parser.parse_args()
    if args.trials is not None and args.trials < 1:
        parser.error("--trials must be positive")
    with args.layout.open() as stream:
        layout = yaml.safe_load(stream)
    report(evaluate(layout, args.trials, args.seed), args.out)


if __name__ == "__main__":
    main()
