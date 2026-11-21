"""Layout and CSV helpers for repeatable Nav2 experiments."""
import csv
from collections import defaultdict
from dataclasses import asdict, dataclass, fields
from pathlib import Path
from statistics import mean, median
import math

import yaml

LAYOUT = Path(__file__).resolve().parents[2] / "ros2_ws/src/hospital_sim/config/hospital_layout.yaml"
DEFAULT_GOALS = "waiting_room,pharmacy,home"
METRICS = ("sim_s", "wall_s", "xy_err_m", "yaw_err_rad", "odom_dist_m")


def load_goals(layout_path, names):
    with open(layout_path) as stream:
        locations = yaml.safe_load(stream)["locations"]
    goals = []
    for name in names:
        name = name.strip()
        if name not in locations:
            raise ValueError(f"Unknown layout location: {name!r}")
        x, y, yaw = locations[name]
        goals.append((name, float(x), float(y), float(yaw)))
    return goals


@dataclass
class Result:
    controller: str
    lap: int
    goal: str
    status: str
    error_code: int | None
    sim_s: float
    wall_s: float
    xy_err_m: float | None
    yaw_err_rad: float | None
    odom_dist_m: float
    vmax: float
    wmax: float
    started_at: str

    @property
    def rtf(self):
        return self.sim_s / self.wall_s if self.wall_s else None


def write_result(stream, result):
    row = asdict(result)
    columns = list(row)
    columns.insert(columns.index("xy_err_m"), "rtf")
    writer = csv.DictWriter(stream, columns)
    if stream.tell() == 0:
        writer.writeheader()
    writer.writerow(dict(row, rtf=result.rtf))
    stream.flush()


def read_results(path):
    with open(path, newline="") as stream:
        for row in csv.DictReader(stream):
            values = {}
            for field in fields(Result):
                raw = row[field.name]
                converter = field.type if field.type in (int, str) else float
                if field.name == "error_code":
                    converter = int
                values[field.name] = converter(raw) if raw else None
            yield Result(**values)


def summarize(results):
    groups = defaultdict(list)
    for row in results:
        groups[row.controller, row.goal].append(row)
    summary = {}
    for key, rows in groups.items():
        successes = [r for r in rows if r.status == "SUCCEEDED"]
        stats = {"success_rate": len(successes) / len(rows)}
        for metric in METRICS:
            values = sorted(getattr(r, metric) for r in successes if getattr(r, metric) is not None)
            stats[metric] = None
            if values:
                pos = .95 * (len(values) - 1)
                lower = math.floor(pos)
                p95 = values[lower] + (values[math.ceil(pos)] - values[lower]) * (pos - lower)
                stats[metric] = (mean(values), median(values), p95)
        summary[key] = stats
    return summary
