"""Plan observation visits from static geometry and an optional movement cost."""
import math

STRATEGIES = ("fixed", "coverage_cost")
HFOV = 1.047
MAX_RANGE = 6.0


def layout_geometry(layout):
    points = {name: tuple(pose) for name, pose in layout["locations"].items()
              if name.startswith("obs_")}
    seats = {
        name: ((box[0] + box[2]) / 2, (box[1] + box[3]) / 2)
        for name, box in layout["furniture"].items() if name.startswith("waiting_chair_")
    }
    # Use only the declared seat coordinates, without actor names or live poses.
    extra = sorted({tuple(spec["seat"][:2]) for spec in layout.get("people", {}).values()
                    if "seat" in spec} - set(seats.values()))
    seats.update({f"seat_{i}": xy for i, xy in enumerate(extra, 1)})
    return points, seats, layout["walls"]


def _intersects(a, b, c, d):
    def cross(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])

    def overlaps(axis):
        return max(min(a[axis], b[axis]), min(c[axis], d[axis])) <= min(
            max(a[axis], b[axis]), max(c[axis], d[axis]))

    return (overlaps(0) and overlaps(1)
            and cross(a, b, c) * cross(a, b, d) <= 0
            and cross(c, d, a) * cross(c, d, b) <= 0)


def visible_seats(point, seats, walls, hfov=HFOV, max_range=MAX_RANGE):
    x, y, yaw = point
    visible = set()
    for name, (sx, sy) in seats.items():
        dx, dy = sx - x, sy - y
        bearing = math.remainder(math.atan2(dy, dx) - yaw, 2 * math.pi)
        if math.hypot(dx, dy) > max_range or abs(bearing) > hfov / 2 + 1e-12:
            continue
        if not any(_intersects((x, y), (sx, sy), wall[:2], wall[2:]) for wall in walls):
            visible.add(name)
    return visible


class SearchPlanner:
    def __init__(self, observation_points, strategy="fixed", *, points=None, seats=None,
                 walls=(), max_range=MAX_RANGE, search_rounds=2, cost_fn=None):
        if strategy not in STRATEGIES:
            raise ValueError(f"unknown search strategy: {strategy}")
        self.strategy = strategy
        self.order = tuple(observation_points)
        self.search_rounds = search_rounds
        self.points = points or {}
        self.coverage = {
            name: visible_seats(self.points[name], seats or {}, walls, max_range=max_range)
            for name in self.order if name in self.points
        }
        if strategy == "coverage_cost" and len(self.coverage) != len(set(self.order)):
            raise ValueError("coverage_cost requires poses for all observation points")
        self.cost_fn = cost_fn or (lambda xy, point: math.dist(xy, point[:2]))
        self.round = 0
        self.index = 0
        self.current = None
        self.visited = []
        self.seen = set()
        self._round_seen = set()
        self._attempted = set()

    def next_point(self, xy):
        while self.round < self.search_rounds:
            if self.strategy == "fixed":
                choice = self.order[self.index] if self.index < len(self.order) else None
            else:
                candidates = [name for name in self.order if name not in self._attempted
                              and self.coverage[name] - self._round_seen]
                choice = max(candidates, default=None, key=lambda name:
                             len(self.coverage[name] - self._round_seen) /
                             (self.cost_fn(xy, self.points[name]) + 1e-6))
            if choice is not None:
                self.current = choice
                self.index += 1
                self._attempted.add(choice)
                return choice
            self.round += 1
            self.index = 0
            self._round_seen.clear()
            self._attempted.clear()
        self.current = None
        return None

    def observe(self):
        self.visited.append(self.current)
        seats = self.coverage.get(self.current, ())
        self.seen.update(seats)
        self._round_seen.update(seats)
