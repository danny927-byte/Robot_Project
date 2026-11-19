"""Stand-off goal around a person on an occupancy grid (ROS-independent).

Given the person's map position and the robot's position, sample points on
a circle of radius ``standoff`` around the person and keep those where a
disc of ``footprint_radius`` is free on the grid and the straight line from
the person to the point crosses no occupied cell (``nav_msgs/OccupancyGrid``
semantics: -1 unknown, 0 free, 100 occupied). Candidates are ranked by
angular distance from the robot side (shortest detour), then by distance
to the robot. The goal yaw faces the person.

This is a pre-check only: Nav2 still plans/validates the path. If no free
stand-off exists the caller must re-observe instead of driving at the person.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import numpy as np


@dataclass(frozen=True)
class Grid:
    resolution: float
    origin_x: float
    origin_y: float
    width: int
    height: int
    data: np.ndarray  # (height, width) int8/int16, row 0 = origin_y

    @classmethod
    def from_msg_fields(cls, resolution: float, origin_x: float, origin_y: float,
                        width: int, height: int, data: Sequence[int]) -> "Grid":
        arr = np.asarray(data, dtype=np.int16).reshape(height, width)
        return cls(float(resolution), float(origin_x), float(origin_y), int(width), int(height), arr)

    def to_cell(self, x: float, y: float) -> Tuple[int, int]:
        return (int(math.floor((x - self.origin_x) / self.resolution)),
                int(math.floor((y - self.origin_y) / self.resolution)))

    def disc_free(self, x: float, y: float, radius: float, occupied_threshold: int = 50,
                  unknown_is_occupied: bool = True) -> bool:
        cx, cy = self.to_cell(x, y)
        r = int(math.ceil(radius / self.resolution))
        if cx - r < 0 or cy - r < 0 or cx + r >= self.width or cy + r >= self.height:
            return False  # off the map counts as blocked
        patch = self.data[cy - r:cy + r + 1, cx - r:cx + r + 1]
        yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
        inside = (xx * xx + yy * yy) <= r * r
        cells = patch[inside]
        if unknown_is_occupied and np.any(cells < 0):
            return False
        return not np.any(cells >= occupied_threshold)

    def segment_free(self, x0: float, y0: float, x1: float, y1: float, occupied_threshold: int = 50,
                     skip_start: float = 0.0) -> bool:
        """No occupied cell on the straight line (so a goal is not behind a wall).
        The first ``skip_start`` metres are ignored (the person's own cells)."""
        length = math.hypot(x1 - x0, y1 - y0)
        steps = max(1, int(math.ceil(length / (self.resolution / 2))))
        for i in range(steps + 1):
            t = i / steps
            if t * length < skip_start:
                continue
            cx, cy = self.to_cell(x0 + t * (x1 - x0), y0 + t * (y1 - y0))
            if not (0 <= cx < self.width and 0 <= cy < self.height):
                return False
            if self.data[cy, cx] >= occupied_threshold:
                return False
        return True


@dataclass(frozen=True)
class ApproachSettings:
    standoff: float = 1.0            # initial proposal (docs/06 3.3-7)
    footprint_radius: float = 0.25
    samples: int = 24
    occupied_threshold: int = 50
    unknown_is_occupied: bool = True
    max_person_distance: float = 10.0
    # The person is itself an (inflated) obstacle on a costmap; ignore this radius
    # around the person centre in the line-of-sight check. Must be < standoff - footprint_radius.
    person_clearance: float = 0.0


@dataclass(frozen=True)
class Goal:
    x: float
    y: float
    yaw: float


def _angle_diff(a: float, b: float) -> float:
    return abs((a - b + math.pi) % (2 * math.pi) - math.pi)


def candidate_goals(person_xy: Tuple[float, float], robot_xy: Tuple[float, float], grid: Grid,
                    settings: ApproachSettings = ApproachSettings()) -> List[Goal]:
    px, py = person_xy
    rx, ry = robot_xy
    if not all(math.isfinite(v) for v in (px, py, rx, ry)):
        return []
    if math.hypot(px - rx, py - ry) > settings.max_person_distance:
        return []
    if settings.person_clearance >= settings.standoff - settings.footprint_radius:
        raise ValueError("person_clearance must be smaller than standoff - footprint_radius")
    toward_robot = math.atan2(ry - py, rx - px)
    scored = []
    for i in range(settings.samples):
        a = 2 * math.pi * i / settings.samples
        gx, gy = px + settings.standoff * math.cos(a), py + settings.standoff * math.sin(a)
        if not grid.disc_free(gx, gy, settings.footprint_radius, settings.occupied_threshold,
                              settings.unknown_is_occupied):
            continue
        if not grid.segment_free(px, py, gx, gy, settings.occupied_threshold, settings.person_clearance):
            continue  # free cell on the far side of a wall
        yaw = math.atan2(py - gy, px - gx)
        scored.append(((_angle_diff(a, toward_robot), math.hypot(gx - rx, gy - ry)), Goal(gx, gy, yaw)))
    scored.sort(key=lambda item: item[0])
    return [g for _, g in scored]


def choose_goal(person_xy: Tuple[float, float], robot_xy: Tuple[float, float], grid: Grid,
                settings: ApproachSettings = ApproachSettings()) -> Optional[Goal]:
    goals = candidate_goals(person_xy, robot_xy, grid, settings)
    return goals[0] if goals else None
