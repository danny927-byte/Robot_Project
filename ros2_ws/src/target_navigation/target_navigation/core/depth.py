"""Depth sampling and back-projection (ROS-independent).

Conventions
-----------
* Depth images are converted to metres: ``32FC1`` is already metres
  (Gazebo rgbd_camera), ``16UC1`` is millimetres (common real sensors).
  0, NaN, inf and values outside [min_range, max_range] are invalid.
* The depth image must be registered to the RGB image (same size and
  intrinsics). Gazebo's rgbd_camera renders both from one pose; this is
  checked by size here and must be verified on the server (docs/08 C-1).
* Back-projection is in the camera *optical* frame (x right, y down,
  z forward): X = (u - cx) Z / fx, Y = (v - cy) Z / fy.
* The person's range is a low quantile of the valid depths in a shrunken
  torso window, so background visible around the body does not pull the
  estimate away. The ``reason`` field says why an estimate is invalid; an
  invalid estimate never carries a fake (0, 0, 0) point.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

import numpy as np

BBox = Tuple[float, float, float, float]


@dataclass(frozen=True)
class Intrinsics:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float

    @classmethod
    def from_k(cls, width: int, height: int, k: Sequence[float]) -> "Intrinsics":
        """``k`` is the row-major 3x3 ``CameraInfo.k``."""
        if len(k) != 9:
            raise ValueError("K must have 9 elements")
        fx, fy, cx, cy = float(k[0]), float(k[4]), float(k[2]), float(k[5])
        if not (fx > 0 and fy > 0) or width <= 0 or height <= 0:
            raise ValueError("invalid intrinsics (fx, fy, size must be > 0)")
        return cls(int(width), int(height), fx, fy, cx, cy)

    def scaled(self, width: int, height: int) -> "Intrinsics":
        """Intrinsics for the same camera at another resolution."""
        sx, sy = width / self.width, height / self.height
        return Intrinsics(width, height, self.fx * sx, self.fy * sy, self.cx * sx, self.cy * sy)


@dataclass(frozen=True)
class DepthSettings:
    min_range: float = 0.3
    max_range: float = 8.0
    window_x: Tuple[float, float] = (0.35, 0.65)   # fractions of bbox width
    window_y: Tuple[float, float] = (0.25, 0.55)   # fractions of bbox height (torso)
    quantile: float = 0.3
    min_samples: int = 30
    min_valid_fraction: float = 0.3


@dataclass(frozen=True)
class DepthEstimate:
    valid: bool
    reason: str                       # ok, encoding, size_mismatch, empty_window, too_few_samples, ...
    depth_m: Optional[float] = None
    samples: int = 0
    valid_fraction: float = 0.0
    pixel: Optional[Tuple[float, float]] = None  # (u, v) used for back-projection
    point_optical: Optional[Tuple[float, float, float]] = None


def depth_to_meters(data: np.ndarray, encoding: str) -> np.ndarray:
    """Return float32 metres. Raises ``ValueError`` for unsupported encodings."""
    if encoding == "32FC1":
        return np.asarray(data, dtype=np.float32)
    if encoding in ("16UC1", "mono16"):
        out = np.asarray(data, dtype=np.float32) / 1000.0
        out[np.asarray(data) == 0] = np.nan
        return out
    raise ValueError(f"unsupported depth encoding '{encoding}'")


def back_project(u: float, v: float, z: float, k: Intrinsics) -> Tuple[float, float, float]:
    return ((u - k.cx) * z / k.fx, (v - k.cy) * z / k.fy, z)


def estimate_person_point(
    depth_m: np.ndarray,
    bbox: BBox,
    intrinsics: Intrinsics,
    settings: DepthSettings = DepthSettings(),
    rgb_size: Optional[Tuple[int, int]] = None,
) -> DepthEstimate:
    """Range and optical-frame point of a person box (``bbox`` in RGB pixels)."""
    h, w = depth_m.shape[:2]
    if (w, h) != (intrinsics.width, intrinsics.height):
        return DepthEstimate(False, "size_mismatch:camera_info")
    if rgb_size is not None and tuple(rgb_size) != (w, h):
        return DepthEstimate(False, "size_mismatch:rgb")
    x1, y1, x2, y2 = (float(v) for v in bbox)
    if not all(math.isfinite(v) for v in (x1, y1, x2, y2)) or x2 <= x1 or y2 <= y1:
        return DepthEstimate(False, "empty_bbox")
    bw, bh = x2 - x1, y2 - y1
    wx1 = int(math.floor(x1 + settings.window_x[0] * bw))
    wx2 = int(math.ceil(x1 + settings.window_x[1] * bw))
    wy1 = int(math.floor(y1 + settings.window_y[0] * bh))
    wy2 = int(math.ceil(y1 + settings.window_y[1] * bh))
    wx1, wx2 = max(0, wx1), min(w, wx2)
    wy1, wy2 = max(0, wy1), min(h, wy2)
    if wx2 <= wx1 or wy2 <= wy1:
        return DepthEstimate(False, "empty_window")
    window = depth_m[wy1:wy2, wx1:wx2]
    ok = np.isfinite(window) & (window >= settings.min_range) & (window <= settings.max_range)
    n = int(ok.sum())
    frac = n / window.size
    if n < settings.min_samples:
        return DepthEstimate(False, "too_few_samples", samples=n, valid_fraction=frac)
    if frac < settings.min_valid_fraction:
        return DepthEstimate(False, "low_valid_fraction", samples=n, valid_fraction=frac)
    z = float(np.quantile(window[ok], settings.quantile))
    u, v = (wx1 + wx2 - 1) / 2.0, (wy1 + wy2 - 1) / 2.0
    point = back_project(u, v, z, intrinsics)
    return DepthEstimate(True, "ok", z, n, frac, (u, v), point)


def stamps_close(stamp_a_ns: int, stamp_b_ns: int, max_dt_s: float) -> bool:
    return abs(int(stamp_a_ns) - int(stamp_b_ns)) <= max_dt_s * 1e9


def newest_synced_pair(rgb_stamps_ns: Sequence[int], depth_stamps_ns: Sequence[int],
                       max_dt_s: float) -> Optional[Tuple[int, int]]:
    """Indices (rgb, depth) of the newest RGB frame that has a depth frame within ``max_dt_s``.

    An RGB-D sensor stamps both images of a frame alike but they arrive on separate topics, so the
    newest message of each topic is often from different frames. Lists are oldest first.
    """
    for i in range(len(rgb_stamps_ns) - 1, -1, -1):
        best = None
        for j, d in enumerate(depth_stamps_ns):
            dt = abs(int(rgb_stamps_ns[i]) - int(d))
            if dt <= max_dt_s * 1e9 and (best is None or dt < best[0]):
                best = (dt, j)
        if best is not None:
            return i, best[1]
    return None


def is_fresh(stamp_ns: int, now_ns: int, max_age_s: float) -> bool:
    """Observation is not older than ``max_age_s`` (and not from the future by more)."""
    age = (int(now_ns) - int(stamp_ns)) / 1e9
    return -max_age_s <= age <= max_age_s


@dataclass(frozen=True)
class BodyExtent:
    """Floor heights [m] of a person box's bottom and top edges, or why they are unknown."""
    valid: bool
    reason: str                       # ok, parallel_ray, behind_camera
    bottom_z: Optional[float] = None
    top_z: Optional[float] = None


def body_extent(
    bbox: BBox,
    intrinsics: Intrinsics,
    person_xyz: Sequence[float],
    camera_xyz: Sequence[float],
    optical_to_floor: Sequence[Sequence[float]],
) -> BodyExtent:
    """Heights of the box's bottom and top edges at the person's distance.

    All points are in one floor-aligned frame (z up, z = 0 on the floor, e.g. ``map``):
    ``person_xyz`` is the torso point from :func:`estimate_person_point` after TF,
    ``camera_xyz`` the optical-frame origin and ``optical_to_floor`` the 3x3 rotation
    of the optical frame. The rays through the box's bottom-centre and top-centre
    pixels are cut with the vertical plane through the person that faces the camera,
    so camera height and tilt (any robot) are handled by TF, not by constants.
    """
    x1, y1, x2, y2 = (float(v) for v in bbox)
    rot = np.asarray(optical_to_floor, dtype=float).reshape(3, 3)
    cam = np.asarray(camera_xyz, dtype=float)
    to_person = np.asarray(person_xyz, dtype=float) - cam
    normal = np.array([to_person[0], to_person[1], 0.0])
    dist = float(np.linalg.norm(normal))
    if dist < 1e-6:
        return BodyExtent(False, "behind_camera")
    normal /= dist
    u = (x1 + x2) / 2.0
    heights = []
    for v in (y2, y1):
        ray = rot @ np.array([(u - intrinsics.cx) / intrinsics.fx, (v - intrinsics.cy) / intrinsics.fy, 1.0])
        denom = float(ray @ normal)
        if denom <= 1e-6:
            return BodyExtent(False, "parallel_ray")
        t = dist / denom
        heights.append(float(cam[2] + t * ray[2]))
    return BodyExtent(True, "ok", heights[0], heights[1])


def full_body_reason(extent: BodyExtent, max_feet_z: float = 0.3, min_height: float = 1.2) -> str:
    """``ok`` when the box spans a standing person from near the floor, else why not."""
    if not extent.valid:
        return f"body_check_unavailable:{extent.reason}"
    height = extent.top_z - extent.bottom_z
    if extent.bottom_z > max_feet_z or height < min_height:
        return f"partial_body:feet={extent.bottom_z:.2f}m,height={height:.2f}m"
    return "ok"
