"""Clothing appearance features from a person bounding box (ROS-independent).

Per body part (upper/lower) the feature is one L1-normalised vector:

* chromatic pixels (S >= s_min and V >= v_min): a 2-D hue x saturation
  histogram. Hue is rotated by half a bin before binning so that red, which
  wraps around 0/180 in OpenCV, falls into a single bin.
* achromatic pixels (black, grey, white, shadows): a value (brightness)
  histogram, so low-saturation clothing is not judged by noisy hue.

Both parts are weighted by their pixel share, so the vector sums to 1.
Only pixels inside the person box are used; never the largest colour blob
in the whole image (a blue chair would win).
"""
from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, Mapping, Optional, Sequence, Tuple, Union

import cv2
import numpy as np

from .config import PART_NAMES, FeatureConfig

SCHEMA_VERSION = 1

BBox = Tuple[float, float, float, float]  # x1, y1, x2, y2 in original image pixels
IntBox = Tuple[int, int, int, int]


@dataclass
class PartFeature:
    part: str
    valid: bool
    reason: str                     # "ok" or why the part is unusable
    roi: Optional[IntBox] = None    # clipped ROI in original image pixels
    roi_pixels: int = 0             # pixels inside the clipped ROI
    valid_pixels: int = 0           # roi pixels not excluded by the occlusion mask
    visible_fraction: float = 0.0   # clipped ROI area / nominal ROI area
    chroma_fraction: float = 0.0
    s_mean: float = 0.0
    s_std: float = 0.0
    v_mean: float = 0.0
    v_std: float = 0.0
    hist: Optional[np.ndarray] = None  # float32, sums to 1 when valid

    def to_dict(self) -> Dict[str, Any]:
        return {
            "part": self.part,
            "valid": self.valid,
            "reason": self.reason,
            "roi": list(self.roi) if self.roi is not None else None,
            "roi_pixels": self.roi_pixels,
            "valid_pixels": self.valid_pixels,
            "visible_fraction": self.visible_fraction,
            "chroma_fraction": self.chroma_fraction,
            "s_mean": self.s_mean,
            "s_std": self.s_std,
            "v_mean": self.v_mean,
            "v_std": self.v_std,
            "hist": [float(x) for x in self.hist] if self.hist is not None else None,
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "PartFeature":
        hist = data.get("hist")
        roi = data.get("roi")
        return cls(
            part=str(data["part"]),
            valid=bool(data["valid"]),
            reason=str(data["reason"]),
            roi=tuple(int(v) for v in roi) if roi is not None else None,  # type: ignore[arg-type]
            roi_pixels=int(data["roi_pixels"]),
            valid_pixels=int(data["valid_pixels"]),
            visible_fraction=float(data["visible_fraction"]),
            chroma_fraction=float(data["chroma_fraction"]),
            s_mean=float(data["s_mean"]),
            s_std=float(data["s_std"]),
            v_mean=float(data["v_mean"]),
            v_std=float(data["v_std"]),
            hist=np.asarray(hist, dtype=np.float32) if hist is not None else None,
        )


@dataclass
class Appearance:
    """Appearance signature of one person observation."""

    config_name: str
    config_version: str
    created_at: str                 # ISO 8601 UTC
    image_size: Tuple[int, int]     # width, height
    bbox: BBox                      # as given (may extend outside the image)
    parts: Dict[str, PartFeature] = field(default_factory=dict)
    schema_version: int = SCHEMA_VERSION

    @property
    def valid(self) -> bool:
        return any(p.valid for p in self.parts.values())

    def valid_parts(self) -> Tuple[str, ...]:
        return tuple(name for name in PART_NAMES if name in self.parts and self.parts[name].valid)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "schema_version": self.schema_version,
            "config_name": self.config_name,
            "config_version": self.config_version,
            "created_at": self.created_at,
            "image_size": list(self.image_size),
            "bbox": [float(v) for v in self.bbox],
            "parts": {name: part.to_dict() for name, part in self.parts.items()},
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "Appearance":
        schema = int(data.get("schema_version", -1))
        if schema != SCHEMA_VERSION:
            raise ValueError(f"unsupported appearance schema_version {schema}, expected {SCHEMA_VERSION}")
        return cls(
            schema_version=schema,
            config_name=str(data["config_name"]),
            config_version=str(data["config_version"]),
            created_at=str(data["created_at"]),
            image_size=tuple(int(v) for v in data["image_size"]),  # type: ignore[arg-type]
            bbox=tuple(float(v) for v in data["bbox"]),  # type: ignore[arg-type]
            parts={name: PartFeature.from_dict(p) for name, p in data["parts"].items()},
        )


def save_appearance(appearance: Appearance, path: Union[str, Path]) -> Path:
    """Write JSON atomically (temp file + rename in the same directory)."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    with open(tmp, "w", encoding="utf-8") as handle:
        json.dump(appearance.to_dict(), handle, ensure_ascii=False, indent=2)
        handle.write("\n")
    os.replace(tmp, path)
    return path


def load_appearance(path: Union[str, Path]) -> Appearance:
    with open(path, "r", encoding="utf-8") as handle:
        return Appearance.from_dict(json.load(handle))


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


def _check_image(image_bgr: np.ndarray) -> None:
    if not isinstance(image_bgr, np.ndarray) or image_bgr.dtype != np.uint8:
        raise ValueError("image must be a uint8 numpy array (bgr8)")
    if image_bgr.ndim != 3 or image_bgr.shape[2] != 3:
        raise ValueError(f"image must be HxWx3 BGR, got shape {image_bgr.shape}")


def _part_box(bbox: BBox, region_top: float, region_bottom: float, side: float) -> Tuple[float, float, float, float]:
    x1, y1, x2, y2 = bbox
    bw, bh = x2 - x1, y2 - y1
    return (x1 + side * bw, y1 + region_top * bh, x2 - side * bw, y1 + region_bottom * bh)


def _clip_box(box: Tuple[float, float, float, float], width: int, height: int) -> Tuple[IntBox, float]:
    """Round a float box outward to pixels and clip it. Returns (box, nominal_area)."""
    x1, y1, x2, y2 = (math.floor(box[0]), math.floor(box[1]), math.ceil(box[2]), math.ceil(box[3]))
    nominal = float(max(0, x2 - x1) * max(0, y2 - y1))
    cx1, cy1 = min(max(x1, 0), width), min(max(y1, 0), height)
    cx2, cy2 = min(max(x2, 0), width), min(max(y2, 0), height)
    return (cx1, cy1, cx2, cy2), nominal


def _invalid(part: str, reason: str, roi: Optional[IntBox] = None, **values: Any) -> PartFeature:
    return PartFeature(part=part, valid=False, reason=reason, roi=roi, **values)


def _part_feature(
    image_bgr: np.ndarray,
    part: str,
    bbox: BBox,
    config: FeatureConfig,
    occlusion_mask: Optional[np.ndarray],
) -> PartFeature:
    height, width = image_bgr.shape[:2]
    region = config.regions[part]
    nominal_box = _part_box(bbox, region.top, region.bottom, region.side_margin)
    roi, nominal_area = _clip_box(nominal_box, width, height)
    if nominal_area <= 0:
        return _invalid(part, "empty_roi")
    x1, y1, x2, y2 = roi
    roi_pixels = max(0, x2 - x1) * max(0, y2 - y1)
    if roi_pixels == 0:
        return _invalid(part, "outside_image")
    visible = roi_pixels / nominal_area
    if visible < config.min_part_visible_fraction:
        return _invalid(part, "truncated", roi, roi_pixels=roi_pixels, visible_fraction=visible)

    crop = image_bgr[y1:y2, x1:x2]
    base = np.full(crop.shape[:2], 255, dtype=np.uint8)
    if occlusion_mask is not None:
        base[occlusion_mask[y1:y2, x1:x2] != 0] = 0
    valid_pixels = int(cv2.countNonZero(base))
    if valid_pixels < config.min_part_pixels:
        return _invalid(
            part, "too_few_pixels", roi,
            roi_pixels=roi_pixels, valid_pixels=valid_pixels, visible_fraction=visible,
        )

    hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
    chroma = cv2.inRange(hsv, (0, config.chroma_s_min, config.chroma_v_min), (179, 255, 255))
    if config.morph_kernel:
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (config.morph_kernel, config.morph_kernel))
        chroma = cv2.morphologyEx(chroma, cv2.MORPH_OPEN, kernel)
        chroma = cv2.morphologyEx(chroma, cv2.MORPH_CLOSE, kernel)
    chroma = cv2.bitwise_and(chroma, base)
    achroma = cv2.bitwise_and(cv2.bitwise_not(chroma), base)

    n_chroma = int(cv2.countNonZero(chroma))
    n_achroma = int(cv2.countNonZero(achroma))
    total = n_chroma + n_achroma  # == valid_pixels

    hue_width = 180.0 / config.hue_bins
    h = hsv[:, :, 0].astype(np.float32)
    h_rot = np.mod(h + hue_width / 2.0, 180.0).astype(np.float32)
    s = hsv[:, :, 1].astype(np.float32)
    v = hsv[:, :, 2]

    if config.chroma_val_bins == 1:
        chroma_hist = cv2.calcHist(
            [h_rot, s], [0, 1], chroma, [config.hue_bins, config.sat_bins],
            [0.0, 180.0, float(config.chroma_s_min), 256.0],
        ).flatten()
    else:  # hue x sat x brightness: separates a dark and a bright shade of the same colour
        chroma_hist = cv2.calcHist(
            [h_rot, s, v.astype(np.float32)], [0, 1, 2], chroma,
            [config.hue_bins, config.sat_bins, config.chroma_val_bins],
            [0.0, 180.0, float(config.chroma_s_min), 256.0, float(config.chroma_v_min), 256.0],
        ).flatten()
    achroma_hist = cv2.calcHist([v], [0], achroma, [config.val_bins], [0, 256]).flatten()
    hist = np.concatenate([chroma_hist, achroma_hist]).astype(np.float32)
    hist_sum = float(hist.sum())
    if hist_sum <= 0:
        return _invalid(part, "empty_histogram", roi, roi_pixels=roi_pixels, valid_pixels=valid_pixels,
                        visible_fraction=visible)
    hist /= hist_sum

    s_mean, s_std = cv2.meanStdDev(hsv[:, :, 1], mask=base)
    v_mean, v_std = cv2.meanStdDev(v, mask=base)
    return PartFeature(
        part=part,
        valid=True,
        reason="ok",
        roi=roi,
        roi_pixels=roi_pixels,
        valid_pixels=valid_pixels,
        visible_fraction=float(visible),
        chroma_fraction=float(n_chroma / total) if total else 0.0,
        s_mean=float(s_mean[0][0]),
        s_std=float(s_std[0][0]),
        v_mean=float(v_mean[0][0]),
        v_std=float(v_std[0][0]),
        hist=hist,
    )


def extract_appearance(
    image_bgr: np.ndarray,
    bbox: Sequence[float],
    config: FeatureConfig,
    occlusion_mask: Optional[np.ndarray] = None,
    created_at: Optional[str] = None,
) -> Appearance:
    """Compute the appearance signature of one person box.

    ``bbox`` is (x1, y1, x2, y2) in *original* image pixels; if the detector
    ran on a resized/letterboxed image, map the box back before calling.
    ``occlusion_mask`` (optional, HxW, non-zero = exclude) removes pixels known
    not to belong to the person, e.g. from depth or another person's box.
    """
    _check_image(image_bgr)
    if len(bbox) != 4:
        raise ValueError("bbox must be (x1, y1, x2, y2)")
    box: BBox = tuple(float(v) for v in bbox)  # type: ignore[assignment]
    height, width = image_bgr.shape[:2]
    if occlusion_mask is not None and occlusion_mask.shape[:2] != (height, width):
        raise ValueError("occlusion_mask must have the same height/width as the image")

    appearance = Appearance(
        config_name=config.name,
        config_version=config.version,
        created_at=created_at or _utc_now(),
        image_size=(width, height),
        bbox=box,
    )
    x1, y1, x2, y2 = box
    if not all(math.isfinite(v) for v in box) or x2 <= x1 or y2 <= y1:
        reason = "empty_bbox"
    else:
        clipped, _ = _clip_box(box, width, height)
        visible_bbox = max(0, clipped[2] - clipped[0]) * max(0, clipped[3] - clipped[1])
        reason = "bbox_too_small" if visible_bbox < config.min_bbox_pixels else ""
    for part in PART_NAMES:
        appearance.parts[part] = (
            _invalid(part, reason) if reason else _part_feature(image_bgr, part, box, config, occlusion_mask)
        )
    return appearance
