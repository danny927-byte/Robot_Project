"""Feature-extraction and matching configuration (ROS-independent).

Extraction parameters are fingerprinted into ``FeatureConfig.version``.
Features produced with a different version are never compared silently.
Matching thresholds live in ``MatchConfig`` so that tuning them does not
invalidate stored reference features.

All default values are development defaults, chosen before any Gazebo
data exists. They must be re-tuned on development scenes (not test scenes).
"""
from __future__ import annotations

import hashlib
import json
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Dict, Mapping, Optional, Tuple, Union

PART_NAMES: Tuple[str, ...] = ("upper", "lower")


@dataclass
class PartRegion:
    """Part ROI as fractions of the person bounding box.

    ``top``/``bottom`` are fractions of the box height measured from the box
    top. ``side_margin`` is trimmed from each side (fraction of box width) to
    reduce chair/background/arm pixels.
    """

    top: float
    bottom: float
    side_margin: float

    def validate(self, name: str) -> None:
        if not (0.0 <= self.top < self.bottom <= 1.0):
            raise ValueError(f"region '{name}': need 0 <= top < bottom <= 1, got {self.top}, {self.bottom}")
        if not (0.0 <= self.side_margin < 0.5):
            raise ValueError(f"region '{name}': side_margin must be in [0, 0.5), got {self.side_margin}")


def _default_regions() -> Dict[str, PartRegion]:
    return {
        "upper": PartRegion(top=0.20, bottom=0.50, side_margin=0.15),
        "lower": PartRegion(top=0.55, bottom=0.90, side_margin=0.15),
    }


@dataclass
class FeatureConfig:
    """Parameters that change the stored feature vector."""

    name: str = "hsv-hist"
    regions: Dict[str, PartRegion] = field(default_factory=_default_regions)
    hue_bins: int = 18          # OpenCV hue range is [0, 180)
    sat_bins: int = 4           # over [chroma_s_min, 256)
    val_bins: int = 2           # achromatic pixels, over [0, 256): dark / light (docs/08 2026-11-22)
    chroma_val_bins: int = 1    # brightness bins for chromatic pixels, over [chroma_v_min, 256). 1 = hue x sat only
                                # (dark green and green fall in the same bins: docs/08 2026-12-01)
    chroma_s_min: int = 50      # S >= this AND V >= chroma_v_min -> chromatic
    chroma_v_min: int = 40
    morph_kernel: int = 3       # odd size for open/close on the chroma mask, 0 = off
    min_bbox_pixels: int = 600
    min_part_pixels: int = 150
    min_part_visible_fraction: float = 0.6

    def validate(self) -> None:
        if not self.name:
            raise ValueError("feature name must not be empty")
        missing = [p for p in PART_NAMES if p not in self.regions]
        if missing:
            raise ValueError(f"missing regions: {missing}")
        for name, region in self.regions.items():
            region.validate(name)
        if self.hue_bins <= 0 or 180 % self.hue_bins != 0:
            raise ValueError("hue_bins must be a positive divisor of 180")
        if self.sat_bins <= 0 or self.val_bins <= 0 or self.chroma_val_bins <= 0:
            raise ValueError("sat_bins, val_bins and chroma_val_bins must be positive")
        if not (0 <= self.chroma_s_min < 256 and 0 <= self.chroma_v_min < 256):
            raise ValueError("chroma thresholds must be in [0, 255]")
        if self.morph_kernel < 0 or (self.morph_kernel and self.morph_kernel % 2 == 0):
            raise ValueError("morph_kernel must be 0 or an odd positive integer")
        if self.min_part_pixels < 1 or self.min_bbox_pixels < 1:
            raise ValueError("minimum pixel counts must be >= 1")
        if not (0.0 < self.min_part_visible_fraction <= 1.0):
            raise ValueError("min_part_visible_fraction must be in (0, 1]")

    @property
    def version(self) -> str:
        """``<name>/<12-hex fingerprint of all extraction parameters>``."""
        payload = asdict(self)
        if payload["chroma_val_bins"] == 1:   # added later: the default keeps earlier fingerprints valid
            del payload["chroma_val_bins"]
        canonical = json.dumps(payload, sort_keys=True, separators=(",", ":"))
        digest = hashlib.sha256(canonical.encode("utf-8")).hexdigest()[:12]
        return f"{self.name}/{digest}"


def _default_weights() -> Dict[str, float]:
    return {"upper": 0.6, "lower": 0.4}


@dataclass
class MatchConfig:
    """Decision parameters. Scores are similarities in [0, 1] (1 = identical)."""

    weights: Dict[str, float] = field(default_factory=_default_weights)
    min_score: float = 0.6
    min_margin: float = 0.1
    min_common_parts: int = 1
    # If any candidate cannot be compared (occluded, truncated), do not pick
    # another candidate; re-observe instead. Safer for wrong-patient errors.
    hold_on_unobservable_candidate: bool = True

    def validate(self) -> None:
        if not self.weights:
            raise ValueError("weights must not be empty")
        unknown = [p for p in self.weights if p not in PART_NAMES]
        if unknown:
            raise ValueError(f"unknown parts in weights: {unknown}")
        if any(w < 0 for w in self.weights.values()) or sum(self.weights.values()) <= 0:
            raise ValueError("weights must be non-negative with a positive sum")
        if not (0.0 <= self.min_score <= 1.0 and 0.0 <= self.min_margin <= 1.0):
            raise ValueError("min_score and min_margin must be in [0, 1]")
        if self.min_common_parts < 1:
            raise ValueError("min_common_parts must be >= 1")


def feature_config_from_dict(data: Mapping[str, Any]) -> FeatureConfig:
    data = dict(data)
    regions_raw = data.pop("regions", None)
    regions = _default_regions()
    if regions_raw is not None:
        regions = {name: PartRegion(**dict(values)) for name, values in regions_raw.items()}
    cfg = FeatureConfig(regions=regions, **data)
    cfg.validate()
    return cfg


def match_config_from_dict(data: Mapping[str, Any]) -> MatchConfig:
    cfg = MatchConfig(**dict(data))
    cfg.validate()
    return cfg


def load_config(path: Union[str, Path]) -> Tuple[FeatureConfig, MatchConfig]:
    """Load ``feature:`` and ``matching:`` sections from a YAML file."""
    import yaml  # local import: only the loader needs PyYAML

    with open(path, "r", encoding="utf-8") as handle:
        raw: Optional[Dict[str, Any]] = yaml.safe_load(handle)
    raw = raw or {}
    unknown = set(raw) - {"feature", "matching"}
    if unknown:
        raise ValueError(f"unknown top-level keys in {path}: {sorted(unknown)}")
    return (
        feature_config_from_dict(raw.get("feature") or {}),
        match_config_from_dict(raw.get("matching") or {}),
    )
