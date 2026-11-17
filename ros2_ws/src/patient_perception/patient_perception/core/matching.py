"""Compare a stored reference appearance with current candidates.

Score convention (used everywhere in this package):

    part_similarity = 1 - Bhattacharyya distance   (OpenCV HISTCMP_BHATTACHARYYA)

The distance is in [0, 1] for non-negative histograms, so the similarity is
in [0, 1]: 1 = identical distributions, 0 = no overlap. The overall score is
the weighted mean over parts that are valid in BOTH appearances; weights are
renormalised over those parts. A score is not an identity probability.

Candidate ``observation_id`` values are per-frame/track handles only. They
are never a patient's permanent identity and never a simulator ground-truth
actor ID.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

from .appearance import Appearance, BBox
from .config import MatchConfig

MATCH = "match"
HOLD = "hold"


class FeatureVersionMismatch(ValueError):
    """Raised when two appearances were produced with different settings."""


@dataclass
class Candidate:
    observation_id: str             # short-lived detection/track handle, not an identity
    appearance: Appearance
    bbox: Optional[BBox] = None     # original image pixels
    frame_id: str = ""
    stamp_ns: Optional[int] = None  # image header stamp
    detection_score: Optional[float] = None


@dataclass
class Comparison:
    score: Optional[float]                     # None when not comparable
    part_scores: Dict[str, float] = field(default_factory=dict)
    used_parts: Tuple[str, ...] = ()
    reason: str = "ok"


@dataclass
class MatchResult:
    decision: str                              # MATCH or HOLD (= observe again)
    reason: str
    best: Optional[Candidate] = None
    best_score: Optional[float] = None
    second_score: Optional[float] = None
    margin: Optional[float] = None
    ranked: List[Tuple[Candidate, Comparison]] = field(default_factory=list)
    unobservable: List[Tuple[Candidate, Comparison]] = field(default_factory=list)


def part_similarity(hist_a: np.ndarray, hist_b: np.ndarray) -> float:
    if hist_a.shape != hist_b.shape:
        raise FeatureVersionMismatch(f"histogram shapes differ: {hist_a.shape} vs {hist_b.shape}")
    distance = cv2.compareHist(
        np.ascontiguousarray(hist_a, dtype=np.float32),
        np.ascontiguousarray(hist_b, dtype=np.float32),
        cv2.HISTCMP_BHATTACHARYYA,
    )
    return float(min(1.0, max(0.0, 1.0 - distance)))


def compare_appearance(reference: Appearance, candidate: Appearance, config: MatchConfig) -> Comparison:
    if reference.schema_version != candidate.schema_version:
        raise FeatureVersionMismatch(
            f"schema {reference.schema_version} vs {candidate.schema_version}"
        )
    if reference.config_version != candidate.config_version:
        raise FeatureVersionMismatch(
            f"feature config {reference.config_version} vs {candidate.config_version}"
        )
    part_scores: Dict[str, float] = {}
    for part, weight in config.weights.items():
        if weight <= 0:
            continue
        ref_part, cand_part = reference.parts.get(part), candidate.parts.get(part)
        if ref_part is None or cand_part is None or not (ref_part.valid and cand_part.valid):
            continue
        assert ref_part.hist is not None and cand_part.hist is not None
        part_scores[part] = part_similarity(ref_part.hist, cand_part.hist)

    used = tuple(part_scores)
    if len(used) < config.min_common_parts:
        return Comparison(score=None, part_scores=part_scores, used_parts=used, reason="no_common_valid_parts")
    total_weight = sum(config.weights[p] for p in used)
    score = sum(config.weights[p] * part_scores[p] for p in used) / total_weight
    return Comparison(score=float(score), part_scores=part_scores, used_parts=used)


def match_candidates(reference: Appearance, candidates: Sequence[Candidate], config: MatchConfig) -> MatchResult:
    """Pick the reference patient among candidates, or HOLD to observe again.

    HOLD reasons: no_candidates, reference_invalid, no_comparable_candidates,
    unobservable_candidate, below_min_score, ambiguous.
    """
    if not candidates:
        return MatchResult(decision=HOLD, reason="no_candidates")
    if not reference.valid:
        return MatchResult(decision=HOLD, reason="reference_invalid")

    comparable: List[Tuple[Candidate, Comparison]] = []
    unobservable: List[Tuple[Candidate, Comparison]] = []
    for cand in candidates:
        comparison = compare_appearance(reference, cand.appearance, config)
        (comparable if comparison.score is not None else unobservable).append((cand, comparison))

    # Highest score first; ties broken by observation_id for determinism only.
    comparable.sort(key=lambda item: (-(item[1].score or 0.0), item[0].observation_id))
    result = MatchResult(decision=HOLD, reason="", ranked=comparable, unobservable=unobservable)
    if not comparable:
        result.reason = "no_comparable_candidates"
        return result

    best_cand, best_cmp = comparable[0]
    result.best, result.best_score = best_cand, best_cmp.score
    if len(comparable) > 1:
        result.second_score = comparable[1][1].score
        result.margin = float(best_cmp.score - result.second_score)  # type: ignore[operator]

    if unobservable and config.hold_on_unobservable_candidate:
        result.reason = "unobservable_candidate"
    elif best_cmp.score < config.min_score:  # type: ignore[operator]
        result.reason = "below_min_score"
    elif result.margin is not None and result.margin < config.min_margin:
        result.reason = "ambiguous"
    else:
        result.decision, result.reason = MATCH, "ok"
    return result
