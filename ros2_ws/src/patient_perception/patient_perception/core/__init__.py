"""ROS-independent appearance feature extraction, storage and matching."""
from .appearance import (
    SCHEMA_VERSION,
    Appearance,
    PartFeature,
    extract_appearance,
    load_appearance,
    save_appearance,
)
from .config import PART_NAMES, FeatureConfig, MatchConfig, PartRegion, load_config
from .matching import (
    HOLD,
    MATCH,
    Candidate,
    Comparison,
    FeatureVersionMismatch,
    MatchResult,
    compare_appearance,
    match_candidates,
    part_similarity,
)

__all__ = [
    "SCHEMA_VERSION", "Appearance", "PartFeature", "extract_appearance", "load_appearance",
    "save_appearance", "PART_NAMES", "FeatureConfig", "MatchConfig", "PartRegion", "load_config",
    "HOLD", "MATCH", "Candidate", "Comparison", "FeatureVersionMismatch", "MatchResult",
    "compare_appearance", "match_candidates", "part_similarity",
]
