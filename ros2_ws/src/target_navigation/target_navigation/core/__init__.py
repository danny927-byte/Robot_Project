"""ROS-independent depth/back-projection and stand-off goal selection."""
from .approach import ApproachSettings, Goal, Grid, candidate_goals, choose_goal
from .depth import (
    BodyExtent,
    DepthEstimate,
    DepthSettings,
    Intrinsics,
    back_project,
    depth_to_meters,
    body_extent,
    estimate_person_point,
    full_body_reason,
    is_fresh,
    newest_synced_pair,
    stamps_close,
)

__all__ = [
    "ApproachSettings", "Goal", "Grid", "candidate_goals", "choose_goal", "DepthEstimate",
    "DepthSettings", "Intrinsics", "back_project", "depth_to_meters", "estimate_person_point",
    "is_fresh", "newest_synced_pair", "stamps_close", "BodyExtent", "body_extent", "full_body_reason",
]
