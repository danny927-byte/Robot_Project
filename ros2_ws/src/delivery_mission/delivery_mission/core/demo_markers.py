"""RViz demo overlay text (no ROS): place labels from the layout and a mission state line.

English only: RViz text markers use an Ogre font without Hangul glyphs (Korean shows as boxes).
"""
from typing import Dict, List, Optional, Sequence, Tuple

PLACE_LABELS = {
    "home": "Reception (home)",
    "pharmacy": "Pharmacy",
    "waiting_room": "Waiting room entrance",
}

STATE_TEXT = {
    "idle": "Waiting for next patient",
    "scan_prescription": "Reading prescription QR",
    "register_appearance": "Registering patient appearance",
    "to_pharmacy": "Driving to pharmacy",
    "wait_ready": "Waiting for medicine",
    "scan_bag": "Checking medicine bag QR",
    "to_waiting_room": "Driving to waiting room",
    "search_move": "Searching: moving to viewpoint",
    "search_observe": "Searching: re-identifying patient",
    "plan_approach": "Patient found: planning approach",
    "approaching": "Approaching patient",
    "verify_target": "Verifying patient up close",
    "handover": "Handing over medicine",
    "done": "Delivered: returning home",
    "failed": "Delivery failed: returning home",
    "cancelled": "Delivery cancelled",
}


def place_labels(locations: Dict[str, Sequence[float]]) -> List[Tuple[str, str, float, float]]:
    """(key, label, x, y) for each layout location; obs_N become 'Viewpoint N'."""
    out = []
    for key, pose in locations.items():
        if key in PLACE_LABELS:
            label = PLACE_LABELS[key]
        elif key.startswith("obs_"):
            label = "Viewpoint " + key[4:]
        else:
            label = key.replace("_", " ")
        out.append((key, label, float(pose[0]), float(pose[1])))
    return out


def state_line(state: str, reason: str = "") -> str:
    """One-line mission state for the robot label, e.g. 'Driving to pharmacy [to_pharmacy]'."""
    text = STATE_TEXT.get(state, state.replace("_", " ") if state else "No mission")
    tag = f"[{state}]" if state else ""
    line = f"{text} {tag}".strip()
    if reason and state in ("failed", "cancelled"):
        line += f" ({reason})"
    return line


def mission_banner(state: Optional[str], delivery_id: str = "", reason: str = "") -> str:
    """Two-line banner: 'Mission: <delivery>' and the state line."""
    who = delivery_id if delivery_id else "-"
    return f"Delivery {who}\n{state_line(state or '', reason)}"
