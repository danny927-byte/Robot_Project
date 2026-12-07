"""RViz demo 'Decision' panel text (no ROS): QR checks and the last re-identification decision.

English only: RViz text markers use an Ogre font without Hangul glyphs (Korean shows as boxes).
Place labels and the mission state line were removed from the demo RViz (user request 2026-12-07).
"""
from typing import List, Optional

ORDER = ["idle", "scan_prescription", "register_appearance", "to_pharmacy", "wait_ready", "scan_bag",
         "to_waiting_room", "search_move", "search_observe", "plan_approach", "approaching", "verify_target",
         "handover", "done"]


def _after(state: str, ref: str) -> bool:
    return state in ORDER and ORDER.index(state) > ORDER.index(ref)


def qr_lines(state: str, reason: str = "", reached: str = "") -> List[str]:
    """Prescription / bag QR status from the mission state.

    ``reached`` is the furthest state of this delivery (failed/cancelled keep what was passed before).
    """
    far = reached if reached in ORDER else state
    if _after(far, "scan_prescription"):
        rx = "verified"
    elif state == "scan_prescription":
        rx = "reading..."
    else:
        rx = "waiting"
    if state == "failed" and reason.startswith(("bag_mismatch", "bag_unreadable")):
        bag = "MISMATCH" if reason.startswith("bag_mismatch") else "unreadable"
    elif _after(far, "scan_bag"):
        bag = "matches prescription"
    elif state == "scan_bag":
        bag = "checking..."
    else:
        bag = "pending"
    return [f"Prescription QR: {rx}", f"Bag QR: {bag}"]


def reid_line(decision: Optional[dict], delivery_id: str = "") -> str:
    """Last find_target of this delivery: candidates, MATCH/HOLD, best score, margin."""
    if not decision or (delivery_id and decision.get("delivery_id") != delivery_id):
        return "Re-ID: not started"
    n = decision.get("candidates", 0)
    best, margin = decision.get("best"), decision.get("margin")
    score = "-" if best is None else f"{best:.2f}"
    if decision.get("decision") == "match":
        extra = "" if margin is None else f", margin {margin:.2f}"
        return f"Re-ID: {n} candidate(s) -> MATCH {score}{extra}"
    return f"Re-ID: {n} candidate(s) -> HOLD {score} ({decision.get('reason', '')})"


def decision_panel(state: str, reason: str, reached: str, decision: Optional[dict], delivery_id: str) -> str:
    return "\n".join(["DECISION"] + qr_lines(state, reason, reached) + [reid_line(decision, delivery_id)])
