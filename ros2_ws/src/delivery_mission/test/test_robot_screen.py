"""Pure parts of robot_screen_node (patient-facing screen)."""
from delivery_mission.robot_screen_node import LABELS, STEPS, mask_name, step_index


def test_mask_name():
    assert mask_name("가상환자 김초록") == "김*록"
    assert mask_name("") == ""


def test_every_mission_state_has_a_step_or_is_terminal():
    for state in LABELS:
        if state not in ("idle", "failed", "cancelled"):
            assert step_index(state) >= 0, state
    assert [n for n, _ in STEPS][-1] == "완료"


def test_no_internal_terms_on_screen():
    for title, sub in LABELS.values():
        for word in ("LLM", "QR 점수", "score", "delivery_id"):
            assert word not in title + sub
