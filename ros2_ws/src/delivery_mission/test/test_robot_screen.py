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


def test_reset_and_step_back_texts_are_patient_facing():
    import inspect
    from delivery_mission import robot_screen_node as rs
    src = inspect.getsource(rs.Screen.snapshot)
    assert "다음 분, 어서 오세요" in src and "한 걸음 뒤로" in src


def test_dose_slots_only_when_the_record_decides_them():
    from delivery_mission.robot_screen_node import dose_slots
    assert dose_slots(3, "식후 30분") == ["아침", "점심", "저녁"]
    assert dose_slots(1, "자기 전") == ["자기 전"]
    assert dose_slots(4, "식후") == ["아침", "점심", "저녁", "자기 전"]
    assert dose_slots(2, "식후 30분") is None      # 아침·저녁인지 기록에 없다
    assert dose_slots(1, "식후 30분") is None
    assert dose_slots("x", "") is None
