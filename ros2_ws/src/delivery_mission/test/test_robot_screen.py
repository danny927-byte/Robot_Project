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
    assert "한 걸음 뒤로" in src
    assert "다음 분" not in src   # 초기화 뒤에는 처음 화면 그대로(사용자 요청 2026-12-07)


def test_dose_slots_only_when_the_record_decides_them():
    from delivery_mission.robot_screen_node import dose_slots
    assert dose_slots(3, "식후 30분") == ["아침", "점심", "저녁"]
    assert dose_slots(1, "자기 전") == ["자기 전"]
    assert dose_slots(4, "식후") == ["아침", "점심", "저녁", "자기 전"]
    assert dose_slots(2, "식후 30분") is None      # 아침·저녁인지 기록에 없다
    assert dose_slots(1, "식후 30분") is None
    assert dose_slots("x", "") is None


def test_tones_follow_the_colour_rule():
    from delivery_mission.robot_screen_node import tone
    assert tone("to_waiting_room") == "move" and tone("approaching") == "move"
    assert tone("wait_ready") == "wait" and tone("handover") == "wait" and tone("idle") == "wait"
    assert tone("done") == "done"
    assert tone("failed") == "problem" and tone("cancelled") == "problem"


def test_far_view_only_while_moving():
    from delivery_mission.robot_screen_node import far_view
    v = far_view("to_waiting_room", "김*록님")
    assert v["title"] == "약 배달 중입니다" and v["subtitle"] == "길을 비켜 주세요"
    assert "김*록님" in far_view("approaching", "김*록님")["title"]
    assert far_view("handover", "김*록님") is None and far_view("register_appearance", "x") is None


def test_handover_pages_take_numbers_from_the_record_only():
    import json
    import os
    from delivery_mission.robot_screen_node import handover_pages
    root = os.path.join(os.path.dirname(__file__), "..", "..", "..", "..", "data", "examples", "records")
    rec = json.load(open(os.path.join(root, "MOCK-RX-001.json"), encoding="utf-8"))
    pages = handover_pages(rec)
    assert pages[0]["big"] == "하루 3번, 식후 30분" and "1캡슐" in pages[0]["small"]
    assert pages[1]["big"] == "5일 동안 드세요"
    assert pages[-1]["big"] == rec["cautions"][0]


def test_trust_marks_stay_on_screen():
    from delivery_mission.robot_screen_node import trust_marks
    assert trust_marks("idle", "", False) == ["옷차림 사진은 전달 뒤 삭제"]
    assert trust_marks("idle", "reset", False) == trust_marks("idle", "", False)
    assert trust_marks("to_pharmacy", "", True) == ["약사 확인 처방", "옷차림 사진은 전달 뒤 삭제"]
    assert trust_marks("handover", "", True) == ["약사 확인 처방", "약 봉투 대조 완료", "옷차림 사진은 전달 뒤 삭제"]


def test_bundled_fonts_are_served_and_paths_are_refused():
    from delivery_mission.robot_screen_node import font_bytes, web_bytes
    css = web_bytes("style.css").decode("utf-8")
    for name in ("Pretendard-Regular.subset.woff2", "Pretendard-ExtraBold.subset.woff2"):
        assert f"/fonts/{name}" in css
        data = font_bytes(name)
        assert data is not None and data[:4] == b"wOF2"
    assert font_bytes("../setup.py") is None and font_bytes("x.woff2") is None


def test_design_files_are_separate_and_served():
    """화면 디자인은 web/ 파일(index.html, style.css, app.js)에 있고 노드는 읽어서 내보내기만 한다."""
    from delivery_mission.robot_screen_node import web_bytes
    html = web_bytes("index.html").decode("utf-8")
    assert "__INIT__" in html and "__TIMING__" in html
    assert '/web/style.css' in html and '/web/app.js' in html
    js = web_bytes("app.js").decode("utf-8")
    assert "TIMING.confirm" in js and "render(INIT)" in js and "__" not in js
    assert web_bytes("../setup.py") is None and web_bytes("secret.txt") is None
