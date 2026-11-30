"""reobserve_compare 순수 함수 테스트 (합성 이미지, 가짜 검출; ROS·가중치 불필요)."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from reobserve_compare import (  # noqa: E402
    DEFAULT_CONFIG, Detection, RegistrationError, evaluate_view, load_config, register_reference,
)

BLUE, BLACK, BEIGE, GREY = (200, 80, 25), (13, 13, 13), (199, 224, 235), (170, 178, 178)  # BGR


def person(img, x, top=40, height=400, width=100, upper=BLUE, lower=BLACK):
    """Paint a person box: top half upper colour, bottom half lower colour. Returns the bbox."""
    img[top:top + height // 2, x:x + width] = upper
    img[top + height // 2:top + height, x:x + width] = lower
    return (float(x), float(top), float(x + width), float(top + height))


@pytest.fixture(scope="module")
def cfg():
    return load_config(DEFAULT_CONFIG)


def blank():
    return np.full((480, 640, 3), 230, np.uint8)


def reference(cfg):
    img = blank()
    return register_reference(img, [Detection(person(img, 270), 0.9)], cfg[0])


def test_registration_needs_exactly_one_person(cfg):
    img = blank()
    dets = [Detection(person(img, 100), 0.9), Detection(person(img, 400), 0.8)]
    with pytest.raises(RegistrationError, match="exactly 1"):
        register_reference(img, dets, cfg[0])
    with pytest.raises(RegistrationError):
        register_reference(img, [], cfg[0])


def test_same_visible_clothing_is_ambiguous_hold(cfg):
    # Front view: a grey screen covers both lower bodies, the boxes still reach it.
    img = blank()
    boxes = [person(img, 120, lower=GREY), person(img, 400, lower=GREY)]
    view = evaluate_view(img, [Detection(b, s) for b, s in zip(boxes, (0.9, 0.8))], reference(cfg), *cfg)
    assert view["decision"] == "HOLD"
    assert view["margin"] is not None and view["margin"] < 0.1
    for row in view["candidates"]:
        assert row["upper_score"] > 0.9
        assert row["lower_visible_fraction"] == 1.0


def test_differing_trousers_match_target(cfg):
    img = blank()
    target, lookalike = person(img, 120, lower=BLACK), person(img, 400, lower=BEIGE)
    view = evaluate_view(img, [Detection(lookalike, 0.9), Detection(target, 0.8)], reference(cfg), *cfg)
    assert view["decision"] == "MATCH"
    assert view["best_index"] == 1                       # target, though YOLO ranked it second
    assert view["best_score"] >= 0.6 and view["margin"] >= 0.1
    rows = {r["index"]: r for r in view["candidates"]}
    assert rows[1]["rank"] == 1 and rows[0]["rank"] == 2
    assert rows[1]["lower_score"] > rows[0]["lower_score"]
    assert rows[0]["yolo_score"] == 0.9
    assert set(rows[0]) >= {"upper_score", "lower_score", "upper_visible_fraction", "lower_visible_fraction",
                            "weighted_score", "lower_roi", "bbox"}


def test_single_candidate_has_no_margin(cfg):
    img = blank()
    view = evaluate_view(img, [Detection(person(img, 270), 0.9)], reference(cfg), *cfg)
    assert view["margin"] is None and view["second_score"] is None
    assert view["decision"] == "MATCH"


def test_truncated_lower_part_scores_on_upper_only(cfg):
    img = blank()
    box = person(img, 270, top=200, height=400)           # box runs off the bottom of the image
    view = evaluate_view(img, [Detection(box, 0.9)], reference(cfg), *cfg)
    row = view["candidates"][0]
    assert row["lower_reason"] == "truncated" and row["lower_score"] is None
    assert row["weighted_score"] == row["upper_score"]
