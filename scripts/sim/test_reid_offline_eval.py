"""Tests for the ground-truth labelling and decision rule of reid_offline_eval.py."""
import sys
from collections import namedtuple
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import reid_offline_eval as ev  # noqa: E402

Det = namedtuple("Det", "bbox")


def people(*pairs):
    return [{"entity": e, "u": u} for e, u in pairs]


def test_label_by_projected_column():
    dets = [Det((100, 0, 160, 300)), Det((400, 0, 460, 300)), Det((600, 0, 640, 300))]
    got = ev.label_detections(dets, people(("a", 130), ("b", 425), ("c", 650), ("d", None)))
    assert got == ["a", "b", "c"]          # c is cut at the right edge: centre projects outside the image


def test_unknown_and_ambiguous():
    dets = [Det((100, 0, 160, 300)), Det((300, 0, 400, 300))]
    got = ev.label_detections(dets, people(("a", 250), ("b", 345), ("c", 355)))
    assert got == ["unknown", "ambiguous"]


def test_decide_and_outcome():
    assert ev.decide([], 0.5, 0.1)[0] == ev.HOLD
    dec, ch, best, margin = ev.decide([("patient_a", 0.9), ("x", 0.5)], 0.6, 0.1)
    assert (dec, ch) == (ev.MATCH, "patient_a") and abs(margin - 0.4) < 1e-9
    assert ev.decide([("x", 0.9), ("patient_a", 0.85)], 0.6, 0.1)[0] == ev.HOLD
    assert ev.outcome(ev.MATCH, "x", True) == "wrong_match"
    assert ev.outcome(ev.HOLD, None, False) == "hold_target_absent"


def test_auc():
    assert ev.auc([0.9, 0.8], [0.1, 0.2]) == 1.0
    assert ev.auc([0.5], [0.5]) == 0.5
