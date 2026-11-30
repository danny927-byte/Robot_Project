"""Tests for reid_delivery_eval.py on synthetic launch logs."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import reid_delivery_eval as ev  # noqa: E402

P = "[mission_node-12] [INFO] [1.0] [delivery_mission]: [DLV-1] "
A = "[appearance_node-10] [INFO] [1.0] [appearance]: "


def write(tmp_path, lines):
    d = tmp_path / "run"
    d.mkdir()
    (d / "launch.log").write_text("\n".join(lines) + "\n")
    return d


def test_correct_handover(tmp_path):
    d = write(tmp_path, [
        P + "search_move point=obs_1 round=0",
        A + "find DLV-1: hold below_min_score best=0.186 margin=0.034 n=2",
        P + "search_move point=obs_2 round=0",
        A + "find DLV-1: match ok best=0.880 margin=nan n=1",
        A + "locate DLV-1: ok pos=(5.45,8.80) depth=2.8m",
        P + "virtual handover complete",
        P + "done virtual_handover"])
    r = ev.parse(d, "reid_present")
    assert (r["outcome"], r["handed_to"], r["finds"], r["holds"], r["search_moves"]) == \
        ("correct_handover", "patient_a", 2, 1, 2)


def test_wrong_handover_to_twin_and_held(tmp_path):
    d = write(tmp_path, [A + "locate DLV-1: ok pos=(2.40,8.20) depth=2.8m", P + "virtual handover complete",
                         P + "done virtual_handover"])
    r = ev.parse(d, "reid_twin_legacy")
    assert (r["outcome"], r["handed_to"]) == ("wrong_handover", "d_twin")
    d2 = tmp_path / "x"
    d2.mkdir()
    (d2 / "launch.log").write_text(P + "failed target_not_found:below_min_score\n")
    assert ev.parse(d2, "reid_same_top_absent")["outcome"] == "held_to_end"


def test_scene_of():
    assert ev.scene_of("reid_near_green_absent_legacy") == "near_green_absent"
    assert "patient_a" not in ev.ground_truth("same_top_absent")
