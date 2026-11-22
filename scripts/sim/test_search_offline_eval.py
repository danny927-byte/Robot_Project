import csv

from search_offline_eval import evaluate, report


def test_exhaustive_eval_and_outputs(tmp_path):
    layout = {
        "locations": {"waiting_room": [0, 0, 0], "obs_1": [0, 1, 0], "obs_2": [0, 0, 0]},
        "furniture": {
            "waiting_chair_found": [1, 0, 1, 0],
            "waiting_chair_hidden": [-1, 0, -1, 0],
        },
        "walls": [],
    }
    rows = evaluate(layout)
    assert [(r["found"], r["points_visited"], r["travel_m"], r["rounds"]) for r in rows] == [
        (True, 2, 2, 1), (False, 4, 4, 2), (True, 1, 0, 1), (False, 2, 0, 2),
    ]
    assert evaluate(layout, trials=5, seed=2) == evaluate(layout, trials=5, seed=2)
    report(rows, tmp_path)
    with (tmp_path / "comparison.csv").open() as stream:
        assert len(list(csv.DictReader(stream))) == 4
    assert (tmp_path / "comparison.png").read_bytes().startswith(b"\x89PNG")
