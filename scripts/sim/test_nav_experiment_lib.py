import pytest
import yaml

from nav_experiment_lib import Result, load_goals, read_results, summarize, write_result
from plot_experiment import plot


def test_layout(tmp_path):
    path = tmp_path / "layout.yaml"
    path.write_text(yaml.safe_dump({"locations": {"a": [1, 2, .5], "b": [0, 3, -1]}}))
    assert load_goals(path, ["b", "a"]) == [("b", 0, 3, -1), ("a", 1, 2, .5)]
    with pytest.raises(ValueError, match="missing"):
        load_goals(path, ["missing"])


def test_results(tmp_path):
    paths = []
    rows = []
    for controller, trials in [("rpp", [("SUCCEEDED", 2), ("SUCCEEDED", 4), ("TIMEOUT", 9)]),
                               ("mppi", [("REJECTED", 0)])]:
        path = tmp_path / f"{controller}.csv"
        paths.append(path)
        with path.open("w+", newline="") as stream:
            for status, sim in trials:
                row = Result(controller, 1, "home", status, None, sim, sim*2, .1, .2, 2, .2, .3, "start")
                write_result(stream, row)
                rows.append(row)
                assert list(read_results(path))[-1] == row
    assert rows[0].rtf == .5
    assert rows[-1].rtf is None
    import csv
    with paths[-1].open() as stream:
        assert next(csv.DictReader(stream))["rtf"] == ""
    stats = summarize(rows)
    assert stats["rpp", "home"]["success_rate"] == pytest.approx(2/3)
    assert stats["rpp", "home"]["sim_s"] == pytest.approx((3, 3, 3.9))
    assert stats["mppi", "home"]["success_rate"] == 0
    assert stats["mppi", "home"]["sim_s"] is None
    png = tmp_path / "comparison.png"
    plot(paths, png)
    assert png.read_bytes().startswith(b"\x89PNG\r\n\x1a\n")
