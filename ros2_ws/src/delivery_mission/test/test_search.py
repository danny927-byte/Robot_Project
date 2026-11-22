"""Pure geometry, strategy and mission boundary checks."""
import math
from pathlib import Path
import sys

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from delivery_mission.core import mission as M
from delivery_mission.core.search import SearchPlanner, layout_geometry, visible_seats


def test_visibility_boundaries():
    point = (0, 0, 0)
    assert visible_seats(point, {"edge": (1, 1), "outside": (1, 1.01)}, [],
                         hfov=math.pi / 2) == {"edge"}
    assert visible_seats(point, {"edge": (6, 0), "far": (6.01, 0)}, []) == {"edge"}
    assert visible_seats(point, {"blocked": (3, 0)}, [(2, -1, 2, 0)]) == set()


def test_fixed_order_and_rounds():
    planner = SearchPlanner(["b", "a"], search_rounds=2)
    assert [planner.next_point((0, 0)) for _ in range(5)] == ["b", "a", "b", "a", None]


def test_coverage_skips_redundant_point_and_reopens_next_round():
    points = {"first": (0, 0, 0), "redundant": (0, 0, 0), "other": (0, 2, 0)}
    planner = SearchPlanner(points, "coverage_cost", points=points,
                            seats={"a": (1, 0), "b": (1, 2)}, cost_fn=lambda *_: 1)
    assert planner.next_point((0, 0)) == "first"
    planner.observe()
    assert planner.next_point((0, 0)) == "other"
    planner.observe()
    assert planner.next_point((0, 0)) == "first"
    assert planner.round == 1
    assert planner.visited == ["first", "other"]
    assert planner.seen == {"a", "b"}


def test_extra_coverage_can_outweigh_distance():
    points = {"near": (0, 1, 0), "far": (0, 3, 0)}
    seats = {"near": (1, 1), **{str(i): (2 + i / 10, 3) for i in range(4)}}
    planner = SearchPlanner(points, "coverage_cost", points=points, seats=seats)
    assert planner.next_point((0, 0)) == "far"


def test_mission_exhaustion_and_hold_retry():
    config = M.MissionConfig(observation_points=("obs",), search_rounds=2,
                             search_strategy="coverage_cost", observations_per_point=2)
    planner = SearchPlanner(config.observation_points, config.search_strategy,
                            points={"obs": (0, 0, 0)}, seats={"seat": (1, 0)}, search_rounds=2)
    mission = M.DeliveryMission(config, planner=planner)
    mission.start()
    mission.on_prescription("test")
    mission.on_appearance(True)
    mission.on_nav_result(mission.active_nav_tag, True)
    mission.on_preparation_status("ready", 0)
    mission.on_bag(True)
    mission.on_nav_result(mission.active_nav_tag, True)
    for _ in range(2):
        mission.on_nav_result(mission.active_nav_tag, True)
        cmds = mission.on_find_result(M.HOLD, reason="ambiguous")
        assert len(cmds) == 1 and isinstance(cmds[0], M.FindTarget)
        mission.on_find_result(M.HOLD, reason="ambiguous")
    assert mission.state == M.FAILED
    assert mission.reason == "target_not_found:ambiguous"


def test_current_layout_visibility_table():
    path = Path(__file__).resolve().parents[2] / "hospital_sim/config/hospital_layout.yaml"
    points, seats, walls = layout_geometry(yaml.safe_load(path.read_text()))
    assert points and seats
    print("| 관찰 지점 | 보이는 좌석 |\n| --- | --- |")
    for name, point in points.items():
        print(f"| {name} | {', '.join(sorted(visible_seats(point, seats, walls))) or '없음'} |")


def test_layout_seats_ignore_scenario_people():
    layout = {"locations": {"obs_1": [0, 0, 0]}, "walls": [],
              "furniture": {"waiting_chair_0": [0, 0, 2, 2, 1], "desk": [5, 5, 6, 6, 1]},
              "people": {"target": {"pose": [9, 9, 0], "seat": [7, 7, 0]}}}
    _, seats, _ = layout_geometry(layout)
    assert seats == {"waiting_chair_0": (1.0, 1.0)}
