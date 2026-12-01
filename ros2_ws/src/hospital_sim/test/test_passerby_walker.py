"""Pure motion helpers of scripts/passerby_walker.py (no ROS)."""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "scripts"))
from passerby_walker import robot_ahead, walk_pose  # noqa: E402

PATH = [[9.0, 16.0], [9.0, 7.0]]


def close(a, b):
    return all(math.isclose(x, y, abs_tol=1e-9) for x, y in zip(a, b))


def test_walks_there_and_back():
    assert close(walk_pose(PATH, 1.0, 0.0), (9.0, 16.0, -math.pi / 2))
    assert close(walk_pose(PATH, 1.0, 4.0), (9.0, 12.0, -math.pi / 2))
    assert close(walk_pose(PATH, 1.0, 9.0)[:2], (9.0, 7.0))
    assert close(walk_pose(PATH, 1.0, 12.0), (9.0, 10.0, math.pi / 2))   # coming back
    assert close(walk_pose(PATH, 1.0, 18.0)[:2], (9.0, 16.0))
    assert close(walk_pose(PATH, 1.0, 22.0)[:2], (9.0, 12.0))           # second lap


def test_polyline():
    path = [[0.0, 0.0], [2.0, 0.0], [2.0, 2.0]]
    assert close(walk_pose(path, 1.0, 3.0), (2.0, 1.0, math.pi / 2))
    assert close(walk_pose(path, 1.0, 5.0), (2.0, 1.0, -math.pi / 2))  # coming back down
    assert close(walk_pose(path, 1.0, 7.0), (1.0, 0.0, math.pi))       # back along the first segment


def test_robot_ahead_only_in_front():
    walker = (9.0, 12.0, -math.pi / 2)   # walking toward -y
    assert robot_ahead(walker, (9.0, 11.4), 0.8)
    assert not robot_ahead(walker, (9.0, 12.6), 0.8)   # behind
    assert not robot_ahead(walker, (9.0, 10.0), 0.8)   # too far
