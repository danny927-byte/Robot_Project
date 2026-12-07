"""Pure helpers of scripts/scenario_node.py (patient walk to the waiting-room seat)."""
import math
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "scripts"))
from scenario_node import oneway_pose, path_length, robot_ahead  # noqa: E402

PATH = [(0.0, 0.0), (2.0, 0.0), (2.0, 1.0)]


class OnewayPoseTests(unittest.TestCase):
    def test_start_and_heading(self):
        self.assertEqual(oneway_pose(PATH, 1.0, 0.0, 0.5), (0.0, 0.0, 0.0, False))

    def test_middle_of_second_segment(self):
        x, y, yaw, arrived = oneway_pose(PATH, 1.0, 2.5, 0.5)
        self.assertAlmostEqual(x, 2.0)
        self.assertAlmostEqual(y, 0.5)
        self.assertAlmostEqual(yaw, math.pi / 2)
        self.assertFalse(arrived)

    def test_stops_at_end_with_end_yaw(self):
        self.assertEqual(path_length(PATH), 3.0)
        for t in (3.0, 10.0):
            self.assertEqual(oneway_pose(PATH, 1.0, t, -1.0), (2.0, 1.0, -1.0, True))

    def test_never_walks_back(self):
        xs = [oneway_pose(PATH, 1.0, t / 10, 0.0)[0] for t in range(60)]
        self.assertEqual(xs, sorted(xs))


class RobotAheadTests(unittest.TestCase):
    def test_ahead_close(self):
        self.assertTrue(robot_ahead((0, 0, 0), (0.5, 0.0), 0.8))

    def test_behind_or_far(self):
        self.assertFalse(robot_ahead((0, 0, 0), (-0.5, 0.0), 0.8))
        self.assertFalse(robot_ahead((0, 0, 0), (1.0, 0.0), 0.8))


if __name__ == "__main__":
    unittest.main()
