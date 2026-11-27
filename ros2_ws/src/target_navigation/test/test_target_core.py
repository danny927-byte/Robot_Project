"""Unit tests for target_navigation.core (no ROS). Synthetic depth/grids only."""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from target_navigation.core import (  # noqa: E402
    ApproachSettings, Grid, Intrinsics, back_project, candidate_goals, choose_goal,
    depth_to_meters, estimate_person_point, is_fresh, newest_synced_pair, stamps_close,
)

# 640x480, HFOV 1.047 (as in hospital_sim): fx = 320 / tan(0.5235)
FX = 320.0 / math.tan(1.047 / 2)
K = Intrinsics.from_k(640, 480, [FX, 0, 319.5, 0, FX, 239.5, 0, 0, 1])


def scene(person_z=2.0, background=6.0, box=(280, 140, 360, 420)):
    depth = np.full((480, 640), background, np.float32)
    x1, y1, x2, y2 = box
    # person silhouette narrower than its box: background shows at the box sides
    depth[y1:y2, x1 + 15:x2 - 15] = person_z
    return depth


class DepthTests(unittest.TestCase):
    def test_encodings(self):
        mm = np.array([[0, 1500]], np.uint16)
        m = depth_to_meters(mm, "16UC1")
        self.assertTrue(math.isnan(m[0, 0]))
        self.assertAlmostEqual(float(m[0, 1]), 1.5)
        self.assertEqual(depth_to_meters(np.ones((1, 1), np.float32), "32FC1").dtype, np.float32)
        with self.assertRaises(ValueError):
            depth_to_meters(mm, "8UC1")

    def test_back_projection(self):
        self.assertEqual(back_project(K.cx, K.cy, 2.0, K), (0.0, 0.0, 2.0))
        x, y, z = back_project(K.cx + FX, K.cy - FX / 2, 3.0, K)
        self.assertAlmostEqual(x, 3.0)
        self.assertAlmostEqual(y, -1.5)

    def test_person_depth_ignores_background(self):
        est = estimate_person_point(scene(), (280, 140, 360, 420), K)
        self.assertTrue(est.valid, est.reason)
        self.assertAlmostEqual(est.depth_m, 2.0, places=5)
        x, y, z = est.point_optical
        self.assertAlmostEqual(z, 2.0, places=5)
        self.assertAlmostEqual(x, (est.pixel[0] - K.cx) * 2.0 / FX, places=6)

    def test_invalid_depth_gives_no_point(self):
        d = scene()
        d[140:420, 280:360] = np.nan
        est = estimate_person_point(d, (280, 140, 360, 420), K)
        self.assertFalse(est.valid)
        self.assertIsNone(est.point_optical)
        self.assertEqual(est.reason, "too_few_samples")
        d = scene(person_z=0.1)  # closer than min_range
        self.assertFalse(estimate_person_point(d, (280, 140, 360, 420), K).valid)
        d = scene(person_z=2.0)
        d[200:300, 300:320] = np.inf  # partly invalid but enough samples left
        self.assertTrue(estimate_person_point(d, (280, 140, 360, 420), K).valid)

    def test_size_and_bbox_checks(self):
        self.assertEqual(estimate_person_point(np.ones((240, 320), np.float32), (0, 0, 10, 10), K).reason,
                         "size_mismatch:camera_info")
        self.assertEqual(estimate_person_point(scene(), (0, 0, 10, 10), K, rgb_size=(320, 240)).reason,
                         "size_mismatch:rgb")
        self.assertEqual(estimate_person_point(scene(), (10, 10, 5, 50), K).reason, "empty_bbox")
        self.assertEqual(estimate_person_point(scene(), (700, 10, 800, 50), K).reason, "empty_window")

    def test_scaled_intrinsics(self):
        k2 = K.scaled(320, 240)
        self.assertAlmostEqual(k2.fx, FX / 2)
        self.assertAlmostEqual(k2.cx, 159.75)

    def test_time_checks(self):
        self.assertTrue(stamps_close(1_000_000_000, 1_040_000_000, 0.05))
        self.assertFalse(stamps_close(1_000_000_000, 1_060_000_000, 0.05))
        self.assertTrue(is_fresh(10_000_000_000, 10_500_000_000, 1.0))
        self.assertFalse(is_fresh(10_000_000_000, 12_000_000_000, 1.0))

    def test_newest_synced_pair(self):
        # RGB-D frames 0.1 s apart; the two topics arrive separately, so the newest of each can be
        # from different frames (21 % of samples on the server, docs/08 2026-11-27).
        s = 100_000_000
        rgb = [10 * s, 11 * s, 12 * s]
        # depth of the newest RGB frame not here yet -> newest RGB that has a depth
        self.assertEqual(newest_synced_pair(rgb, [10 * s, 11 * s], 0.05), (1, 1))
        # depth one frame ahead of RGB -> newest RGB still pairs with its own depth
        self.assertEqual(newest_synced_pair(rgb, [11 * s, 12 * s, 13 * s], 0.05), (2, 1))
        # small jitter is accepted
        self.assertEqual(newest_synced_pair(rgb, [12 * s + 10_000_000], 0.05), (2, 0))
        # nothing within tolerance
        self.assertIsNone(newest_synced_pair(rgb, [5 * s], 0.05))
        self.assertIsNone(newest_synced_pair([], [10 * s], 0.05))
        self.assertIsNone(newest_synced_pair(rgb, [], 0.05))


    def test_future_and_stale_observation_at_age_limit(self):
        now = 10_000_000_000
        for direction in (-1, 1):
            self.assertTrue(is_fresh(now + direction * 1_000_000_000, now, 1.0))
            self.assertFalse(is_fresh(now + direction * 1_000_000_001, now, 1.0))

    def test_missing_16bit_depth_does_not_project(self):
        depth = depth_to_meters(np.zeros((480, 640), dtype=np.uint16), "16UC1")
        estimate = estimate_person_point(depth, (280, 140, 360, 420), K)
        self.assertFalse(estimate.valid)
        self.assertIsNone(estimate.point_optical)


def room(free=True):
    # 10 m x 10 m at 0.05 m, origin (0, 0); walls on the border.
    data = np.zeros((200, 200), np.int16)
    data[:, :2] = data[:, -2:] = data[:2, :] = data[-2:, :] = 100
    return Grid(0.05, 0.0, 0.0, 200, 200, data)


class ApproachTests(unittest.TestCase):
    def test_goal_on_robot_side_facing_person(self):
        g = choose_goal((5.0, 5.0), (1.0, 5.0), room())
        self.assertAlmostEqual(g.x, 4.0, places=6)
        self.assertAlmostEqual(g.y, 5.0, places=6)
        self.assertAlmostEqual(g.yaw, 0.0, places=6)  # facing +x, toward the person

    def test_blocked_side_is_skipped(self):
        grid = room()
        grid.data[90:110, 70:90] = 100  # obstacle exactly at the robot-side stand-off
        g = choose_goal((5.0, 5.0), (1.0, 5.0), grid)
        self.assertIsNotNone(g)
        self.assertTrue(grid.disc_free(g.x, g.y, 0.25))
        self.assertAlmostEqual(math.hypot(g.x - 5, g.y - 5), 1.0, places=6)
        self.assertGreater(abs(g.y - 5.0), 0.2)

    def test_unknown_and_off_map(self):
        grid = room()
        grid.data[:, :] = -1
        self.assertIsNone(choose_goal((5, 5), (1, 5), grid))
        self.assertTrue(candidate_goals((5, 5), (1, 5), grid, ApproachSettings(unknown_is_occupied=False)))
        closet = room()
        closet.data[80:121, 80] = closet.data[80:121, 120] = 100   # 2 m closet around (5, 5)
        closet.data[80, 80:121] = closet.data[120, 80:121] = 100
        # at 1.5 m every stand-off disc is free but lies outside the closet walls
        outside = ApproachSettings(standoff=1.5)
        self.assertTrue(closet.disc_free(3.5, 5.0, outside.footprint_radius))
        self.assertIsNone(choose_goal((5, 5), (1, 5), closet, outside))
        self.assertIsNotNone(choose_goal((5, 5), (1, 5), closet, ApproachSettings(standoff=0.6)))
        self.assertIsNone(choose_goal((5, 5), (50, 50), room()))    # person too far: refuse
        self.assertIsNone(choose_goal((float("nan"), 5), (1, 5), room()))

    def test_person_obstacle_on_costmap(self):
        grid = room()
        yy, xx = np.mgrid[0:200, 0:200]
        d = np.hypot(xx * 0.05 + 0.025 - 5.0, yy * 0.05 + 0.025 - 5.0)
        grid.data[d <= 0.2] = 100                                   # legs
        grid.data[(d > 0.2) & (d <= 0.45)] = 99                     # inscribed inflation
        grid.data[(d > 0.45) & (d <= 0.7)] = 40                     # decaying inflation
        self.assertIsNone(choose_goal((5, 5), (1, 5), grid, ApproachSettings(occupied_threshold=70)))
        g = choose_goal((5, 5), (1, 5), grid, ApproachSettings(occupied_threshold=70, person_clearance=0.5))
        self.assertAlmostEqual(g.x, 4.0, places=6)
        with self.assertRaises(ValueError):
            choose_goal((5, 5), (1, 5), grid, ApproachSettings(person_clearance=0.8))

    def test_grid_from_msg_fields(self):
        g = Grid.from_msg_fields(0.1, -1.0, -2.0, 3, 2, [0, 0, 100, -1, 0, 0])
        self.assertEqual(g.data.shape, (2, 3))
        self.assertEqual(g.to_cell(-0.95, -1.95), (0, 0))
        self.assertEqual(int(g.data[0, 2]), 100)


if __name__ == "__main__":
    unittest.main()
