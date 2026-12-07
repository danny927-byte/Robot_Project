"""Decimated RGB-D cloud for the demo RViz (numpy only)."""
import unittest

import numpy as np

try:
    from patient_perception.depth_cloud_node import cloud_points
except ImportError:  # rclpy/cv_bridge missing outside a sourced ROS shell
    cloud_points = None


@unittest.skipIf(cloud_points is None, "needs a sourced ROS 2 environment")
class DepthCloudTests(unittest.TestCase):
    def test_stride_and_projection(self):
        depth = np.full((480, 640), 2.0, dtype=np.float32)
        depth[0, 0] = np.nan
        k = [500.0, 0, 318.0, 0, 500.0, 240.0, 0, 0, 1]  # (318, 240) is a sampled pixel
        rgb = np.zeros((480, 640, 3), dtype=np.uint8)
        rgb[..., 0] = 255
        pts, packed = cloud_points(depth, k, 6, rgb)
        self.assertEqual(len(pts), 80 * 107 - 1)          # every 6th pixel, minus the NaN one
        self.assertTrue(np.allclose(pts[:, 2], 2.0))
        centre = pts[np.argmin(np.abs(pts[:, 0]) + np.abs(pts[:, 1]))]
        self.assertAlmostEqual(float(centre[0]), 0.0, places=5)   # sampled pixel on the optical axis
        self.assertTrue((packed == 0xFF0000).all())

    def test_out_of_range_dropped(self):
        depth = np.full((12, 12), 20.0, dtype=np.float32)
        pts, _ = cloud_points(depth, [10.0, 0, 6, 0, 10.0, 6, 0, 0, 1], 2)
        self.assertEqual(len(pts), 0)


if __name__ == "__main__":
    unittest.main()
