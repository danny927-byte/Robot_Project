"""Static checks of the robot profiles in config/robots.yaml (no Gazebo, no ROS).

The launch files publish the sensor TFs from robots.yaml, while Gazebo renders
the sensors at the <pose> written in each model.sdf. If the two drift apart,
person positions from depth + TF land in the wrong place, so they are compared
here. Bridge files must expose the same ROS topics for every robot so the
perception, QR and Nav2 nodes work unchanged.
"""
import math
import os
import unittest
import xml.etree.ElementTree as ET

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
BRINGUP = os.path.join(os.path.dirname(PKG), "hospital_bringup")
ROS_TOPICS = {"/clock", "/cmd_vel", "/odom", "/tf", "/scan",
              "/camera/image", "/camera/depth_image", "/camera/camera_info"}


def load_yaml(path):
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f)


ROBOTS = load_yaml(os.path.join(PKG, "config", "robots.yaml"))


def floats(text):
    return [float(v) for v in text.split()]


def sensor_pose_in_base(link, sensor):
    """Sensor pose relative to base_link's origin (link pose + sensor pose; links here have no rotation)."""
    lp = floats(link.findtext("pose", "0 0 0 0 0 0"))
    sp = floats(sensor.findtext("pose", "0 0 0 0 0 0"))
    assert lp[3:] == [0, 0, 0], "base_link with rotation is not supported by this check"
    return [lp[i] + sp[i] for i in range(3)], sp[3:]


class RobotProfileTests(unittest.TestCase):
    def test_default_robot_listed_first(self):
        self.assertEqual(next(iter(ROBOTS)), "turtlebot4_mast")

    def test_profiles(self):
        for name, prof in ROBOTS.items():
            with self.subTest(robot=name):
                self._check_profile(name, prof)

    def _check_profile(self, name, prof):
        sdf = ET.parse(os.path.join(PKG, "models", prof["model"], "model.sdf")).getroot()
        model = sdf.find("model")
        self.assertEqual(model.get("name"), prof["model"])
        link = model.find("link[@name='base_link']")
        self.assertIsNotNone(link, "base_link must carry the sensors")

        lidar = link.find("sensor[@type='gpu_lidar']")
        cam = link.find("sensor[@type='rgbd_camera']")
        for sensor, spec, frame in ((lidar, prof["lidar"], prof["lidar"]["frame"]),
                                    (cam, prof["camera"], prof["camera"]["optical_frame"])):
            xyz, rpy = sensor_pose_in_base(link, sensor)
            for a, b in zip(xyz + rpy, spec["xyz"] + spec["rpy"]):
                self.assertAlmostEqual(a, b, places=4, msg=f"{sensor.get('name')} pose != robots.yaml")
            self.assertEqual(sensor.findtext("gz_frame_id"), frame)

        c = prof["camera"]
        self.assertAlmostEqual(float(cam.findtext("camera/horizontal_fov")), c["hfov"])
        self.assertEqual(int(cam.findtext("camera/image/width")), c["width"])
        self.assertEqual(int(cam.findtext("camera/image/height")), c["height"])
        self.assertTrue(math.isclose(c["width"] / c["height"], 4 / 3), "keep 4:3 (VFOV used by tests)")

        drive = model.find("plugin[@name='gz::sim::systems::DiffDrive']")
        tf_topic = drive.findtext("tf_topic")
        self.assertEqual(tf_topic, f"/model/{prof['model']}/tf")
        self.assertEqual(drive.findtext("child_frame_id"), "base_link")

        bridge = load_yaml(os.path.join(PKG, "config", prof["bridge"]))
        by_ros = {e["ros_topic_name"]: e["gz_topic_name"] for e in bridge}
        self.assertEqual(set(by_ros), ROS_TOPICS)
        self.assertEqual(by_ros["/tf"], tf_topic)
        cam_topic = "/" + cam.findtext("topic").strip("/")
        for kind in ("image", "depth_image", "camera_info"):
            self.assertEqual(by_ros[f"/camera/{kind}"], f"{cam_topic}/{kind}")
        self.assertEqual(by_ros["/scan"], "/" + lidar.findtext("topic").strip("/"))

        lidar_min = float(lidar.findtext("lidar/range/min"))
        lidar_max = float(lidar.findtext("lidar/range/max"))
        nav = load_yaml(os.path.join(BRINGUP, "config", "nav2_rpp.yaml"))
        if prof["nav2_overrides"]:
            over = load_yaml(os.path.join(BRINGUP, "config", prof["nav2_overrides"]))
            for node, values in over.items():
                self.assertIn(node, nav, f"override for unknown Nav2 node {node}")
                nav[node] = self._merge(nav[node], values)
        amcl = nav["amcl"]["ros__parameters"]
        self.assertAlmostEqual(amcl["laser_min_range"], lidar_min)
        self.assertAlmostEqual(amcl["laser_max_range"], lidar_max)
        radius = nav["global_costmap"]["global_costmap"]["ros__parameters"]["robot_radius"]
        self.assertEqual(radius, nav["local_costmap"]["local_costmap"]["ros__parameters"]["robot_radius"])
        body = model.find("link[@name='base_link']/collision/geometry/cylinder/radius")
        self.assertGreaterEqual(radius, float(body.text), "Nav2 robot_radius smaller than the body")
        self.assertGreater(prof["footprint_radius"], radius, "approach footprint below Nav2 radius")

    def _merge(self, base, over):
        out = dict(base)
        for k, v in over.items():
            out[k] = self._merge(base.get(k, {}), v) if isinstance(v, dict) else v
        return out


if __name__ == "__main__":
    unittest.main()
