"""Light RGB-D point cloud for the demo RViz (display only).

Subscribes /camera/depth_image, /camera/image, /camera/camera_info; publishes /camera/points_preview
(sensor_msgs/PointCloud2, XYZRGB in the depth image frame) at most ``rate_hz`` with every ``stride``-th
pixel. The full 640x480 cloud at 10 Hz is too heavy for this CPU-only server with software rendering,
so the cloud is decimated here (stride 6 -> about 8.5k points). Nothing else uses this topic.
"""
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField

from target_navigation.core.depth import depth_to_meters


def cloud_points(depth_m, k, stride, rgb=None, max_range=8.0):
    """(N, 3) float32 optical-frame points and (N,) uint32 packed rgb from every stride-th pixel."""
    fx, fy, cx, cy = k[0], k[4], k[2], k[5]
    d = depth_m[::stride, ::stride]
    vs, us = np.mgrid[0:depth_m.shape[0]:stride, 0:depth_m.shape[1]:stride]
    ok = np.isfinite(d) & (d > 0.05) & (d < max_range)
    z = d[ok].astype(np.float32)
    x = ((us[ok] - cx) * z / fx).astype(np.float32)
    y = ((vs[ok] - cy) * z / fy).astype(np.float32)
    if rgb is not None and rgb.shape[:2] == depth_m.shape:
        c = rgb[::stride, ::stride][ok].astype(np.uint32)
        packed = (c[:, 0] << 16) | (c[:, 1] << 8) | c[:, 2]
    else:
        packed = np.full(z.shape, 0xC8C8C8, dtype=np.uint32)
    return np.stack([x, y, z], axis=1), packed


class DepthCloudNode(Node):
    def __init__(self):
        super().__init__("depth_cloud")
        self.declare_parameter("stride", 6)
        self.declare_parameter("rate_hz", 2.0)
        self.bridge, self.info, self.rgb, self.last = CvBridge(), None, None, None
        self.create_subscription(CameraInfo, "/camera/camera_info", lambda m: setattr(self, "info", m),
                                 qos_profile_sensor_data)
        self.create_subscription(Image, "/camera/image", lambda m: setattr(self, "rgb", m), qos_profile_sensor_data)
        self.create_subscription(Image, "/camera/depth_image", self._on_depth, qos_profile_sensor_data)
        self.pub = self.create_publisher(PointCloud2, "/camera/points_preview", 2)

    def _on_depth(self, msg):
        if self.info is None or self.pub.get_subscription_count() == 0:
            return
        t = Time.from_msg(msg.header.stamp).nanoseconds
        if self.last is not None and t - self.last < 1e9 / self.get_parameter("rate_hz").value:
            return
        self.last = t
        try:
            depth = depth_to_meters(self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough"), msg.encoding)
            rgb = self.bridge.imgmsg_to_cv2(self.rgb, desired_encoding="rgb8") if self.rgb is not None else None
        except ValueError:
            return
        pts, packed = cloud_points(depth, self.info.k, int(self.get_parameter("stride").value), rgb)
        data = np.zeros(len(pts), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<u4")])
        data["x"], data["y"], data["z"], data["rgb"] = pts[:, 0], pts[:, 1], pts[:, 2], packed
        out = PointCloud2(header=msg.header, height=1, width=len(pts), is_bigendian=False, point_step=16,
                          row_step=16 * len(pts), is_dense=True, data=data.tobytes())
        out.fields = [PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
                      PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
                      PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
                      PointField(name="rgb", offset=12, datatype=PointField.UINT32, count=1)]
        self.pub.publish(out)


def main():
    rclpy.init()
    node = DepthCloudNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:  # noqa: BLE001 - RCLError "context is not valid" when launch shuts down first
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
