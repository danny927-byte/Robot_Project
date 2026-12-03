"""QR scanner: reads mock prescription / bag QR codes from the latest camera frame.

Service  /delivery/scan_qr (delivery_interfaces/ScanQr)
Subscribes /camera/image (sensor_msgs/Image)
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image

from delivery_interfaces.srv import ScanQr
from delivery_mission.core.payloads import PayloadError, payload_kind
from delivery_mission.core.qr import decode_qr


class QrScanner(Node):
    def __init__(self):
        super().__init__("qr_scanner")
        self.declare_parameter("image_topic", "/camera/image")
        self.declare_parameter("max_image_age_s", 1.0)
        self.bridge = CvBridge()
        self.latest = None
        self.create_subscription(Image, self.get_parameter("image_topic").value, self._on_image,
                                 qos_profile_sensor_data)
        self.create_service(ScanQr, "/delivery/scan_qr", self._scan)

    def _on_image(self, msg):
        self.latest = msg  # keep only the newest frame; no queue of old frames

    def _scan(self, req, res):
        msg = self.latest
        if msg is None:
            res.found, res.reason = False, "no_image"
            return res
        max_age = req.max_image_age_s or self.get_parameter("max_image_age_s").value
        age = (self.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds / 1e9
        if age > max_age:
            res.found, res.reason = False, f"stale_image:{age:.2f}s"
            return res
        image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        texts = decode_qr(image)
        if not texts:
            res.found, res.reason = False, "no_qr"
            return res
        wanted = []
        for text in texts:
            try:
                kind = payload_kind(text)
            except PayloadError:
                continue
            if not req.expected_kind or kind == req.expected_kind:
                wanted.append(text)
        res.payloads = wanted
        res.found = bool(wanted)
        res.reason = "ok" if wanted else "wrong_kind"
        self.get_logger().info(f"scan_qr kind={req.expected_kind or '*'} decoded={len(texts)} kept={len(wanted)}")
        return res


def main():
    rclpy.init()
    node = QrScanner()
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
