"""RViz demo overlay: place labels from the layout and the mission state (display only).

Publishes ``/demo/markers`` (visualization_msgs/MarkerArray) once a second:
* a pin and a name for every layout location (map frame),
* the mission state above the robot (``robot_frame``, follows the robot),
* a fixed banner (``banner_xy``, map frame) with the delivery id and state.
Subscribes ``/delivery/status`` (latched). Nothing here feeds back into the mission.
"""
import yaml
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray

from delivery_interfaces.msg import DeliveryStatus
from delivery_mission.core.demo_markers import mission_banner, place_labels, state_line

STATE_COLORS = {"done": (0.3, 1.0, 0.3), "failed": (1.0, 0.35, 0.35), "cancelled": (1.0, 0.6, 0.2)}


class DemoMarkersNode(Node):
    def __init__(self):
        super().__init__("demo_markers")
        p = self.declare_parameter
        p("layout_file", "")
        p("map_frame", "map")
        p("robot_frame", "base_link")
        p("robot_text_z", 1.9)
        p("banner_xy", [14.75, 12.0])  # lobby layout: the walled-off east block, inside the demo RViz view
        with open(self.get_parameter("layout_file").value, encoding="utf-8") as f:
            layout = yaml.safe_load(f)
        self.places = place_labels(layout.get("locations", {}))
        self.banner_xy = tuple(float(v) for v in self.get_parameter("banner_xy").value)
        self.state, self.delivery_id, self.reason = "", "", ""
        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(MarkerArray, "/demo/markers", 2)
        self.create_subscription(DeliveryStatus, "/delivery/status", self._on_status, latched)
        self.create_timer(1.0, self._publish)

    def _on_status(self, msg):
        self.state, self.delivery_id, self.reason = msg.state, msg.delivery_id, msg.reason
        self._publish()

    def _marker(self, ns, mid, frame, mtype):
        m = Marker()
        m.header.frame_id = frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
        m.pose.orientation.w = 1.0
        m.frame_locked = True
        return m

    def _publish(self):
        out = MarkerArray()
        mf = self.get_parameter("map_frame").value
        for i, (key, label, x, y) in enumerate(self.places):
            main = not key.startswith("obs_")
            pin = self._marker("place_pins", i, mf, Marker.CYLINDER)
            pin.pose.position.x, pin.pose.position.y, pin.pose.position.z = x, y, 0.02
            pin.scale.x = pin.scale.y = 0.45 if main else 0.25
            pin.scale.z = 0.04
            pin.color.r, pin.color.g, pin.color.b, pin.color.a = (0.2, 0.6, 1.0, 0.8) if main else (0.6, 0.6, 0.9, 0.6)
            text = self._marker("place_labels", i, mf, Marker.TEXT_VIEW_FACING)
            text.pose.position.x, text.pose.position.y, text.pose.position.z = x, y - (0.55 if main else 0.35), 0.5
            text.scale.z = 0.45 if main else 0.3
            text.color.r = text.color.g = text.color.b = 1.0
            text.color.a = 1.0 if main else 0.75
            text.text = label
            out.markers += [pin, text]

        r, g, b = STATE_COLORS.get(self.state, (1.0, 0.9, 0.2))
        robot = self._marker("mission_state", 0, self.get_parameter("robot_frame").value, Marker.TEXT_VIEW_FACING)
        robot.pose.position.y = 0.9  # beside the robot in the top-down view, clear of the footprint
        robot.pose.position.z = self.get_parameter("robot_text_z").value
        robot.scale.z = 0.4
        robot.color.r, robot.color.g, robot.color.b, robot.color.a = r, g, b, 1.0
        robot.text = state_line(self.state, self.reason)
        banner = self._marker("mission_state", 1, mf, Marker.TEXT_VIEW_FACING)
        banner.pose.position.x, banner.pose.position.y = self.banner_xy
        banner.pose.position.z = 0.5
        banner.scale.z = 0.6
        banner.color.r, banner.color.g, banner.color.b, banner.color.a = r, g, b, 1.0
        banner.text = mission_banner(self.state, self.delivery_id, self.reason)
        out.markers += [robot, banner]
        self.pub.publish(out)


def main():
    rclpy.init()
    node = DemoMarkersNode()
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
