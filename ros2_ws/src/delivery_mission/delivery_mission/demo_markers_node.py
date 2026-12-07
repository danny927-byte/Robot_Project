"""RViz demo 'Decision' panel (display only).

Publishes ``/demo/markers`` (visualization_msgs/MarkerArray) once a second: one text block at
``panel_xy`` (map frame) with the prescription/bag QR status (from ``/delivery/status``) and the last
re-identification decision (``/perception/reid_decision``: candidates, MATCH/HOLD, score, margin).
Nothing here feeds back into the mission.
"""
import json

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from delivery_interfaces.msg import DeliveryStatus
from delivery_mission.core.demo_markers import ORDER, decision_panel


class DemoMarkersNode(Node):
    def __init__(self):
        super().__init__("demo_markers")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("panel_xy", [14.75, 12.0])  # lobby layout: the walled-off east block
        self.state, self.reason, self.delivery_id, self.reached, self.decision = "", "", "", "", None
        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(MarkerArray, "/demo/markers", 2)
        self.create_subscription(DeliveryStatus, "/delivery/status", self._on_status, latched)
        self.create_subscription(String, "/perception/reid_decision", self._on_decision,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                            reliability=ReliabilityPolicy.RELIABLE))
        self.create_timer(1.0, self._publish)

    def _on_status(self, msg):
        if msg.delivery_id != self.delivery_id:
            self.reached = ""
        self.state, self.reason, self.delivery_id = msg.state, msg.reason, msg.delivery_id
        if msg.state in ORDER and (self.reached not in ORDER or ORDER.index(msg.state) > ORDER.index(self.reached)):
            self.reached = msg.state
        self._publish()

    def _on_decision(self, msg):
        try:
            self.decision = json.loads(msg.data)
        except ValueError:
            return
        self._publish()

    def _publish(self):
        m = Marker()
        m.header.frame_id = self.get_parameter("map_frame").value
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = "decision", 0, Marker.TEXT_VIEW_FACING, Marker.ADD
        m.pose.position.x, m.pose.position.y = (float(v) for v in self.get_parameter("panel_xy").value)
        m.pose.position.z = 0.5
        m.pose.orientation.w = 1.0
        m.scale.z = 0.45
        match = bool(self.decision and self.decision.get("decision") == "match"
                     and self.decision.get("delivery_id") == self.delivery_id)
        m.color.r, m.color.g, m.color.b, m.color.a = (0.4, 1.0, 0.4, 1.0) if match else (1.0, 0.9, 0.3, 1.0)
        m.text = decision_panel(self.state, self.reason, self.reached, self.decision, self.delivery_id)
        self.pub.publish(MarkerArray(markers=[m]))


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
