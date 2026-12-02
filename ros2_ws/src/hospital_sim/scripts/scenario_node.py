#!/usr/bin/env python3
"""Scenario driver (simulation side only): moves the registered patient to a waiting-room seat.

After registration the robot leaves for the pharmacy; this node then teleports
``patient_a`` to its ``seat`` from the layout, standing in for "the patient
walked to the waiting room". It uses the Gazebo set_pose service.

This node is part of the simulated world, not of the robot. Perception and
mission nodes never receive the patient's name or pose from here.
"""
import subprocess

import rclpy
from rclpy.executors import ExternalShutdownException
import yaml
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from delivery_interfaces.msg import DeliveryStatus


class Scenario(Node):
    def __init__(self):
        super().__init__("scenario")
        self.declare_parameter("layout_file", "")
        self.declare_parameter("move_on_state", "to_pharmacy")
        with open(self.get_parameter("layout_file").value, encoding="utf-8") as f:
            layout = yaml.safe_load(f)
        self.world = layout["world_name"]
        self.moves = {name: spec["seat"] for name, spec in layout["people"].items() if "seat" in spec}
        self.done = set()
        qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(DeliveryStatus, "/delivery/status", self._on_status, qos)

    def _on_status(self, msg):
        if msg.state != self.get_parameter("move_on_state").value:
            return
        for name, (x, y, yaw) in self.moves.items():
            if name in self.done:
                continue
            ok = self._set_pose(name, x, y, yaw)
            self.get_logger().info(f"scenario: move {name} -> ({x}, {y}) {'ok' if ok else 'FAILED'}")
            if ok:
                self.done.add(name)

    def _set_pose(self, name, x, y, yaw):
        import math
        qz, qw = math.sin(yaw / 2), math.cos(yaw / 2)
        req = (f'name: "{name}", position: {{x: {x}, y: {y}, z: 0}}, '
               f'orientation: {{x: 0, y: 0, z: {qz}, w: {qw}}}')
        cmd = ["gz", "service", "-s", f"/world/{self.world}/set_pose", "--reqtype", "gz.msgs.Pose",
               "--reptype", "gz.msgs.Boolean", "--timeout", "2000", "--req", req]
        try:
            out = subprocess.run(cmd, capture_output=True, text=True, timeout=5)
        except (OSError, subprocess.TimeoutExpired) as exc:
            self.get_logger().error(f"set_pose failed: {exc}")
            return False
        return out.returncode == 0 and "true" in out.stdout


def main():
    rclpy.init()
    node = Scenario()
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
