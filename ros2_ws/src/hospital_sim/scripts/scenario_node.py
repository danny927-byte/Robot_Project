#!/usr/bin/env python3
"""Scenario driver (simulation side only): moves the registered patient to a waiting-room seat.

After registration the robot leaves for the pharmacy (``move_on_state``); this node then moves
``patient_a`` to its ``seat`` from the layout. If the person has a ``seat_walk`` block
(``path`` from the registration spot to the seat, ``speed`` m/s) the patient walks the path once
in simulation time and stops at the seat facing the seat yaw, so the demo shows "the patient
walked to the waiting room". Without it the patient is teleported as before. Poses are set with
the Gazebo set_pose service (gz-transport Python bindings, ``gz service`` CLI as a fallback).
While the robot is closer than ``seat_walk.pause_dist`` in front of the patient, the patient waits.

This node is part of the simulated world, not of the robot. Perception and
mission nodes never receive the patient's name or pose from here.
"""
import math
import subprocess

import rclpy
from rclpy.executors import ExternalShutdownException
import yaml
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from delivery_interfaces.msg import DeliveryStatus


def path_length(path):
    return sum(math.dist(a, b) for a, b in zip(path, path[1:]))


def oneway_pose(path, speed, t, end_yaw):
    """(x, y, yaw, arrived) after walking ``t`` s once along ``path``; at the end it faces ``end_yaw``."""
    s = max(0.0, speed * t)
    for a, b in zip(path, path[1:]):
        seg = math.dist(a, b)
        if s < seg:
            f = s / seg
            return a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), math.atan2(b[1] - a[1], b[0] - a[0]), False
        s -= seg
    return path[-1][0], path[-1][1], end_yaw, True


def robot_ahead(person, robot, dist):
    """True if ``robot`` (x, y) is within ``dist`` of ``person`` (x, y, yaw) and not behind it."""
    dx, dy = robot[0] - person[0], robot[1] - person[1]
    if math.hypot(dx, dy) > dist:
        return False
    return dx * math.cos(person[2]) + dy * math.sin(person[2]) > -0.1


class Scenario(Node):
    def __init__(self):
        super().__init__("scenario")
        self.declare_parameter("layout_file", "")
        self.declare_parameter("move_on_state", "to_pharmacy")
        with open(self.get_parameter("layout_file").value, encoding="utf-8") as f:
            layout = yaml.safe_load(f)
        self.world = layout["world_name"]
        people = layout["people"]
        self.moves = {name: spec["seat"] for name, spec in people.items() if "seat" in spec}
        self.walks = {name: people[name]["seat_walk"] for name in self.moves if "seat_walk" in people[name]}
        self.done = set()
        self.walking = {}            # name -> seconds walked (pauses excluded)
        self.paused_s = {}
        self.last_t = None
        self._gz = self._gz_transport()
        from tf2_ros import Buffer, TransformListener
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(DeliveryStatus, "/delivery/status", self._on_status, qos)
        self.create_timer(0.1, self._tick)

    def _gz_transport(self):
        try:
            from gz.msgs10.boolean_pb2 import Boolean
            from gz.msgs10.pose_pb2 import Pose
            from gz.transport13 import Node as GzNode
        except ImportError:
            return None
        return GzNode(), Pose, Boolean

    def _on_status(self, msg):
        if msg.state != self.get_parameter("move_on_state").value:
            return
        for name, (x, y, yaw) in self.moves.items():
            if name in self.done or name in self.walking:
                continue
            if name in self.walks:
                self.walking[name] = 0.0
                self.paused_s[name] = 0.0
                self.get_logger().info(f"scenario: {name} starts walking to ({x}, {y})")
                continue
            ok = self._set_pose(name, x, y, yaw)
            self.get_logger().info(f"scenario: move {name} -> ({x}, {y}) {'ok' if ok else 'FAILED'}")
            if ok:
                self.done.add(name)

    def _robot_xy(self):
        try:
            tr = self.tf.lookup_transform("map", "base_link", rclpy.time.Time())
        except Exception:  # noqa: BLE001 - TF not ready yet
            return None
        return tr.transform.translation.x, tr.transform.translation.y

    def _tick(self):
        now = self.get_clock().now()
        dt = 0.0 if self.last_t is None else (now - self.last_t).nanoseconds * 1e-9
        self.last_t = now
        if not self.walking or dt <= 0 or dt > 1.0:   # nothing to do, or sim clock jumped
            return
        robot = self._robot_xy()
        for name in list(self.walking):
            w, seat = self.walks[name], self.moves[name]
            path = [tuple(p) for p in w["path"]] + [tuple(seat[:2])]
            pose = oneway_pose(path, w["speed"], self.walking[name], seat[2])
            if robot is not None and not pose[3] and robot_ahead(pose, robot, w.get("pause_dist", 0.8)):
                self.paused_s[name] += dt
                continue
            self.walking[name] += dt
            x, y, yaw, arrived = oneway_pose(path, w["speed"], self.walking[name], seat[2])
            ok = self._set_pose(name, x, y, yaw)
            if arrived and ok:
                walked = self.walking.pop(name)
                self.done.add(name)
                self.get_logger().info(f"scenario: move {name} -> ({x}, {y}) ok (walked {walked:.1f}s, "
                                       f"paused {self.paused_s[name]:.1f}s)")

    def _set_pose(self, name, x, y, yaw):
        qz, qw = math.sin(yaw / 2), math.cos(yaw / 2)
        service = f"/world/{self.world}/set_pose"
        if self._gz:
            node, Pose, Boolean = self._gz
            req = Pose()
            req.name = name
            req.position.x, req.position.y, req.position.z = x, y, 0.0
            req.orientation.z, req.orientation.w = qz, qw
            ok, rep = node.request(service, req, Pose, Boolean, 1000)
            return ok and rep.data
        req = (f'name: "{name}", position: {{x: {x}, y: {y}, z: 0}}, '
               f'orientation: {{x: 0, y: 0, z: {qz}, w: {qw}}}')
        cmd = ["gz", "service", "-s", service, "--reqtype", "gz.msgs.Pose",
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
