#!/usr/bin/env python3
"""Scenario driver (simulation side only): the registered patient's movements.

1. ``show_qr`` (layout person block): before the mission the patient stands in front of the robot holding
   the prescription QR board (``board``, ``board_ahead`` m in front, ``board_z`` high).
2. On ``step_back_state`` (register_appearance) the board is put away (under the floor) and the patient
   steps back to the layout ``pose`` for the full-body registration (the mission waits register_delay_s).
3. On ``move_on_state`` (to_pharmacy) the patient walks ``seat_walk.path`` to the ``seat`` once and stands
   there facing the seat yaw (or is teleported without ``seat_walk``). While the robot is closer than
   ``seat_walk.pause_dist`` in front of the patient, the patient waits.

Poses go through the Gazebo set_pose service (gz-transport Python bindings, ``gz service`` CLI fallback),
in simulation time. This node is part of the simulated world, not of the robot. Perception and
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
        self.declare_parameter("step_back_state", "register_appearance")
        with open(self.get_parameter("layout_file").value, encoding="utf-8") as f:
            layout = yaml.safe_load(f)
        self.world = layout["world_name"]
        people = layout["people"]
        self.people = people
        self.boards = layout.get("qr_boards", {})
        self.moves = {name: spec["seat"] for name, spec in people.items() if "seat" in spec}
        self.shows = {name: spec["show_qr"] for name, spec in people.items() if "show_qr" in spec}
        self.done = set()
        self.walking = {}            # name -> {"path", "speed", "yaw", "pause", "t", "paused", "label"}
        self.pending_show = set(self.shows)
        self.next = layout.get("next_patient")     # demo ending: the next patient after the reset
        self.next_phase = "waiting"                # waiting -> coming -> showing -> stepping_back -> done
        self.last_t = None
        self._gz = self._gz_transport()
        from tf2_ros import Buffer, TransformListener
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(DeliveryStatus, "/delivery/status", self._on_status, qos)
        self.create_timer(0.1, self._tick)
        if self.shows:
            self.create_timer(1.0, self._place_shows)

    def _gz_transport(self):
        try:
            from gz.msgs10.boolean_pb2 import Boolean
            from gz.msgs10.pose_pb2 import Pose
            from gz.transport13 import Node as GzNode
        except ImportError:
            return None
        return GzNode(), Pose, Boolean

    def _place_shows(self):
        """Before the mission: the patient stands in front of the robot holding the prescription QR board."""
        for name in list(self.pending_show):
            sh = self.shows[name]
            x, y, yaw = sh["pose"]
            bx, by = x + sh.get("board_ahead", 0.2) * math.cos(yaw), y + sh.get("board_ahead", 0.2) * math.sin(yaw)
            board = self.boards[sh["board"]]
            # The model origin is on the floor and its board link sits at the layout board height.
            model_z = sh.get("board_z", board["pose"][2]) - board["pose"][2]
            if self._set_pose(name, x, y, yaw) and self._set_pose(sh["board"], bx, by, board["pose"][3], model_z):
                self.pending_show.discard(name)
                self.get_logger().info(f"scenario: {name} shows {sh['board']} at ({bx:.2f}, {by:.2f})")

    def _next_shows(self):
        n = self.next
        x, y, yaw = n["show_pose"]
        board = self.boards[n["board"]]
        bx, by = x + n.get("board_ahead", 0.2) * math.cos(yaw), y + n.get("board_ahead", 0.2) * math.sin(yaw)
        if self._set_pose(n["board"], bx, by, board["pose"][3], n.get("board_z", board["pose"][2]) - board["pose"][2]):
            self.next_phase = "showing"
            self.get_logger().info(f"scenario: {n['model']} shows {n['board']} at ({bx:.2f}, {by:.2f})")

    def _start_walk(self, name, path, speed, yaw, pause, label, on_arrive=None):
        self.walking[name] = {"path": [tuple(p) for p in path], "speed": speed, "yaw": yaw, "pause": pause,
                              "t": 0.0, "paused": 0.0, "label": label, "on_arrive": on_arrive}
        self.get_logger().info(f"scenario: {name} starts walking ({label}) to {tuple(path[-1])}")

    def _on_status(self, msg):
        if self.next and msg.state == "idle" and msg.reason == "reset" and self.next_phase == "waiting":
            n = self.next
            self.next_phase = "coming"
            self._start_walk(n["model"], n["walk_in"], n.get("speed", 0.9), n["show_pose"][2], 0.0, "next patient",
                             on_arrive=self._next_shows)
            return
        if (self.next and self.next_phase == "showing" and msg.state == self.get_parameter("step_back_state").value
                and msg.reason == "step_back"):
            n = self.next
            self.next_phase = "stepping_back"
            self._set_pose(n["board"], 0.0, 0.0, 0.0, -5.0)
            x, y, yaw = n["register_pose"]
            self._start_walk(n["model"], [n["show_pose"][:2], (x, y)], n.get("speed", 0.6), yaw, 0.0,
                             "next step back", on_arrive=lambda: setattr(self, "next_phase", "done"))
            return
        if msg.state == self.get_parameter("step_back_state").value:
            for name, sh in self.shows.items():
                if name in self.walking or ("back:" + name) in self.done:
                    continue
                self.done.add("back:" + name)
                self.pending_show.discard(name)
                self._set_pose(sh["board"], 0.0, 0.0, 0.0, -5.0)   # QR board put away (under the floor)
                x, y, yaw = self.people[name]["pose"]
                self._start_walk(name, [sh["pose"][:2], (x, y)], sh.get("speed", 0.6), yaw, 0.0, "step back")
        if msg.state != self.get_parameter("move_on_state").value:
            return
        for name, (x, y, yaw) in self.moves.items():
            if name in self.done:
                continue
            w = self.people[name].get("seat_walk")
            if w:
                if self.walking.get(name, {}).get("label") == "to seat":
                    continue
                self.done.add(name)
                self._start_walk(name, list(w["path"]) + [(x, y)], w["speed"], yaw, w.get("pause_dist", 0.8), "to seat")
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
            w = self.walking[name]
            pose = oneway_pose(w["path"], w["speed"], w["t"], w["yaw"])
            if w["pause"] > 0 and robot is not None and not pose[3] and robot_ahead(pose, robot, w["pause"]):
                w["paused"] += dt
                continue
            w["t"] += dt
            x, y, yaw, arrived = oneway_pose(w["path"], w["speed"], w["t"], w["yaw"])
            ok = self._set_pose(name, x, y, yaw)
            if arrived and ok:
                del self.walking[name]
                if w.get("on_arrive"):
                    w["on_arrive"]()
                self.get_logger().info(f"scenario: move {name} -> ({x}, {y}) ok ({w['label']}, walked {w['t']:.1f}s, "
                                       f"paused {w['paused']:.1f}s)")

    def _set_pose(self, name, x, y, yaw, z=0.0):
        qz, qw = math.sin(yaw / 2), math.cos(yaw / 2)
        service = f"/world/{self.world}/set_pose"
        if self._gz:
            node, Pose, Boolean = self._gz
            req = Pose()
            req.name = name
            req.position.x, req.position.y, req.position.z = x, y, z
            req.orientation.z, req.orientation.w = qz, qw
            ok, rep = node.request(service, req, Pose, Boolean, 1000)
            return ok and rep.data
        req = (f'name: "{name}", position: {{x: {x}, y: {y}, z: {z}}}, '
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
