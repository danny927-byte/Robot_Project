#!/usr/bin/env python3
"""Moving passers-by (simulation side only) and their distance to the robot (evaluation only).

Each entry of ``passersby`` in the layout that has a ``walk`` block stands at its layout ``pose`` and then walks back and forth along
``walk.path`` at ``walk.speed`` m/s, starting ``walk.start_delay_s`` after the mission reaches
``start_on_state`` (default ``to_pharmacy``, the robot leaving for the pharmacy). Poses are set
with the Gazebo ``set_pose`` service at ``rate_hz`` (gz-transport Python bindings; falls back to
the ``gz service`` CLI, which is much slower). Time is simulation time, so the scene stays the
same when the real-time factor drops.

A walker pauses while the robot is closer than ``walk.pause_dist`` in front of it: the walkers are
static models moved by teleport, so walking into the robot would make the physics push the robot.

Evaluation: the distance between each walker centre and ``base_link`` (``map`` TF, i.e. AMCL) is
logged. Every second the node logs ``passerby_dist ...`` with the running minimum, and at shutdown
``passerby_summary ...``. The robot never receives walker poses from here.
"""
import math
import subprocess

try:  # pure helpers below are imported by tests without ROS
    import rclpy
    import yaml
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
except ImportError:  # pragma: no cover
    rclpy = None
    Node = object


def path_length(path):
    return sum(math.dist(a, b) for a, b in zip(path, path[1:]))


def walk_pose(path, speed, t):
    """(x, y, yaw) after walking ``t`` seconds back and forth along polyline ``path``."""
    total = path_length(path)
    if t <= 0 or total <= 0 or speed <= 0:
        (x0, y0), (x1, y1) = path[0], path[1]
        return x0, y0, math.atan2(y1 - y0, x1 - x0)
    s = (speed * t) % (2 * total)
    pts = list(path)
    if s > total:  # coming back
        s -= total
        pts = pts[::-1]
    for a, b in zip(pts, pts[1:]):
        seg = math.dist(a, b)
        if s <= seg or b is pts[-1]:
            f = min(1.0, s / seg) if seg > 0 else 0.0
            yaw = math.atan2(b[1] - a[1], b[0] - a[0])
            return a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), yaw
        s -= seg
    raise AssertionError("unreachable")


def robot_ahead(walker, robot, dist):
    """True if ``robot`` (x, y) is within ``dist`` of ``walker`` (x, y, yaw) and not behind it."""
    dx, dy = robot[0] - walker[0], robot[1] - walker[1]
    if math.hypot(dx, dy) > dist:
        return False
    return dx * math.cos(walker[2]) + dy * math.sin(walker[2]) > -0.1


class Walkers(Node):
    def __init__(self):
        super().__init__("passerby_walker")
        self.declare_parameter("layout_file", "")
        self.declare_parameter("start_on_state", "to_pharmacy")
        self.declare_parameter("rate_hz", 10.0)
        with open(self.get_parameter("layout_file").value, encoding="utf-8") as f:
            layout = yaml.safe_load(f)
        self.world = layout["world_name"]
        self.walkers = {n: s["walk"] for n, s in layout.get("passersby", {}).items() if "walk" in s}
        self.t_walk = {n: 0.0 for n in self.walkers}      # seconds walked (pauses excluded)
        self.paused_s = {n: 0.0 for n in self.walkers}
        self.min_dist = {n: math.inf for n in self.walkers}
        self.start_t = None
        self.stopped = False   # after the delivery reset (next patient's registration needs one person in view)
        self.poses = {n: s["pose"] for n, s in layout.get("passersby", {}).items() if "walk" in s}
        self.last_t = None
        self.last_report = None
        self._gz = self._gz_transport()

        from tf2_ros import Buffer, TransformListener
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        from delivery_interfaces.msg import DeliveryStatus
        self.create_subscription(DeliveryStatus, "/delivery/status", self._on_status, qos)
        self.create_timer(1.0 / self.get_parameter("rate_hz").value, self._tick)
        # Until the mission starts the walkers stand at their layout pose (the world file). Moving them to the
        # path start earlier put passerby_2 in the home camera view and registration saw two people.
        self.get_logger().info(f"passerby_walker: {', '.join(self.walkers) or 'no walkers'} "
                               f"({'gz-transport' if self._gz else 'gz CLI'})")

    def _gz_transport(self):
        try:
            from gz.msgs10.boolean_pb2 import Boolean
            from gz.msgs10.pose_pb2 import Pose
            from gz.transport13 import Node as GzNode
        except ImportError:
            return None
        return GzNode(), Pose, Boolean

    def _on_status(self, msg):
        if msg.state == "idle" and msg.reason == "reset" and not self.stopped:
            # The delivery is over (mission purge_after_return): walkers go back to their standing poses,
            # out of the home camera view, so the next patient's registration sees one person.
            self.stopped = True
            for name, (x, y, yaw) in self.poses.items():
                self._set_pose(name, x, y, yaw)
            self.get_logger().info("passerby_walker: stop on reset, back to standing poses")
            return
        if self.start_t is None and msg.state == self.get_parameter("start_on_state").value:
            self.start_t = self.get_clock().now()
            self.get_logger().info(f"passerby_walker: start on {msg.state}")

    def _robot_xy(self):
        try:
            tr = self.tf.lookup_transform("map", "base_link", Time())
        except Exception:  # noqa: BLE001 - TF not ready yet
            return None
        return tr.transform.translation.x, tr.transform.translation.y

    def _tick(self):
        now = self.get_clock().now()
        dt = 0.0 if self.last_t is None else (now - self.last_t).nanoseconds * 1e-9
        self.last_t = now
        if self.stopped or self.start_t is None or dt <= 0 or dt > 1.0:  # stopped/not started, or clock jumped
            return
        since = (now - self.start_t).nanoseconds * 1e-9
        robot = self._robot_xy()
        for name, w in self.walkers.items():
            if since < w.get("start_delay_s", 0.0):
                continue
            pose = walk_pose(w["path"], w["speed"], self.t_walk[name])
            if robot is not None:
                self.min_dist[name] = min(self.min_dist[name], math.dist(pose[:2], robot))
                if robot_ahead(pose, robot, w.get("pause_dist", 0.8)):
                    self.paused_s[name] += dt
                    continue
            self.t_walk[name] += dt
            self._set_pose(name, *walk_pose(w["path"], w["speed"], self.t_walk[name]))
        if self.last_report is None or (now - self.last_report).nanoseconds > 1e9:
            self.last_report = now
            self.get_logger().info("passerby_dist " + self._summary())

    def _summary(self):
        return " ".join(f"{n}: min={self.min_dist[n]:.2f}m paused={self.paused_s[n]:.1f}s"
                        for n in self.walkers)

    def _set_pose(self, name, x, y, yaw):
        qz, qw = math.sin(yaw / 2), math.cos(yaw / 2)
        service = f"/world/{self.world}/set_pose"
        if self._gz:
            node, Pose, Boolean = self._gz
            req = Pose()
            req.name = name
            req.position.x, req.position.y, req.position.z = x, y, 0.0
            req.orientation.z, req.orientation.w = qz, qw
            ok, rep = node.request(service, req, Pose, Boolean, 500)
            return ok and rep.data
        req = (f'name: "{name}", position: {{x: {x}, y: {y}, z: 0}}, '
               f'orientation: {{x: 0, y: 0, z: {qz}, w: {qw}}}')
        cmd = ["gz", "service", "-s", service, "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
               "--timeout", "500", "--req", req]
        try:
            return subprocess.run(cmd, capture_output=True, text=True, timeout=2).returncode == 0
        except (OSError, subprocess.TimeoutExpired):
            return False


def main():
    rclpy.init()
    node = Walkers()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as exc:  # noqa: BLE001 - e.g. RCLError "context is not valid" on launch shutdown
        if rclpy.ok():
            raise
        print(f"passerby_walker: spin stopped at shutdown ({type(exc).__name__})", flush=True)
    finally:
        print("[passerby_walker]: passerby_summary " + node._summary(), flush=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
