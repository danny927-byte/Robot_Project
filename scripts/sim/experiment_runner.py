"""Record repeated NavigateToPose trials. See README.md for launch order."""
import argparse
from datetime import datetime
import math
from pathlib import Path
import signal
from time import monotonic

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions

from nav_experiment_lib import DEFAULT_GOALS, LAYOUT, METRICS, Result, load_goals, summarize, write_result


class Experiment:
    def __init__(self, node):
        self.node = node
        self.client = ActionClient(node, NavigateToPose, "navigate_to_pose")
        self.pose = self.last = self.active = None
        self.distance = self.vmax = self.wmax = 0.0
        self.stopping = False
        node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.on_pose,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_subscription(Odometry, "/odom", self.on_odom, 20)
        node.create_subscription(Twist, "/cmd_vel", self.on_cmd, 20)

    def on_pose(self, msg):
        self.pose = msg.pose.pose

    def on_odom(self, msg):
        p = msg.pose.pose.position
        if self.last is not None:
            self.distance += math.hypot(p.x - self.last[0], p.y - self.last[1])
        self.last = (p.x, p.y)

    def on_cmd(self, msg):
        self.vmax = max(self.vmax, abs(msg.linear.x))
        self.wmax = max(self.wmax, abs(msg.angular.z))

    def spin(self):
        if self.stopping:
            raise KeyboardInterrupt
        rclpy.spin_once(self.node, timeout_sec=0.2)

    def stop(self, *_):
        self.stopping = True

    def cancel(self):
        if self.active is not None and rclpy.ok():
            future = self.active.cancel_goal_async()
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=5)

    def run_goal(self, goal, lap, args):
        name, x, y, yaw = goal
        msg = NavigateToPose.Goal()
        clock = self.node.get_clock()
        msg.pose.header.frame_id = "map"
        msg.pose.header.stamp = clock.now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)
        self.distance = self.vmax = self.wmax = 0.0
        started = datetime.now().astimezone().isoformat()
        start_sim, start_wall = clock.now(), monotonic()
        sent = self.client.send_goal_async(msg)
        # Finish the acceptance handshake so Ctrl-C can cancel by goal handle.
        rclpy.spin_until_future_complete(self.node, sent, timeout_sec=30)
        if not sent.done():
            raise RuntimeError("No goal acknowledgement within 30 wall seconds")
        handle = sent.result()
        status, error = "REJECTED", None
        if handle.accepted:
            self.active = handle
            future = handle.get_result_async()
            start_sim, start_wall = clock.now(), monotonic()
            while not future.done():
                self.spin()
                if not future.done() and (clock.now() - start_sim).nanoseconds / 1e9 >= args.timeout:
                    status = "TIMEOUT"
                    self.cancel()
                    rclpy.spin_until_future_complete(self.node, future, timeout_sec=10)
                    break
            if future.done():
                response = future.result()
                error = response.result.error_code
                if status != "TIMEOUT":
                    status = {4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"}.get(response.status, str(response.status))
                self.active = None
        xy = angle = None
        if self.pose is not None:
            p, q = self.pose.position, self.pose.orientation
            actual = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
            xy = math.hypot(p.x - x, p.y - y)
            angle = abs((actual - yaw + math.pi) % (2 * math.pi) - math.pi)
        return Result(args.controller, lap, name, status, error, (clock.now()-start_sim).nanoseconds/1e9,
                      monotonic()-start_wall, xy, angle, self.distance, self.vmax, self.wmax, started)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--controller", required=True, help="CSV label for the running controller")
    parser.add_argument("--laps", type=int, default=5)
    parser.add_argument("--goals", default=DEFAULT_GOALS)
    parser.add_argument("--timeout", type=float, default=240)
    parser.add_argument("--layout", type=Path, default=LAYOUT)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    if args.laps < 1 or not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("laps and timeout must be positive")
    goals = load_goals(args.layout, args.goals.split(","))
    path = args.out or Path("results/nav") / f"{datetime.now():%Y%m%d-%H%M%S}_{args.controller}.csv"
    path.parent.mkdir(parents=True, exist_ok=True)
    rows = []
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("experiment_runner", parameter_overrides=[
        rclpy.parameter.Parameter("use_sim_time", value=True)])
    trial = Experiment(node)
    previous = signal.signal(signal.SIGINT, trial.stop)
    try:
        deadline = monotonic() + 120
        while not trial.client.server_is_ready():
            trial.spin()
            if monotonic() >= deadline:
                raise RuntimeError("navigate_to_pose server not available")
        deadline = monotonic() + 60
        while trial.pose is None and monotonic() < deadline:
            trial.spin()
        with path.open("x", newline="") as stream:
            for lap in range(1, args.laps + 1):
                for goal in goals:
                    if trial.stopping:
                        raise KeyboardInterrupt
                    row = trial.run_goal(goal, lap, args)
                    write_result(stream, row)
                    rows.append(row)
                    if trial.active is not None:
                        raise RuntimeError("Timed out goal still active after cancellation")
    except (KeyboardInterrupt, ExternalShutdownException):
        print("Experiment interrupted")
    finally:
        try:
            trial.cancel()
        finally:
            signal.signal(signal.SIGINT, previous)
            node.destroy_node()
            rclpy.try_shutdown()
            print("controller goal success", *(f"{m}(mean/median/p95)" for m in METRICS))
            for key, stats in summarize(rows).items():
                print(*key, f"{stats['success_rate']:.1%}", *(
                    "/".join(f"{v:.3f}" for v in stats[m]) if stats[m] else "-" for m in METRICS))


if __name__ == "__main__":
    main()
