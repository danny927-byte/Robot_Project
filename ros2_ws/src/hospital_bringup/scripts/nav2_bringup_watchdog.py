#!/usr/bin/env python3
"""Restart a Nav2 lifecycle group whose bringup was aborted.

nav2_lifecycle_manager gives up for good when one change_state call fails
("Failed to bring up all requested nodes. Aborting bringup."). On this server
that happened about once in eight launches: map_server could not send its
change_state response (rmw "failed to send response ... (timeout)"), AMCL never
became active, the ``map`` frame never appeared and Nav2 stayed down
(docs/08 2026-11-22).

Every ``check_period_s`` this node asks each managed node for its lifecycle state.
If any node of a group has not been ``active`` for ``stuck_after_s`` (counted
from when it was first seen not active), it calls the group's lifecycle manager
``manage_nodes`` with RESET and then STARTUP, at most ``max_restarts`` times per
group. Timers use the steady clock so the checks run before /clock exists.
Groups are restarted one at a time, localization before navigation.
"""
import time

import rclpy
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.srv import ManageLifecycleNodes
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

GROUPS = {
    "lifecycle_manager_localization": ["map_server", "amcl"],
    "lifecycle_manager_navigation": ["controller_server", "planner_server", "behavior_server", "bt_navigator"],
}


class BringupWatchdog(Node):
    def __init__(self):
        super().__init__("nav2_bringup_watchdog")
        p = self.declare_parameter
        p("check_period_s", 5.0)
        p("stuck_after_s", 45.0)   # normal bringup takes ~10 s here; leave plenty of margin
        p("max_restarts", 3)
        self.state_cli = {n: self.create_client(GetState, f"/{n}/get_state")
                          for nodes in GROUPS.values() for n in nodes}
        self.manage_cli = {m: self.create_client(ManageLifecycleNodes, f"/{m}/manage_nodes") for m in GROUPS}
        self.not_active_since = {}   # node -> monotonic time first seen not active
        self.states = {}
        self.restarts = {m: 0 for m in GROUPS}
        self.busy = False
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(self.get_parameter("check_period_s").value, self._check, clock=steady)

    def _check(self):
        now = time.monotonic()
        for node, cli in self.state_cli.items():
            if not cli.service_is_ready():
                self._mark(node, "unavailable", now)
                continue
            cli.call_async(GetState.Request()).add_done_callback(
                lambda f, node=node: self._mark(node, self._label(f), time.monotonic()))
        if self.busy:
            return
        stuck_after = self.get_parameter("stuck_after_s").value
        for manager, nodes in GROUPS.items():   # localization first: navigation needs the map frame
            stuck = [n for n in nodes if n in self.not_active_since and now - self.not_active_since[n] >= stuck_after]
            if not stuck:
                continue
            if self.restarts[manager] >= self.get_parameter("max_restarts").value:
                continue
            if not self.manage_cli[manager].service_is_ready():
                continue
            self.restarts[manager] += 1
            self.get_logger().warn(
                f"{manager}: {', '.join(f'{n}={self.states.get(n)}' for n in stuck)} not active for "
                f">= {stuck_after:.0f} s -> RESET + STARTUP (restart {self.restarts[manager]})")
            self._restart(manager, nodes)
            return

    @staticmethod
    def _label(future):
        res = future.result()
        if res is None:
            return "no_response"
        return "active" if res.current_state.id == State.PRIMARY_STATE_ACTIVE else res.current_state.label

    def _mark(self, node, label, now):
        self.states[node] = label
        if label == "active":
            self.not_active_since.pop(node, None)
        else:
            self.not_active_since.setdefault(node, now)

    def _restart(self, manager, nodes):
        self.busy = True
        cli = self.manage_cli[manager]

        def after_startup(f):
            res = f.result()
            self.get_logger().info(f"{manager}: STARTUP {'ok' if res is not None and res.success else 'failed'}")
            for n in nodes:   # give the group a fresh stuck window
                self.not_active_since.pop(n, None)
            self.busy = False

        def after_reset(f):
            res = f.result()
            self.get_logger().info(f"{manager}: RESET {'ok' if res is not None and res.success else 'failed'}")
            req = ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.STARTUP)
            cli.call_async(req).add_done_callback(after_startup)

        cli.call_async(ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.RESET)).add_done_callback(
            after_reset)


def main():
    rclpy.init()
    node = BringupWatchdog()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
