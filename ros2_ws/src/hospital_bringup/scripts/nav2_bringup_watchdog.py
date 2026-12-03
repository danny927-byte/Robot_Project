#!/usr/bin/env python3
"""Finish a Nav2 lifecycle bringup that got stuck, by driving the nodes directly.

On this server a lifecycle node sometimes cannot send its change_state response
(rmw "failed to send response to /<node>/change_state (timeout)"). Its
nav2_lifecycle_manager then either gives up for good ("Aborting bringup": AMCL
never active, no ``map`` frame) or waits for that response forever and stops
answering its own services (controller_server stuck inactive, bt_navigator never
active). Both left Nav2 down for the whole run (docs/08 2026-11-22).

Every ``check_period_s`` this node asks each managed node for its lifecycle
state. When a node of a group has not been ``active`` for ``stuck_after_s``, it
walks that group in bringup order and sends each node the transition it still
needs (configure if unconfigured, activate if inactive) through the node's own
``change_state`` service, so a stuck manager is not in the way. Every call has a
timeout; since the response itself may be lost, the next step always re-reads
the state instead of trusting the reply. At most ``max_restarts`` passes per
group; localization goes first because navigation needs the ``map`` frame.
Timers use the steady clock so the checks run before /clock exists.
"""
import time

import rclpy
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

GROUPS = {   # bringup order, as in nav2.launch.py
    "localization": ["map_server", "amcl"],
    "navigation": ["controller_server", "planner_server", "behavior_server", "bt_navigator"],
}
NEXT_TRANSITION = {
    State.PRIMARY_STATE_UNCONFIGURED: Transition.TRANSITION_CONFIGURE,
    State.PRIMARY_STATE_INACTIVE: Transition.TRANSITION_ACTIVATE,
}


class BringupWatchdog(Node):
    def __init__(self):
        super().__init__("nav2_bringup_watchdog")
        p = self.declare_parameter
        p("check_period_s", 5.0)
        p("stuck_after_s", 45.0)    # normal bringup takes ~10 s here; leave plenty of margin
        p("call_timeout_s", 10.0)   # per get_state/change_state call while driving a group
        p("max_restarts", 3)
        nodes = [n for group in GROUPS.values() for n in group]
        self.get_cli = {n: self.create_client(GetState, f"/{n}/get_state") for n in nodes}
        self.change_cli = {n: self.create_client(ChangeState, f"/{n}/change_state") for n in nodes}
        self.not_active_since = {}   # node -> monotonic time first seen not active
        self.states = {}
        self.restarts = {g: 0 for g in GROUPS}
        self.busy = False
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(self.get_parameter("check_period_s").value, self._check, clock=self.steady)

    # ---- monitoring ----------------------------------------------------------
    def _check(self):
        if self.busy:
            return
        now = time.monotonic()
        for node, cli in self.get_cli.items():
            if not cli.service_is_ready():
                self._mark(node, None, now)
                continue
            cli.call_async(GetState.Request()).add_done_callback(
                lambda f, node=node: self._mark(node, self._state_id(f), time.monotonic()))
        stuck_after = self.get_parameter("stuck_after_s").value
        for group, nodes in GROUPS.items():
            stuck = [n for n in nodes if n in self.not_active_since and now - self.not_active_since[n] >= stuck_after]
            if not stuck or self.restarts[group] >= self.get_parameter("max_restarts").value:
                continue
            self.restarts[group] += 1
            self.get_logger().warn(
                f"{group}: {', '.join(f'{n}={self._name(self.states.get(n))}' for n in stuck)} not active for "
                f">= {stuck_after:.0f} s -> driving the nodes directly (pass {self.restarts[group]})")
            self.busy = True
            self._drive(group, list(nodes))
            return

    @staticmethod
    def _state_id(future):
        res = future.result()
        return None if res is None else res.current_state.id

    @staticmethod
    def _name(state_id):
        return {None: "unavailable", State.PRIMARY_STATE_UNCONFIGURED: "unconfigured",
                State.PRIMARY_STATE_INACTIVE: "inactive", State.PRIMARY_STATE_ACTIVE: "active"}.get(
                    state_id, f"state{state_id}")

    def _mark(self, node, state_id, now):
        self.states[node] = state_id
        if state_id == State.PRIMARY_STATE_ACTIVE:
            self.not_active_since.pop(node, None)
        else:
            self.not_active_since.setdefault(node, now)

    # ---- driving one group ---------------------------------------------------
    def _call(self, cli, request, on_done):
        """Call with a steady-clock timeout; on_done(result or None) runs exactly once."""
        if not cli.service_is_ready():
            on_done(None)
            return
        future = cli.call_async(request)
        finished = []
        timer = None

        def finish(result):
            if finished:
                return
            finished.append(True)
            timer.cancel()
            self.destroy_timer(timer)
            on_done(result)

        timer = self.create_timer(self.get_parameter("call_timeout_s").value, lambda: finish(None),
                                  clock=self.steady)
        future.add_done_callback(lambda f: finish(f.result()))

    def _drive(self, group, pending, steps=0):
        if not pending:
            return self._done(group, "all active")
        if steps >= 4 * len(GROUPS[group]):
            return self._done(group, "gave up this pass")
        node = pending[0]

        def got_state(res):
            state_id = None if res is None else res.current_state.id
            self.states[node] = state_id
            if state_id == State.PRIMARY_STATE_ACTIVE:
                self.not_active_since.pop(node, None)
                return self._drive(group, pending[1:], steps + 1)
            transition = NEXT_TRANSITION.get(state_id)
            if transition is None:
                return self._done(group, f"{node} is {self._name(state_id)}; cannot drive it")
            self.get_logger().info(f"{group}: {node} {self._name(state_id)} -> transition {transition}")

            def changed(r):
                if r is None or not r.success:   # the reply may be lost even when it worked: re-read
                    self.get_logger().warn(f"{group}: {node} transition {transition} "
                                           f"{'no reply' if r is None else 'failed'}; re-checking")
                self._drive(group, pending, steps + 1)
            req = ChangeState.Request()
            req.transition.id = transition
            self._call(self.change_cli[node], req, changed)

        self._call(self.get_cli[node], GetState.Request(), got_state)

    def _done(self, group, why):
        self.get_logger().info(f"{group}: {why}")
        for n in GROUPS[group]:   # fresh stuck window before another pass
            self.not_active_since.pop(n, None)
        self.busy = False


def main():
    rclpy.init()
    node = BringupWatchdog()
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
