"""Fault injection for the Nav2 navigation group (server, inside the demo's ROS_DOMAIN_ID).

    python3 scripts/sim/inject_nav2.py reset       # lifecycle manager RESET: navigation nodes -> unconfigured
    python3 scripts/sim/inject_nav2.py direct-up   # configure+activate them directly, in start order

``direct-up`` does what nav2_bringup_watchdog does after a lost change_state response: each node
goes configure -> activate back to back (about 0.2 s for bt_navigator), unlike the lifecycle
manager, which leaves about 2.6 s between configure and activate. Used by the harness scenario
``late_nav2`` (reset before /delivery/start, direct-up after it) to reproduce "Initial robot pose
is not available" right after a late Nav2 start (docs/08 2026-11-23).
"""
import argparse
import os
import sys

import rclpy
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.srv import ManageLifecycleNodes

NAV_NODES = ("controller_server", "planner_server", "behavior_server", "bt_navigator")


def call(node, client, request, timeout_s):
    if not client.wait_for_service(timeout_sec=timeout_s):
        raise RuntimeError(f"{client.srv_name}: service not available")
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_s)
    if not future.done() or future.result() is None:
        raise RuntimeError(f"{client.srv_name}: no response in {timeout_s} s")
    return future.result()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("action", choices=("reset", "direct-up"))
    parser.add_argument("--manager", default="/lifecycle_manager_navigation")
    parser.add_argument("--timeout", type=float, default=30.0)
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("inject_nav2")
    ok = True
    try:
        if args.action == "reset":
            client = node.create_client(ManageLifecycleNodes, f"{args.manager}/manage_nodes")
            res = call(node, client, ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.RESET),
                       args.timeout)
            print(f"reset {args.manager}: success={res.success}", flush=True)
            ok = res.success
        else:
            for name in NAV_NODES:
                client = node.create_client(ChangeState, f"/{name}/change_state")
                for tid in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
                    req = ChangeState.Request()
                    req.transition.id = tid
                    res = call(node, client, req, args.timeout)
                    print(f"{name} transition {tid}: success={res.success}", flush=True)
                    ok = ok and res.success
    except RuntimeError as e:
        print(f"error: {e}", flush=True)
        ok = False
    # rclpy shutdown can hang or print executor tracebacks on exit; the result is already printed.
    sys.stdout.flush()
    os._exit(0 if ok else 1)


if __name__ == "__main__":
    main()
