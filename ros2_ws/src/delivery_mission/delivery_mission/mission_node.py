"""Delivery mission orchestrator: runs core.mission.DeliveryMission over ROS 2.

Services  /delivery/start, /delivery/cancel (std_srvs/Trigger)
Publishes /delivery/status (delivery_interfaces/DeliveryStatus, transient local)
Uses      Nav2 navigate_to_pose action, /delivery/scan_qr, /pharmacy/*,
          /perception/register_appearance, /perception/find_target, /target/plan_approach

Every command from the state machine is executed here and its result is fed
back as an event. Only this node sends navigation goals, and at most one goal
is active (a new goal cancels the previous one), so Nav2 and the approach
never command the base at the same time.
"""
import math
import os
import shutil
import time

import rclpy
from rclpy.executors import ExternalShutdownException
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger

from delivery_interfaces.msg import DeliveryStatus
from delivery_interfaces.srv import (
    CancelPreparation, FindTarget, GetPreparationStatus, PlanApproach, RegisterAppearance,
    RequestPreparation, ScanQr, VerifyBag,
)
from delivery_mission.core import mission as M
from delivery_mission.core.search import MAX_RANGE, SearchPlanner, layout_geometry
from delivery_mission.core.payloads import PayloadError, parse_prescription
from delivery_mission.core.store import DeliveryStore, DuplicatePrescription


def _yaw_to_quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class MissionNode(Node):
    def __init__(self):
        super().__init__("delivery_mission")
        p = self.declare_parameter
        p("layout_file", "")
        p("db_path", "data/runtime/deliveries.db")
        p("map_frame", "map")
        p("observation_points", ["obs_1", "obs_2", "obs_3"])
        p("search_strategy", "fixed")
        p("search_max_range", MAX_RANGE)
        p("search_rounds", 2)
        p("observations_per_point", 2)
        p("prep_timeout_s", 120.0)
        p("verify_standoff", 2.5)      # re-verify the target from here (whole person in view)
        p("handover_standoff", 1.0)    # then close in to here for the virtual handover
        p("purge_after_return", False)  # after return home: delete the finished delivery's appearance data
        p("register_delay_s", 0.0)    # wait after the QR read before registration (patient steps back)
        p("handover_wait_s", 10.0)   # time the "약 전달" screen + guidance stays up before done
        p("service_timeout_s", 10.0)
        p("nav2_ready_timeout_s", 120.0)  # wait this long for bt_navigator to be active per goal
        p("nav2_settle_s", 3.0)        # after bt_navigator turns active while we wait, before the goal
        p("nav2_state_service", "/bt_navigator/get_state")
        p("cancel_wait_s", 5.0)        # max wait for a cancelled Nav2 goal to end before the next

        layout_file = self.get_parameter("layout_file").value
        if not layout_file:
            raise RuntimeError("parameter layout_file is required (hospital_sim/config/hospital_layout.yaml)")
        with open(layout_file, encoding="utf-8") as f:
            layout = yaml.safe_load(f)
        self.locations = layout["locations"]
        self.search_geometry = layout_geometry(layout)
        self.map_frame = self.get_parameter("map_frame").value
        self.store = DeliveryStore(self.get_parameter("db_path").value)
        self.mission_config = M.MissionConfig(
            observation_points=tuple(self.get_parameter("observation_points").value),
            search_strategy=self.get_parameter("search_strategy").value,
            search_rounds=self.get_parameter("search_rounds").value,
            observations_per_point=self.get_parameter("observations_per_point").value,
            prep_timeout_s=self.get_parameter("prep_timeout_s").value,
            register_delay_s=float(self.get_parameter("register_delay_s").value),
            verify_standoff=self.get_parameter("verify_standoff").value,
            handover_standoff=self.get_parameter("handover_standoff").value,
        )
        missing = [n for n in list(self.mission_config.observation_points) + ["home", "pharmacy", "waiting_room"]
                   if n not in self.locations]
        if missing:
            raise RuntimeError(f"locations missing in layout: {missing}")
        self.mission = self._new_mission()
        self._amcl_xy = None
        self._last_goal_xy = tuple(self.locations["home"][:2])
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._on_amcl,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.prescription_payload = ""
        self.appearance_path = ""
        self.goal_handle = None
        self._goal_result = None    # result future of the goal in goal_handle
        self._stopping = None       # result future of a goal we asked Nav2 to cancel
        self._latest_nav_tag = None  # newest Navigate command (also return_home in terminal states)
        self._return_tag = None      # tag of the return_home goal (terminal states)

        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.nav2_state = self.create_client(GetState, self.get_parameter("nav2_state_service").value)
        self._nav2_ready = False
        self.cli = {
            "scan": self.create_client(ScanQr, "/delivery/scan_qr"),
            "register": self.create_client(RegisterAppearance, "/perception/register_appearance"),
            "prepare": self.create_client(RequestPreparation, "/pharmacy/request_preparation"),
            "status": self.create_client(GetPreparationStatus, "/pharmacy/get_status"),
            "verify": self.create_client(VerifyBag, "/pharmacy/verify_bag"),
            "cancel_prep": self.create_client(CancelPreparation, "/pharmacy/cancel"),
            "find": self.create_client(FindTarget, "/perception/find_target"),
            "approach": self.create_client(PlanApproach, "/target/plan_approach"),
        }
        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.status_pub = self.create_publisher(DeliveryStatus, "/delivery/status", latched)
        self.create_service(Trigger, "/delivery/start", self._srv_start)
        self.create_service(Trigger, "/delivery/cancel", self._srv_cancel)
        self.get_logger().info("ready: call /delivery/start")

    # ---- service entry points ------------------------------------------------
    def _new_mission(self):
        config = self.mission_config
        points, seats, walls = self.search_geometry
        max_range = self.get_parameter("search_max_range").value
        if not math.isfinite(max_range) or max_range <= 0:
            raise ValueError("search_max_range must be positive and finite")
        planner = SearchPlanner(config.observation_points, config.search_strategy, points=points,
                                seats=seats, walls=walls, max_range=max_range,
                                search_rounds=config.search_rounds)
        return M.DeliveryMission(config, planner=planner, position=self._search_position)

    def _on_amcl(self, message):
        if message.header.frame_id == self.map_frame:
            position = message.pose.pose.position
            self._amcl_xy = (position.x, position.y)

    def _search_position(self):
        return self._amcl_xy or self._last_goal_xy

    def _srv_start(self, _req, res):
        if self.mission.state not in (M.IDLE,) + M.TERMINAL:
            res.success, res.message = False, f"busy ({self.mission.state})"
            return res
        if self.mission.state in M.TERMINAL:
            self.mission = self._new_mission()
        self._run(self.mission.start())
        res.success, res.message = True, "started"
        return res

    def _srv_cancel(self, _req, res):
        cmds = self.mission.cancel("operator")
        self._run(cmds)
        res.success, res.message = bool(cmds), self.mission.state
        return res

    # ---- command execution ---------------------------------------------------
    def _run(self, cmds):
        for cmd in cmds:
            handler = getattr(self, "_do_" + type(cmd).__name__)
            handler(cmd)

    def _later(self, delay_s, fn):
        if delay_s <= 0:
            fn()
            return
        timer = None

        def fire():
            timer.cancel()
            self.destroy_timer(timer)
            fn()
        timer = self.create_timer(delay_s, fire)

    def _wall_later(self, delay_s, fn):
        """One-shot timer on the steady clock: runs even before /clock (sim time) is published."""
        timer = None

        def fire():
            timer.cancel()
            self.destroy_timer(timer)
            fn()
        timer = self.create_timer(delay_s, fire, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _call(self, key, request, on_result, on_error):
        client = self.cli[key]
        if not client.wait_for_service(timeout_sec=0.5):
            on_error(f"service_unavailable:{client.srv_name}")
            return
        future = client.call_async(request)

        def done(f):
            try:
                result = f.result()
            except Exception as exc:  # noqa: BLE001 - surface any transport error as an event
                on_error(f"service_error:{exc}")
                return
            on_result(result)
        future.add_done_callback(done)

    def _do_Persist(self, cmd):
        if cmd.delivery_id:
            try:
                self.store.set_state(cmd.delivery_id, cmd.state, cmd.reason)
            except ValueError as exc:
                self.get_logger().warn(str(exc))
        msg = DeliveryStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.delivery_id = cmd.delivery_id or ""
        msg.state, msg.reason = cmd.state, cmd.reason
        self.status_pub.publish(msg)
        self.get_logger().info(f"[{msg.delivery_id or '-'}] {cmd.state} {cmd.reason}")

    def _do_ScanPrescription(self, cmd):
        if cmd.delay_s > 0:  # camera not ready yet: retry on the wall clock (/clock may not run yet)
            self._wall_later(cmd.delay_s, lambda: self._do_ScanPrescription(M.ScanPrescription()))
            return
        req = ScanQr.Request(expected_kind="prescription")

        def ok(res):
            if not res.found:
                self._run(self.mission.on_prescription(None, res.reason))
                return
            try:
                rx = parse_prescription(res.payloads[0])
                delivery = self.store.create(rx)
            except PayloadError as exc:
                self._run(self.mission.on_prescription(None, exc.reason))
                return
            except DuplicatePrescription as exc:
                self._run(self.mission.on_prescription(None, f"duplicate:{exc.delivery_id}"))
                return
            self.prescription_payload = res.payloads[0]
            self._run(self.mission.on_prescription(delivery.delivery_id))
        self._call("scan", req, ok, lambda e: self._run(self.mission.on_prescription(None, e)))

    def _do_RegisterAppearance(self, cmd):
        if cmd.delay_s > 0:
            self._wall_later(cmd.delay_s, lambda: self._do_RegisterAppearance(M.RegisterAppearance(cmd.delivery_id)))
            return

        def ok(res):
            if res.success:
                self.appearance_path = res.appearance_path
                self.store.set_appearance(cmd.delivery_id, res.appearance_path, res.feature_version)
            self._run(self.mission.on_appearance(res.success, res.reason))
        self._call("register", RegisterAppearance.Request(delivery_id=cmd.delivery_id), ok,
                   lambda e: self._run(self.mission.on_appearance(False, e)))

    def _do_RequestPreparation(self, cmd):
        req = RequestPreparation.Request(delivery_id=cmd.delivery_id, prescription_payload=self.prescription_payload)
        self._call("prepare", req, lambda r: self._run(self.mission.on_preparation_accepted(r.accepted, r.reason)),
                   lambda e: self._run(self.mission.on_preparation_accepted(False, e)))

    def _do_CheckPreparation(self, cmd):
        def check():
            now = self.get_clock().now().nanoseconds / 1e9
            self._call("status", GetPreparationStatus.Request(delivery_id=cmd.delivery_id),
                       lambda r: self._run(self.mission.on_preparation_status(r.status, now)),
                       lambda e: self._run(self.mission.on_preparation_status("unavailable", now)))
        self._later(cmd.delay_s, check)

    def _do_CancelPreparation(self, cmd):
        self._call("cancel_prep", CancelPreparation.Request(delivery_id=cmd.delivery_id), lambda r: None,
                   lambda e: self.get_logger().warn(e))

    def _do_ScanBag(self, cmd):
        if cmd.delay_s > 0:
            self._wall_later(cmd.delay_s, lambda: self._do_ScanBag(M.ScanBag(cmd.delivery_id)))
            return

        def scanned(res):
            if not res.found:
                self._run(self.mission.on_bag(False, f"unreadable:{res.reason}"))
                return
            req = VerifyBag.Request(delivery_id=cmd.delivery_id, scanned_payload=res.payloads[0])
            self._call("verify", req, lambda r: self._run(self.mission.on_bag(r.ok, r.reason)),
                       lambda e: self._run(self.mission.on_bag(False, e)))
        self._call("scan", ScanQr.Request(expected_kind="bag"), scanned,
                   lambda e: self._run(self.mission.on_bag(False, e)))

    def _do_FindTarget(self, cmd):
        def find():
            req = FindTarget.Request(delivery_id=cmd.delivery_id, appearance_path=self.appearance_path)

            def ok(res):
                obs = res.observation if res.observation.valid else None
                reason = res.reason
                if res.decision == M.MATCH and obs is None:  # keep why depth/TF gave no position
                    reason = f"no_position:{res.observation.reason or 'unknown'}"
                self._run(self.mission.on_find_result(res.decision, obs, reason))
            self._call("find", req, ok, lambda e: self._run(self.mission.on_find_result(M.HOLD, None, e)))
        self._later(cmd.delay_s, find)

    def _do_PlanApproach(self, cmd):
        def ok(res):
            self._run(self.mission.on_approach_plan(res.goal if res.success else None, res.reason))
        req = PlanApproach.Request(observation=cmd.observation, standoff=float(cmd.standoff))
        self._call("approach", req, ok,
                   lambda e: self._run(self.mission.on_approach_plan(None, e)))

    def _do_Handover(self, cmd):
        # Virtual handover: the target was re-verified from verify_standoff and the robot is now
        # stopped at handover_standoff.
        def done():
            self.get_logger().info(f"[{cmd.delivery_id}] virtual handover complete")
            self._run(self.mission.on_handover(True, "virtual_handover"))
        self._later(self.get_parameter("handover_wait_s").value, done)

    def _do_CancelNavigation(self, _cmd):
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self._stopping = self._goal_result
            self.goal_handle = self._goal_result = None

    def _do_Navigate(self, cmd):
        self._do_CancelNavigation(None)
        if cmd.pose is not None:
            pose = cmd.pose
        else:
            x, y, yaw = self.locations[cmd.place]
            pose = PoseStamped()
            pose.header.frame_id = self.map_frame
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            q = _yaw_to_quat(float(yaw))
            pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = q
        self._last_goal_xy = (pose.pose.position.x, pose.pose.position.y)
        if cmd.purpose == "observe":
            search = self.mission.search
            self.get_logger().info(
                f"search strategy={search.strategy} round={search.round + 1} "
                f"index={search.index} point={cmd.place} sim_s={self.get_clock().now().nanoseconds / 1e9:.3f}")
        tag = cmd.tag
        self._latest_nav_tag = tag
        if cmd.purpose == "return_home":
            self._return_tag = tag
        self.get_logger().info(f"nav#{tag} {cmd.purpose} -> {cmd.place or 'pose'} "
                               f"({pose.pose.position.x:.2f}, {pose.pose.position.y:.2f})"
                               + (f" after {cmd.delay_s:.1f} s" if cmd.delay_s > 0 else ""))

        def send():
            if self._latest_nav_tag != tag:
                return  # superseded (cancel, new goal) while waiting
            if self._nav2_ready and self.nav.server_is_ready():
                self._dispatch_goal(tag, pose)
            else:
                self._wait_nav2_ready(tag, pose)
        # Retry delay on the wall clock: it only has to let controller_server finish the aborted goal.
        if cmd.delay_s > 0:
            self._wall_later(cmd.delay_s, send)
        else:
            send()

    def _wait_nav2_ready(self, tag, pose):
        """Poll until bt_navigator is active, then send; fail the goal only after the timeout.

        The action server exists before bt_navigator is activated and rejects goals until then,
        so a /delivery/start right after launch failed at once (nav2_unavailable / rejected,
        docs/08 2026-11-22).

        If bt_navigator was seen inactive and then turns active, wait nav2_settle_s before the
        goal: a freshly activated bt_navigator has an empty TF buffer and aborted the goal with
        "Initial robot pose is not available" (docs/08 2026-11-23, late Nav2 after a lost
        change_state response).
        """
        self._nav2_ready = False
        saw_inactive = []
        deadline = time.monotonic() + self.get_parameter("nav2_ready_timeout_s").value
        self.get_logger().info(f"nav#{tag} waiting for Nav2 ({self.nav2_state.srv_name} = active)")

        def retry(why):
            saw_inactive.append(why)
            if time.monotonic() >= deadline:
                self.get_logger().error(f"nav#{tag} Nav2 not ready: {why}")
                self._run(self.mission.on_nav_result(tag, False, f"nav2_not_ready:{why}"))
            else:
                self._wall_later(1.0, poll)

        def checked(f):
            if self._latest_nav_tag != tag:
                return
            result = f.result()
            label = result.current_state.label if result is not None else "no_response"
            if label == "active" and self.nav.server_is_ready():
                self._nav2_ready = True
                settle = self.get_parameter("nav2_settle_s").value if saw_inactive else 0.0
                self.get_logger().info(f"nav#{tag} Nav2 ready" + (f", settling {settle:.1f} s" if settle > 0 else ""))
                if settle > 0:
                    self._wall_later(settle, lambda: self._dispatch_goal(tag, pose))
                else:
                    self._dispatch_goal(tag, pose)
            else:
                retry(f"bt_navigator={label}")

        def poll():
            if self._latest_nav_tag != tag:
                return  # superseded by a newer goal while waiting
            if not self.nav.server_is_ready():
                retry("no_action_server")
            elif not self.nav2_state.service_is_ready():
                retry("no_state_service")
            else:
                self.nav2_state.call_async(GetState.Request()).add_done_callback(checked)

        poll()

    def _dispatch_goal(self, tag, pose):
        # bt_navigator answers a cancel request at once but finishes the cancel later; a goal that
        # arrives in between is terminated together with the old one (no return home after
        # /delivery/cancel, docs/08 2026-11-22). So send only after the old goal has ended, with a
        # timeout in case its result never comes.
        stopping = self._stopping
        if stopping is not None and not stopping.done():
            sent = []

            def send_once(_f=None):
                if not sent:
                    sent.append(True)
                    self._send_goal(tag, pose)
            stopping.add_done_callback(send_once)
            self._later(self.get_parameter("cancel_wait_s").value, send_once)
        else:
            self._send_goal(tag, pose)

    def _after_return(self):
        """Back home after a finished delivery: delete its appearance reference (privacy) and show the reset."""
        did = self.mission.delivery_id
        if not did or not self.get_parameter("purge_after_return").value:
            return
        removed = ""
        try:
            path = self.store.get(did).appearance_path
            if path and os.path.isdir(os.path.dirname(path)):
                shutil.rmtree(os.path.dirname(path))
                removed = os.path.dirname(path)
            self.store.purge_appearance(did)
        except (OSError, ValueError, KeyError) as exc:
            self.get_logger().warn(f"reset {did}: {exc}")
            return
        self.get_logger().info(f"reset {did}: appearance data deleted ({removed or 'no files'}), ready for next")
        msg = DeliveryStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.delivery_id, msg.state, msg.reason = did, M.IDLE, "reset"
        self.status_pub.publish(msg)

    def _send_goal(self, tag, pose):
        # Not mission.active_nav_tag: it is None in failed/cancelled, where return_home is sent.
        if self._latest_nav_tag != tag:
            return  # superseded while waiting for the previous cancel
        pose.header.stamp = self.get_clock().now().to_msg()
        goal = NavigateToPose.Goal(pose=pose)
        send = self.nav.send_goal_async(goal)

        def accepted(f):
            handle = f.result()
            if not handle.accepted:
                self._run(self.mission.on_nav_result(tag, False, "rejected"))
                return
            result = handle.get_result_async()
            if self.mission.active_nav_tag == tag or self._latest_nav_tag == tag:
                self.goal_handle, self._goal_result = handle, result
            def on_result(rf):
                ok = rf.result().status == GoalStatus.STATUS_SUCCEEDED
                self._run(self.mission.on_nav_result(tag, ok, f"status={rf.result().status}"))
                if tag == self._return_tag and self.mission.state in M.TERMINAL:
                    self._after_return()
            result.add_done_callback(on_result)
        send.add_done_callback(accepted)


def main():
    rclpy.init()
    node = MissionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:  # noqa: BLE001 - RCLError "context is not valid" when launch shuts down first
        if rclpy.ok():
            raise
    finally:
        node.store.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
