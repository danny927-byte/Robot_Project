"""Stand-off goal service on the global costmap (thin adapter around core.approach).

Service    /target/plan_approach (delivery_interfaces/PlanApproach)
Subscribes /global_costmap/costmap (nav_msgs/OccupancyGrid)
TF         map -> base_link for the robot position

Refuses (success=false) for invalid/stale observations, frame mismatch, missing
costmap or robot pose, or when no free stand-off exists. Never drives at the person.
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from delivery_interfaces.srv import PlanApproach
from target_navigation.core.approach import ApproachSettings, Grid, choose_goal
from target_navigation.core.depth import is_fresh


class ApproachPlanner(Node):
    def __init__(self):
        super().__init__("approach_planner")
        p = self.declare_parameter
        p("costmap_topic", "/global_costmap/costmap")
        p("robot_frame", "base_link")
        p("standoff", 1.0)
        p("footprint_radius", 0.25)
        p("occupied_threshold", 70)       # costmap 0..100; inflation decays below lethal (100)
        p("person_clearance", 0.5)        # person radius + inscribed inflation, skipped in line-of-sight
        p("max_observation_age_s", 2.0)
        self.grid = None
        self.grid_frame = ""
        self.create_subscription(OccupancyGrid, self.get_parameter("costmap_topic").value, self._on_grid, 1)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_service(PlanApproach, "/target/plan_approach", self._plan)

    def _on_grid(self, msg):
        info = msg.info
        self.grid = Grid.from_msg_fields(info.resolution, info.origin.position.x, info.origin.position.y,
                                         info.width, info.height, msg.data)
        self.grid_frame = msg.header.frame_id

    def _plan(self, req, res):
        obs = req.observation
        res.success = False
        if not obs.valid:
            res.reason = f"invalid_observation:{obs.reason}"
            return res
        now = self.get_clock().now()
        if not is_fresh(Time.from_msg(obs.header.stamp).nanoseconds, now.nanoseconds,
                        self.get_parameter("max_observation_age_s").value):
            res.reason = "stale_observation"
            return res
        if self.grid is None:
            res.reason = "no_costmap"
            return res
        if obs.header.frame_id != self.grid_frame:
            res.reason = f"frame_mismatch:{obs.header.frame_id}!={self.grid_frame}"
            return res
        try:
            tf = self.tf_buffer.lookup_transform(self.grid_frame, self.get_parameter("robot_frame").value, Time())
        except TransformException as exc:
            res.reason = f"no_robot_pose:{exc}"
            return res
        robot = (tf.transform.translation.x, tf.transform.translation.y)
        settings = ApproachSettings(
            standoff=float(req.standoff) if req.standoff > 0 else self.get_parameter("standoff").value,
            footprint_radius=self.get_parameter("footprint_radius").value,
            occupied_threshold=self.get_parameter("occupied_threshold").value,
            person_clearance=self.get_parameter("person_clearance").value,
        )
        # The person is an obstacle in the costmap; the line-of-sight check skips
        # person_clearance around the person centre.
        goal = choose_goal((obs.position.x, obs.position.y), robot, self.grid, settings)
        if goal is None:
            res.reason = "no_free_standoff"
            return res
        res.goal = PoseStamped()
        res.goal.header.frame_id = self.grid_frame
        res.goal.header.stamp = now.to_msg()
        res.goal.pose.position.x, res.goal.pose.position.y = goal.x, goal.y
        res.goal.pose.orientation.z, res.goal.pose.orientation.w = math.sin(goal.yaw / 2), math.cos(goal.yaw / 2)
        res.success, res.reason = True, "ok"
        self.get_logger().info(f"approach goal ({goal.x:.2f}, {goal.y:.2f}, {goal.yaw:.2f}) for person "
                               f"({obs.position.x:.2f}, {obs.position.y:.2f})")
        return res


def main():
    rclpy.init()
    node = ApproachPlanner()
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
