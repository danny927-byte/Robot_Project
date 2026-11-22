"""Nav2 subset for the hospital: map_server + AMCL + planner/controller/behaviors/bt_navigator.

    ros2 launch hospital_bringup nav2.launch.py
    ros2 launch hospital_bringup nav2.launch.py params:=/path/to/nav2_dwb.yaml

Select controller:=rpp|dwb|mppi (default rpp). Explicit params:= takes precedence.

A watchdog (scripts/nav2_bringup_watchdog.py) finishes a lifecycle bringup that got stuck
(aborted or hung manager) by driving the nodes directly (watchdog:=false to disable).

Only the nodes needed for NavigateToPose are started (no docking/collision
monitor/velocity smoother), so the controller publishes /cmd_vel directly.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup = get_package_share_directory("hospital_bringup")
    sim = get_package_share_directory("hospital_sim")
    params = LaunchConfiguration("params")
    map_yaml = LaunchConfiguration("map")
    common = [params, {"use_sim_time": True}]

    nav_nodes = ["controller_server", "planner_server", "behavior_server", "bt_navigator"]
    return LaunchDescription([
        DeclareLaunchArgument("controller", default_value="rpp", choices=["rpp", "dwb", "mppi"]),
        DeclareLaunchArgument("params", default_value=[
            os.path.join(bringup, "config", "nav2_"), LaunchConfiguration("controller"), ".yaml"]),
        DeclareLaunchArgument("map", default_value=os.path.join(sim, "maps", "hospital_small.yaml")),
        DeclareLaunchArgument("watchdog", default_value="true"),

        Node(package="nav2_map_server", executable="map_server", name="map_server", output="screen",
             parameters=common + [{"yaml_filename": map_yaml}]),
        Node(package="nav2_amcl", executable="amcl", name="amcl", output="screen", parameters=common),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_localization",
             output="screen", parameters=[{"use_sim_time": True, "autostart": True,
                                           "node_names": ["map_server", "amcl"]}]),

        Node(package="nav2_controller", executable="controller_server", output="screen", parameters=common),
        Node(package="nav2_planner", executable="planner_server", name="planner_server", output="screen",
             parameters=common),
        Node(package="nav2_behaviors", executable="behavior_server", name="behavior_server", output="screen",
             parameters=common),
        Node(package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator", output="screen",
             parameters=common),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_navigation",
             output="screen", parameters=[{"use_sim_time": True, "autostart": True, "node_names": nav_nodes}]),
        Node(package="hospital_bringup", executable="nav2_bringup_watchdog.py", name="nav2_bringup_watchdog",
             output="screen", condition=IfCondition(LaunchConfiguration("watchdog"))),
    ])
