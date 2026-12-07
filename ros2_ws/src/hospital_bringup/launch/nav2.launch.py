"""Nav2 subset for the hospital: map_server + AMCL + planner/controller/behaviors/bt_navigator.

    ros2 launch hospital_bringup nav2.launch.py
    ros2 launch hospital_bringup nav2.launch.py params:=/path/to/nav2_dwb.yaml

Select controller:=rpp|dwb|mppi (default rpp). Explicit params:= takes precedence.

layout:=<file in share/hospital_sim/config/> (default hospital_layout.yaml) picks the map
(maps/<world_name>.yaml) and overrides the AMCL initial pose with its robot_spawn.
An explicit map:= takes precedence over the layout's map.

robot:=turtlebot4_mast|turtlebot4|delivery_bot (default turtlebot4_mast) adds that robot's nav2_overrides file from
share/hospital_sim/config/robots.yaml (e.g. config/nav2_turtlebot4.yaml) after params:=,
so footprint and laser ranges follow the robot while the controller block stays shared.
nav2_extra:=<file in hospital_bringup/config/> is loaded after that (e.g. nav2_wide_inflation.yaml).

A watchdog (scripts/nav2_bringup_watchdog.py) finishes a lifecycle bringup that got stuck
(aborted or hung manager) by driving the nodes directly (watchdog:=false to disable).

Only the nodes needed for NavigateToPose are started (no docking/collision
monitor/velocity smoother), so the controller publishes /cmd_vel directly.
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup = get_package_share_directory("hospital_bringup")
    return LaunchDescription([
        DeclareLaunchArgument("controller", default_value="rpp", choices=["rpp", "dwb", "mppi"]),
        DeclareLaunchArgument("params", default_value=[
            os.path.join(bringup, "config", "nav2_"), LaunchConfiguration("controller"), ".yaml"]),
        DeclareLaunchArgument("layout", default_value="hospital_layout.yaml",
                              description="layout file in share/hospital_sim/config/"),
        DeclareLaunchArgument("robot", default_value="turtlebot4_mast", choices=["turtlebot4_mast", "turtlebot4", "delivery_bot"],
                              description="robot profile in share/hospital_sim/config/robots.yaml"),
        DeclareLaunchArgument("map", default_value="", description="map yaml; empty = the layout's map"),
        DeclareLaunchArgument("watchdog", default_value="true"),
        DeclareLaunchArgument("nav2_extra", default_value="",
                              description="extra params file in hospital_bringup/config/, loaded last "
                                          "(e.g. nav2_wide_inflation.yaml)"),
        OpaqueFunction(function=_launch_setup),
    ])


def _launch_setup(context):
    sim = get_package_share_directory("hospital_sim")
    layout_file = os.path.join(sim, "config", LaunchConfiguration("layout").perform(context))
    if not os.path.isfile(layout_file):
        raise RuntimeError(f"layout not found: {layout_file}")
    with open(layout_file, encoding="utf-8") as f:
        layout = yaml.safe_load(f)
    map_yaml = LaunchConfiguration("map").perform(context) or os.path.join(
        sim, "maps", f"{layout['world_name']}.yaml")
    sx, sy, syaw = layout["robot_spawn"]
    robot_name = LaunchConfiguration("robot").perform(context)
    with open(os.path.join(sim, "config", "robots.yaml"), encoding="utf-8") as f:
        robots = yaml.safe_load(f)
    if robot_name not in robots:
        raise RuntimeError(f"unknown robot '{robot_name}' (robots.yaml: {', '.join(robots)})")
    overrides = robots[robot_name].get("nav2_overrides") or ""
    params = [LaunchConfiguration("params")]
    if overrides:
        params.append(os.path.join(get_package_share_directory("hospital_bringup"), "config", overrides))
    extra = LaunchConfiguration("nav2_extra").perform(context)
    if extra:
        extra_path = os.path.join(get_package_share_directory("hospital_bringup"), "config", extra)
        if not os.path.isfile(extra_path):
            raise RuntimeError(f"nav2_extra not found: {extra_path}")
        params.append(extra_path)
    common = params + [{"use_sim_time": True}]
    initial_pose = {"initial_pose.x": float(sx), "initial_pose.y": float(sy), "initial_pose.z": 0.0,
                    "initial_pose.yaw": float(syaw)}

    nav_nodes = ["controller_server", "planner_server", "behavior_server", "bt_navigator"]
    return [
        Node(package="nav2_map_server", executable="map_server", name="map_server", output="screen",
             parameters=common + [{"yaml_filename": map_yaml}]),
        Node(package="nav2_amcl", executable="amcl", name="amcl", output="screen",
             parameters=common + [initial_pose]),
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
    ]
