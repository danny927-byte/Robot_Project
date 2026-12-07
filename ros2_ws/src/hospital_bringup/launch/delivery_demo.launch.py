"""Full delivery demo: world + robot + Nav2 + QR/pharmacy/perception/approach/mission nodes.

    ros2 launch hospital_bringup delivery_demo.launch.py model_path:=$PWD/weights/yolo26n.onnx
    ros2 service call /delivery/start std_srvs/srv/Trigger
    ros2 topic echo /delivery/status

Select controller:=rpp|dwb|mppi (default rpp). Explicit nav2_params:= takes precedence.

Select search_strategy:=fixed|coverage_cost (default fixed).

Failure-path demo: prep_time_s:= (virtual pharmacy, default 20) and prep_timeout_s:=
(mission wait at the counter, default 120). E.g. prep_time_s:=600 prep_timeout_s:=30
ends the mission as failed (preparation_timeout) and returns home.

nav2_settle_s:= (default 3.0) is the mission's wait after it saw Nav2 come up late; 0 turns the
wait off (failure-injection tests, scripts/sim/demo_harness.py late_nav2_nosettle).

Select the robot with robot:=turtlebot4_mast|turtlebot4|delivery_bot (default turtlebot4_mast, share/hospital_sim/
config/robots.yaml): model, bridge, sensor TFs, Nav2 footprint overrides and the approach
footprint follow it. Topic names stay the same, so the other nodes do not change.

Select the world with layout:=<file in share/hospital_sim/config/> (default hospital_layout.yaml).
World, map, start pose and mission locations follow it.

appearance_config:= (default share/patient_perception/config/appearance_features.yaml) selects the
appearance feature/decision YAML, e.g. an older decision rule for comparison runs (scripts/sim/reid_rules/).

rviz:=true opens RViz with share/hospital_bringup/rviz/demo.rviz in four groups: SLAM (map, lidar, AMCL pose and
particles), Navigation (global path, costmaps, local plan, MPPI trajectories), Perception (YOLO boxes image,
robot camera, decimated RGB-D cloud from depth_cloud_node), Decision (re-ID markers per candidate and the
QR / re-ID decision panel from demo_markers_node). Same ROS domain, software GL (server GPU).

Runtime data (DB, reference images) go to ``data_dir`` (default ./data, Git-ignored
subfolders runtime/ and reference/). Run from the repository root.
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _approach_planner(context):
    """approach_planner with the selected robot's footprint_radius (robots.yaml)."""
    sim = get_package_share_directory("hospital_sim")
    name = LaunchConfiguration("robot").perform(context)
    with open(os.path.join(sim, "config", "robots.yaml"), encoding="utf-8") as f:
        robots = yaml.safe_load(f)
    if name not in robots:
        raise RuntimeError(f"unknown robot '{name}' (robots.yaml: {', '.join(robots)})")
    return [Node(package="target_navigation", executable="approach_planner_node", name="approach_planner",
                 output="screen", parameters=[{"use_sim_time": True,
                                               "footprint_radius": float(robots[name]["footprint_radius"])}])]


def generate_launch_description():
    sim = get_package_share_directory("hospital_sim")
    bringup = get_package_share_directory("hospital_bringup")
    layout_name = LaunchConfiguration("layout")
    layout = PathJoinSubstitution([sim, "config", layout_name])
    data_dir = LaunchConfiguration("data_dir")
    sim_time = {"use_sim_time": True}

    return LaunchDescription([
        DeclareLaunchArgument("layout", default_value="hospital_layout.yaml"),
        DeclareLaunchArgument("robot", default_value="turtlebot4_mast", choices=["turtlebot4_mast", "turtlebot4", "delivery_bot"]),
        DeclareLaunchArgument("data_dir", default_value=os.path.join(os.getcwd(), "data")),
        DeclareLaunchArgument("model_path", default_value=os.path.join(os.getcwd(), "weights", "yolo26n.onnx")),
        DeclareLaunchArgument("headless", default_value="true"),
        DeclareLaunchArgument("appearance_config", default_value=os.path.join(
            get_package_share_directory("patient_perception"), "config", "appearance_features.yaml")),
        DeclareLaunchArgument("search_strategy", default_value="fixed", choices=["fixed", "coverage_cost"]),
        DeclareLaunchArgument("walkers", default_value="false", description="moving passers-by (layout walk blocks)"),
        DeclareLaunchArgument("walkers_start", default_value="to_pharmacy",
                              description="mission state that starts the walkers; to_waiting_room fixes the corridor encounter"),
        DeclareLaunchArgument("decor", default_value="false", description="static decor people (layout decor block)"),
        DeclareLaunchArgument("llm", default_value="false",
                              description="medication guidance by LLM API (needs a Gemini key); false = template"),
        DeclareLaunchArgument("llm_model", default_value="gemini-3-flash-preview"),
        DeclareLaunchArgument("screen", default_value="false", description="robot screen at http://localhost:8090"),
        DeclareLaunchArgument("rviz", default_value="false", description="RViz with rviz/demo.rviz"),
        DeclareLaunchArgument("controller", default_value="rpp", choices=["rpp", "dwb", "mppi"]),
        DeclareLaunchArgument("handover_wait_s", default_value="10.0",
                              description="seconds the robot stays in handover (screen shows the guidance)"),
        DeclareLaunchArgument("prep_time_s", default_value="20.0"),
        DeclareLaunchArgument("purge_after_return", default_value="false",
                              description="after return home delete the finished delivery's appearance data"),
        DeclareLaunchArgument("register_delay_s", default_value="0.0",
                              description="wait after the prescription QR before registration (patient steps back)"),
        DeclareLaunchArgument("prep_timeout_s", default_value="120.0"),
        DeclareLaunchArgument("nav2_settle_s", default_value="3.0"),
        DeclareLaunchArgument("nav2_extra", default_value="",
                              description="extra Nav2 params file in hospital_bringup/config/ (nav2_wide_inflation.yaml)"),
        DeclareLaunchArgument("nav2_params", default_value=[
            os.path.join(bringup, "config", "nav2_"), LaunchConfiguration("controller"), ".yaml"]),

        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(sim, "launch", "hospital.launch.py")),
                                 launch_arguments={"headless": LaunchConfiguration("headless"),
                                                   "layout": layout_name,
                                                   "robot": LaunchConfiguration("robot"),
                                                   "walkers": LaunchConfiguration("walkers"),
                                                   "walkers_start": LaunchConfiguration("walkers_start"),
                                                   "decor": LaunchConfiguration("decor")}.items()),
        # Give Gazebo time to start and the robot to spawn before localisation starts.
        TimerAction(period=8.0, actions=[
            IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(bringup, "launch", "nav2.launch.py")),
                                     launch_arguments={"controller": LaunchConfiguration("controller"),
                                                       "params": LaunchConfiguration("nav2_params"),
                                                       "layout": layout_name,
                                                       "robot": LaunchConfiguration("robot"),
                                                       "nav2_extra": LaunchConfiguration("nav2_extra")}.items()),
        ]),

        Node(package="delivery_mission", executable="qr_scanner_node", name="qr_scanner", output="screen",
             parameters=[sim_time]),
        Node(package="delivery_mission", executable="pharmacy_node", name="virtual_pharmacy", output="screen",
             parameters=[sim_time, {"prep_time_s": ParameterValue(LaunchConfiguration("prep_time_s"),
                                                                   value_type=float)}]),
        Node(package="patient_perception", executable="appearance_node", name="appearance", output="screen",
             parameters=[sim_time, {"model_path": LaunchConfiguration("model_path"),
                                    "feature_config": LaunchConfiguration("appearance_config"),
                                    "reference_dir": PathJoinSubstitution([data_dir, "reference"])}]),
        OpaqueFunction(function=_approach_planner),
        Node(package="delivery_mission", executable="guidance_node", name="guidance", output="screen",
             parameters=[sim_time, {"records_dir": os.path.join(os.getcwd(), "data", "examples", "records"),
                                    "db_path": PathJoinSubstitution([data_dir, "runtime", "deliveries.db"]),
                                    "out_dir": PathJoinSubstitution([data_dir, "runtime", "guidance"]),
                                    "llm": ParameterValue(LaunchConfiguration("llm"), value_type=bool),
                                    "model": LaunchConfiguration("llm_model")}]),
        Node(package="delivery_mission", executable="robot_screen_node", name="robot_screen", output="screen",
             parameters=[sim_time, {"db_path": PathJoinSubstitution([data_dir, "runtime", "deliveries.db"]),
                                    "records_dir": os.path.join(os.getcwd(), "data", "examples", "records")}],
             condition=IfCondition(LaunchConfiguration("screen"))),
        Node(package="delivery_mission", executable="mission_node", name="delivery_mission", output="screen",
             parameters=[sim_time, {"layout_file": layout,
                                    "search_strategy": LaunchConfiguration("search_strategy"),
                                    "nav2_settle_s": ParameterValue(LaunchConfiguration("nav2_settle_s"),
                                                                    value_type=float),
                                    "prep_timeout_s": ParameterValue(LaunchConfiguration("prep_timeout_s"),
                                                                     value_type=float),
                                    "handover_wait_s": ParameterValue(LaunchConfiguration("handover_wait_s"),
                                                                      value_type=float),
                                    "register_delay_s": ParameterValue(LaunchConfiguration("register_delay_s"),
                                                                       value_type=float),
                                    "purge_after_return": ParameterValue(LaunchConfiguration("purge_after_return"),
                                                                         value_type=bool),
                                    "db_path": PathJoinSubstitution([data_dir, "runtime", "deliveries.db"])}]),
        Node(package="delivery_mission", executable="demo_markers_node", name="demo_markers", output="log",
             parameters=[sim_time], condition=IfCondition(LaunchConfiguration("rviz"))),
        Node(package="patient_perception", executable="depth_cloud_node", name="depth_cloud", output="log",
             parameters=[sim_time], condition=IfCondition(LaunchConfiguration("rviz"))),
        Node(package="rviz2", executable="rviz2", name="rviz2", output="log",
             arguments=["-d", os.path.join(get_package_share_directory("hospital_bringup"), "rviz", "demo.rviz")],
             parameters=[sim_time], additional_env={"LIBGL_ALWAYS_SOFTWARE": "1"},
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
