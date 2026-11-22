"""Small hospital world + delivery_bot + bridges + static sensor TFs (+ scenario driver).

    ros2 launch hospital_sim hospital.launch.py
    ros2 launch hospital_sim hospital.launch.py headless:=false   # GUI on a desktop session
    ros2 launch hospital_sim hospital.launch.py layout:=hospital_lobby_layout.yaml

``layout`` is a file name in share/hospital_sim/config/ (default hospital_layout.yaml);
the world, robot spawn pose and scenario all come from it.

Gazebo runs with LIBGL_ALWAYS_SOFTWARE=1 (server GPU G210/nouveau, AGENTS.md).
The world sets render_engine=ogre for sensors, but the GUI picks its own engine and
defaults to ogre2, which segfaults here (Mesa libgallium). headless:=false therefore
passes --render-engine-gui ogre (docs/08).
The static TFs below must match models/delivery_bot/model.sdf.
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def layout_path(name):
    """Absolute path of a layout file name in share/hospital_sim/config/ (fails loudly if missing)."""
    path = os.path.join(get_package_share_directory("hospital_sim"), "config", name)
    if not os.path.isfile(path):
        raise RuntimeError(f"layout not found: {path}")
    return path


def load_layout(path):
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="true", description="true: gz sim -s (no GUI)"),
        DeclareLaunchArgument("scenario", default_value="true", description="move patient_a to the waiting room"),
        DeclareLaunchArgument("layout", default_value="hospital_layout.yaml",
                              description="layout file in share/hospital_sim/config/"),
        OpaqueFunction(function=_launch_setup),
    ])


def _launch_setup(context):
    share = get_package_share_directory("hospital_sim")
    layout_file = layout_path(LaunchConfiguration("layout").perform(context))
    layout = load_layout(layout_file)
    assets = os.path.join(share, "models", "public_assets")
    if not os.path.isfile(os.path.join(assets, "READY.json")):
        raise RuntimeError("Public models missing. Run python3 ros2_ws/src/hospital_sim/scripts/prepare_assets.py, then rebuild hospital_sim")
    world = os.path.join(share, "worlds", f"{layout['world_name']}.sdf")
    sx, sy, syaw = layout["robot_spawn"]
    headless = LaunchConfiguration("headless")
    sim_time = {"use_sim_time": True}

    def static_tf(name, xyz, rpy, parent, child):
        return Node(package="tf2_ros", executable="static_transform_publisher", name=name, parameters=[sim_time],
                    arguments=["--x", str(xyz[0]), "--y", str(xyz[1]), "--z", str(xyz[2]),
                               "--roll", str(rpy[0]), "--pitch", str(rpy[1]), "--yaw", str(rpy[2]),
                               "--frame-id", parent, "--child-frame-id", child])

    return [
        SetEnvironmentVariable("LIBGL_ALWAYS_SOFTWARE", "1"),
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.path.join(share, "models")),
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", assets),

        ExecuteProcess(cmd=["gz", "sim", "-s", "-r", "-v", "2", world],
                       output="screen", condition=IfCondition(headless)),
        ExecuteProcess(cmd=["gz", "sim", "-r", "-v", "2", "--render-engine-gui", "ogre", world],
                       output="screen", condition=UnlessCondition(headless)),

        Node(package="ros_gz_sim", executable="create", output="screen",
             arguments=["-world", layout["world_name"], "-name", "delivery_bot",
                        "-file", os.path.join(share, "models", "delivery_bot", "model.sdf"),
                        "-x", str(sx), "-y", str(sy), "-z", "0.01", "-Y", str(syaw)]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", name="hospital_bridge", output="screen",
             parameters=[{"config_file": os.path.join(share, "config", "hospital_bridge.yaml"), **sim_time}]),

        static_tf("tf_lidar", (0.0, 0.0, 0.25), (0, 0, 0), "base_link", "lidar_link"),
        static_tf("tf_camera", (0.10, 0.0, 1.00), (0, 0, 0), "base_link", "camera_link"),
        static_tf("tf_camera_optical", (0, 0, 0), (-1.5707963, 0, -1.5707963), "camera_link", "camera_optical_frame"),

        Node(package="hospital_sim", executable="scenario_node.py", name="scenario", output="screen",
             parameters=[{"layout_file": layout_file, **sim_time}], condition=IfCondition(LaunchConfiguration("scenario"))),
    ]
