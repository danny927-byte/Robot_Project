"""Small hospital world + robot + bridges + static sensor TFs (+ scenario driver).

    ros2 launch hospital_sim hospital.launch.py
    ros2 launch hospital_sim hospital.launch.py headless:=false   # GUI on a desktop session
    ros2 launch hospital_sim hospital.launch.py layout:=hospital_lobby_layout.yaml
    ros2 launch hospital_sim hospital.launch.py robot:=delivery_bot   # previous default robot

``layout`` is a file name in share/hospital_sim/config/ (default hospital_layout.yaml);
the world, robot spawn pose and scenario all come from it.

``robot`` is a key of config/robots.yaml (default turtlebot4_mast, or turtlebot4 / delivery_bot). It picks the
model, the bridge file and the static sensor TFs. ROS topic names do not change with the robot.

Gazebo runs with LIBGL_ALWAYS_SOFTWARE=1 (server GPU G210/nouveau, AGENTS.md).
The world sets render_engine=ogre for sensors, but the GUI picks its own engine and
defaults to ogre2, which segfaults here (Mesa libgallium). headless:=false therefore
passes --render-engine-gui ogre (docs/08).
The static TFs come from config/robots.yaml and must match models/<model>/model.sdf
(test/test_robots.py checks this).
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


def robot_profile(name):
    """Entry ``name`` of share/hospital_sim/config/robots.yaml (fails loudly if unknown)."""
    path = os.path.join(get_package_share_directory("hospital_sim"), "config", "robots.yaml")
    with open(path, encoding="utf-8") as f:
        robots = yaml.safe_load(f)
    if name not in robots:
        raise RuntimeError(f"unknown robot '{name}' (robots.yaml: {', '.join(robots)})")
    return robots[name]


def load_layout(path):
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="true", description="true: gz sim -s (no GUI)"),
        DeclareLaunchArgument("scenario", default_value="true", description="move patient_a to the waiting room"),
        DeclareLaunchArgument("decor", default_value="false",
                              description="world with the layout's decor people (<world>_decor.sdf)"),
        DeclareLaunchArgument("walkers", default_value="false",
                              description="move passers-by that have a walk block in the layout"),
        DeclareLaunchArgument("walkers_start", default_value="to_pharmacy",
                              description="mission state that starts the walkers (to_waiting_room: same encounter every run)"),
        DeclareLaunchArgument("layout", default_value="hospital_layout.yaml",
                              description="layout file in share/hospital_sim/config/"),
        DeclareLaunchArgument("robot", default_value="turtlebot4_mast", choices=["turtlebot4_mast", "turtlebot4", "delivery_bot"],
                              description="robot profile in share/hospital_sim/config/robots.yaml"),
        OpaqueFunction(function=_launch_setup),
    ])


GUI_FOLLOW = r"""
for _ in $(seq 1 60); do
  if gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 2000 \
       --req "data: \"$1\"" 2>/dev/null | grep -q true; then
    gz service -s /gui/follow/offset --reqtype gz.msgs.Vector3d --reptype gz.msgs.Boolean --timeout 2000 \
       --req "x: -3.0, y: 0.0, z: 2.5" > /dev/null 2>&1
    echo "gui_follow: following $1"; exit 0
  fi
  sleep 2
done
echo "gui_follow: /gui/follow not available"
"""


def _launch_setup(context):
    share = get_package_share_directory("hospital_sim")
    layout_file = layout_path(LaunchConfiguration("layout").perform(context))
    layout = load_layout(layout_file)
    robot = robot_profile(LaunchConfiguration("robot").perform(context))
    lidar, cam = robot["lidar"], robot["camera"]
    assets = os.path.join(share, "models", "public_assets")
    if not os.path.isfile(os.path.join(assets, "READY.json")):
        raise RuntimeError("Public models missing. Run python3 ros2_ws/src/hospital_sim/scripts/prepare_assets.py, then rebuild hospital_sim")
    decor = LaunchConfiguration("decor").perform(context).lower() in ("true", "1")
    world = os.path.join(share, "worlds", f"{layout['world_name']}{'_decor' if decor else ''}.sdf")
    if not os.path.isfile(world):
        raise RuntimeError(f"{world} missing (decor:=true needs a layout with a decor block)")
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
             arguments=["-world", layout["world_name"], "-name", robot["model"],
                        "-file", os.path.join(share, "models", robot["model"], "model.sdf"),
                        "-x", str(sx), "-y", str(sy), "-z", "0.01", "-Y", str(syaw)]),
        # GUI only: the Gazebo view follows the robot (CameraTracking /gui/follow), behind and above it.
        ExecuteProcess(cmd=["bash", "-c", GUI_FOLLOW, "_", robot["model"]], output="screen",
                       condition=UnlessCondition(headless)),
        Node(package="ros_gz_bridge", executable="parameter_bridge", name="hospital_bridge", output="screen",
             parameters=[{"config_file": os.path.join(share, "config", robot["bridge"]), **sim_time}]),

        static_tf("tf_lidar", lidar["xyz"], lidar["rpy"], "base_link", lidar["frame"]),
        static_tf("tf_camera", cam["xyz"], cam["rpy"], "base_link", cam["frame"]),
        static_tf("tf_camera_optical", (0, 0, 0), (-1.5707963, 0, -1.5707963), cam["frame"], cam["optical_frame"]),

        Node(package="hospital_sim", executable="scenario_node.py", name="scenario", output="screen",
             parameters=[{"layout_file": layout_file, **sim_time}], condition=IfCondition(LaunchConfiguration("scenario"))),
        Node(package="hospital_sim", executable="passerby_walker.py", name="passerby_walker", output="screen",
             parameters=[{"layout_file": layout_file, "start_on_state": LaunchConfiguration("walkers_start"), **sim_time}],
             condition=IfCondition(LaunchConfiguration("walkers"))),
    ]
