"""단계 C-1: 고정 RGB-D 카메라 시험 월드를 헤드리스로 실행하고 카메라·clock 토픽을 ROS 2로 넘긴다.

    ros2 launch hospital_sim camera_test.launch.py
    ros2 launch hospital_sim camera_test.launch.py world:=camera_test_low.sdf

- Gazebo는 서버 전용(-s)으로 바로 시작(-r)한다. GUI 없음.
- 서버 GPU(G210/nouveau)에서는 하드웨어 가속을 쓸 수 없으므로 LIBGL_ALWAYS_SOFTWARE=1로 렌더링한다.
- 서버에서는 EGL 렌더링(--headless-rendering, ogre2)이 Mesa 초기화 중 segfault한다(2026-11-18 확인).
  그래서 기본은 headless_rendering:=false이고 월드는 ogre(GLX)를 쓴다. 디스플레이 세션이 필요하다:
  SSH에서는 로그인된 데스크톱의 DISPLAY=:0을 지정한다.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('hospital_sim')

    world = LaunchConfiguration('world')
    world_path = PathJoinSubstitution([share, 'worlds', world])

    gz_common = ['gz', 'sim', '-s', '-r', '-v', '2']

    return LaunchDescription([
        DeclareLaunchArgument(
            'world', default_value='camera_test.sdf',
            description='hospital_sim/worlds 안의 월드 파일 이름'),
        DeclareLaunchArgument(
            'headless_rendering', default_value='false',
            description='true면 --headless-rendering(EGL). 서버(G210/nouveau)에서는 segfault하므로 기본 false'),

        SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1'),

        ExecuteProcess(
            cmd=gz_common + ['--headless-rendering', world_path],
            output='screen',
            condition=IfCondition(LaunchConfiguration('headless_rendering'))),
        ExecuteProcess(
            cmd=gz_common + [world_path],
            output='screen',
            condition=UnlessCondition(LaunchConfiguration('headless_rendering'))),

        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='camera_bridge',
            output='screen',
            parameters=[{
                'config_file': os.path.join(share, 'config', 'camera_test_bridge.yaml'),
                'use_sim_time': True,
            }]),
    ])
