"""/scan 한 장을 받아 주요 각도의 거리를 출력한다 (시뮬레이션 점검용).

    source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
    python3 scripts/sim/scan_peek.py

로봇이 기울어 라이다가 바닥을 맞으면 정면 거리가 높이/tan(pitch) 근처로,
옆으로 갈수록 그 값/cos(각도)로 나온다(docs/08 「서버 Nav2 RPP 주행 시험」).
"""
import math

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

ANGLES_DEG = (-90, -60, -30, 0, 30, 60, 90, 135, 180)


def main():
    rclpy.init()
    node = rclpy.create_node("scan_peek")
    got = []
    node.create_subscription(LaserScan, "/scan", got.append, qos_profile_sensor_data)
    while rclpy.ok() and not got:
        rclpy.spin_once(node, timeout_sec=0.5)
    m = got[0]

    def at(deg):
        i = round((math.radians(deg) - m.angle_min) / m.angle_increment) % len(m.ranges)
        return m.ranges[i]

    print(f"frame={m.header.frame_id} angle=[{m.angle_min:.3f}, {m.angle_max:.3f}] n={len(m.ranges)}")
    print({d: round(at(d), 3) for d in ANGLES_DEG})
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
