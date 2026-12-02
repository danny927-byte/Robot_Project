#!/usr/bin/env python3
"""depth 영상 1장을 받아 encoding과 중심 영역 깊이 값을 출력한다.

    ros2 run hospital_sim check_depth.py --ros-args -p expected:=1.75

camera_test.sdf 기하에서 영상 중심은 상자 앞면(x=1.75 m)을 본다.
32FC1이면 단위는 m, 16UC1이면 mm로 해석한다.
"""

import sys

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class DepthCheck(Node):

    def __init__(self):
        super().__init__('check_depth')
        self.declare_parameter('topic', '/camera/depth_image')
        self.declare_parameter('expected', 1.75)
        self.declare_parameter('tolerance', 0.02)
        self.result = None
        self.create_subscription(
            Image, self.get_parameter('topic').value, self.on_image, qos_profile_sensor_data)

    def on_image(self, msg):
        if self.result is not None:
            return
        if msg.encoding == '32FC1':
            depth = np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.width)
            unit = 'm'
        elif msg.encoding == '16UC1':
            depth = np.frombuffer(msg.data, dtype=np.uint16).reshape(
                msg.height, msg.width).astype(np.float32) / 1000.0
            unit = 'mm (converted to m)'
        else:
            self.get_logger().error(f'unsupported encoding {msg.encoding}')
            self.result = False
            return

        h, w = depth.shape
        cy, cx = h // 2, w // 2
        center = depth[cy - 2:cy + 3, cx - 2:cx + 3]
        finite = depth[np.isfinite(depth)]
        expected = self.get_parameter('expected').value
        tol = self.get_parameter('tolerance').value
        med = float(np.median(center))
        ok = bool(np.isfinite(med) and abs(med - expected) <= tol)

        print(f'frame_id={msg.header.frame_id} stamp={msg.header.stamp.sec}.'
              f'{msg.header.stamp.nanosec:09d}')
        print(f'size={w}x{h} encoding={msg.encoding} unit={unit} '
              f'is_bigendian={msg.is_bigendian} step={msg.step}')
        print(f'center 5x5 median={med:.4f} m (expected {expected:.3f} ± {tol:.3f}) '
              f'-> {"OK" if ok else "MISMATCH"}')
        print(f'top row (sky) sample={depth[0, cx]!r}, bottom row (floor) '
              f'sample={depth[h - 1, cx]:.4f} m')
        if finite.size:
            print(f'finite pixels={finite.size}/{depth.size} '
                  f'min={finite.min():.4f} max={finite.max():.4f}')
        self.result = ok


def main():
    rclpy.init()
    node = DepthCheck()
    try:
        while rclpy.ok() and node.result is None:
            rclpy.spin_once(node, timeout_sec=0.5)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:  # noqa: BLE001 - RCLError "context is not valid" when launch shuts down first
        if rclpy.ok():
            raise
    finally:
        ok = node.result
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
