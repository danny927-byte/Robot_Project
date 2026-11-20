"""카메라 RGB·depth 영상을 한 장씩 받아 PNG로 저장하고 해상도·인코딩·depth 통계를 출력한다 (시뮬레이션 점검용).

    source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
    python3 scripts/sim/grab_frame.py <출력 폴더>

저장: <출력 폴더>/rgb.png, depth.png(0~10 m 를 0~255 로). 출력 폴더는 Git 밖(예: data/runtime/)에 둔다.
"""
import os
import sys

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

out = sys.argv[1]
os.makedirs(out, exist_ok=True)
got = {}


def cb(name):
    def f(msg):
        if name in got:
            return
        got[name] = msg
    return f


rclpy.init()
node = rclpy.create_node('grab_frame')
node.create_subscription(Image, '/camera/image', cb('rgb'), qos_profile_sensor_data)
node.create_subscription(Image, '/camera/depth_image', cb('depth'), qos_profile_sensor_data)
while rclpy.ok() and len(got) < 2:
    rclpy.spin_once(node, timeout_sec=0.5)
rgb, dep = got['rgb'], got['depth']
img = np.frombuffer(rgb.data, np.uint8).reshape(rgb.height, rgb.width, -1)
if rgb.encoding == 'rgb8':
    img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
cv2.imwrite(f'{out}/rgb.png', img)
d = np.frombuffer(dep.data, np.float32).reshape(dep.height, dep.width)
fin = d[np.isfinite(d)]
vis = np.nan_to_num(np.clip(d, 0, 10) / 10 * 255, posinf=255).astype(np.uint8)
cv2.imwrite(f'{out}/depth.png', vis)
print(f'rgb {rgb.width}x{rgb.height} {rgb.encoding} frame={rgb.header.frame_id} mean={img.mean():.1f}')
print(f'depth {dep.encoding} finite={fin.size}/{d.size} min={fin.min() if fin.size else None} '
      f'center={d[dep.height // 2, dep.width // 2]}')
node.destroy_node()
rclpy.shutdown()
