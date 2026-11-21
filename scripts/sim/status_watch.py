"""/delivery/status 변화를 시각과 함께 출력하고, 종료 상태(done/failed/cancelled)나 제한 시간에 끝낸다.

    # delivery_demo.launch.py 를 띄운 뒤
    source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
    python3 scripts/sim/status_watch.py [제한 실제 초, 기본 900]
    ros2 service call /delivery/start std_srvs/srv/Trigger   # 다른 터미널

출력 한 줄: 경과 실제 초, 시뮬 초, delivery_id, 상태, 이유.
"""
import sys
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from delivery_interfaces.msg import DeliveryStatus

limit = float(sys.argv[1]) if len(sys.argv) > 1 else 900.0
rclpy.init()
node = rclpy.create_node("status_watch")
t0 = time.time()
done = []


def on_status(m):
    print(f"{time.time() - t0:7.1f}s sim={m.header.stamp.sec:5d} id={m.delivery_id} state={m.state} reason={m.reason}", flush=True)
    if m.state in ("done", "failed", "cancelled"):
        done.append(m.state)


qos = QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
node.create_subscription(DeliveryStatus, "/delivery/status", on_status, qos)
while rclpy.ok() and not done and time.time() - t0 < limit:
    rclpy.spin_once(node, timeout_sec=0.5)
print(f"watch end: {done[0] if done else 'TIMEOUT'} after {time.time() - t0:.0f}s", flush=True)
for _ in range(10):  # 종료 후 마지막 메시지(복귀 등) 조금 더 받기
    rclpy.spin_once(node, timeout_sec=0.5)
