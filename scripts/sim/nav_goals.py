"""Nav2 주행 시험: NavigateToPose 목표를 차례로 보내고 목표마다 결과를 한 줄로 출력한다.

    # hospital.launch.py 와 nav2.launch.py 를 각각 하나만 띄운 뒤
    source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
    python3 scripts/sim/nav_goals.py [timeout] [--goals waiting_room,pharmacy,home]

출력: 결과(SUCCEEDED/ABORTED/CANCELED), 오류 코드, 시뮬·실제 시간, 도착 직후 AMCL 위치와
목표 대비 위치·방향 오차, odom 이동 거리, /cmd_vel 최대 선·각속도, odom pitch 범위.
목표 좌표는 hospital_sim/config/hospital_layout.yaml 의 locations 에서 읽는다.
odom 은 2D 라 pitch 는 항상 0 으로 나온다. 실제 기울기는 `gz model -m delivery_bot -p` 로 확인한다.
"""
import math
import argparse
import sys
from nav_experiment_lib import DEFAULT_GOALS, LAYOUT, load_goals
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy

parser = argparse.ArgumentParser()
parser.add_argument("timeout", type=float, nargs="?", default=240.0)
parser.add_argument("--goals", default=DEFAULT_GOALS)
args = parser.parse_args()
goals = load_goals(LAYOUT, args.goals.split(","))
TIMEOUT = args.timeout


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def pitch_of(q):
    return math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))


rclpy.init()
n = rclpy.create_node("rpp_goals", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
st = {"amcl": None, "odom": None, "vmax": 0.0, "wmax": 0.0, "pitch": [], "dist": 0.0, "last": None}


def on_amcl(m):
    st["amcl"] = m.pose.pose


def on_odom(m):
    st["odom"] = m
    p = m.pose.pose.position
    if st["last"] is not None:
        st["dist"] += math.hypot(p.x - st["last"][0], p.y - st["last"][1])
    st["last"] = (p.x, p.y)
    st["pitch"].append(pitch_of(m.pose.pose.orientation))


def on_cmd(m):
    st["vmax"] = max(st["vmax"], abs(m.linear.x))
    st["wmax"] = max(st["wmax"], abs(m.angular.z))


n.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", on_amcl,
                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
n.create_subscription(Odometry, "/odom", on_odom, 20)
n.create_subscription(Twist, "/cmd_vel", on_cmd, 20)
ac = ActionClient(n, NavigateToPose, "navigate_to_pose")
if not ac.wait_for_server(timeout_sec=120):
    print("navigate_to_pose server not available"); sys.exit(1)
t0 = time.time()
while st["amcl"] is None and time.time() - t0 < 60:
    rclpy.spin_once(n, timeout_sec=0.5)
print("amcl initial:", None if st["amcl"] is None else (round(st["amcl"].position.x, 2), round(st["amcl"].position.y, 2)))

for name, x, y, yaw in goals:
    g = NavigateToPose.Goal()
    g.pose.header.frame_id = "map"
    g.pose.header.stamp = n.get_clock().now().to_msg()
    g.pose.pose.position.x, g.pose.pose.position.y = x, y
    g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    st.update(vmax=0.0, wmax=0.0, pitch=[], dist=0.0)
    fut = ac.send_goal_async(g)
    rclpy.spin_until_future_complete(n, fut, timeout_sec=30)
    gh = fut.result()
    if gh is None or not gh.accepted:
        print(f"[{name}] goal rejected"); continue
    s0, w0 = n.get_clock().now().nanoseconds / 1e9, time.time()
    rf = gh.get_result_async()
    while not rf.done():
        rclpy.spin_once(n, timeout_sec=0.2)
        if n.get_clock().now().nanoseconds / 1e9 - s0 > TIMEOUT:
            gh.cancel_goal_async(); print(f"[{name}] TIMEOUT {TIMEOUT}s sim, cancelling")
            for _ in range(20):
                rclpy.spin_once(n, timeout_sec=0.2)
            break
    sim_dt = n.get_clock().now().nanoseconds / 1e9 - s0
    res = rf.result() if rf.done() else None
    status = {4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"}.get(res.status if res else -1, str(res.status if res else "none"))
    err = res.result.error_code if res else None
    a = st["amcl"]
    exy = math.hypot(a.position.x - x, a.position.y - y)
    eyaw = abs((yaw_of(a.orientation) - yaw + math.pi) % (2 * math.pi) - math.pi)
    p = st["pitch"]
    pitch = f"({min(p):.3f},{max(p):.3f})" if p else "n/a"
    print(f"[{name}] {status} err={err} sim={sim_dt:.1f}s wall={time.time() - w0:.1f}s "
          f"amcl=({a.position.x:.2f},{a.position.y:.2f}) xy_err={exy:.3f}m yaw_err={eyaw:.3f}rad "
          f"odom_dist={st['dist']:.2f}m vmax={st['vmax']:.3f} wmax={st['wmax']:.3f} pitch[min,max]={pitch}",
          flush=True)
n.destroy_node()
rclpy.shutdown()
