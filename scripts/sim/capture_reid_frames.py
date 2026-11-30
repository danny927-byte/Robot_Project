"""외형 재식별 오프라인 평가용 Gazebo 프레임 수집 (HSV vs OSNet 비교, docs/08).

hospital_small 월드를 scenario:=false로 띄우고, 장면마다 인물(환자 3명 + 비슷한 옷 방해 인물)을
gz set_pose/create로 배치한 뒤 로봇을 여러 관찰 자세로 옮겨 RGB 한 장씩 저장한다.

    source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
    python3 scripts/sim/capture_reid_frames.py [--out data/runtime/reid/<이름>] [--scenes s0,s1]

출력(Git 제외 data/runtime/):
  <out>/frames/<scene>/<frame>.png       RGB
  <out>/frames.jsonl                    프레임마다 장면·로봇 자세·사람 배치(정답 라벨)·카메라 내부값

정답 라벨(누가 대상인지, 사람 월드 좌표)은 채점에만 쓴다. 인식 코드(patient_perception)에 넘기지 않는다.
방해 인물 자산(reid_*)은 prepare_assets.py가 만든다: --offline으로 다시 만들고 hospital_sim을 빌드한다.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
WORLD = "hospital_small"
ROBOT = "delivery_bot"
CAM = {"xyz": (0.10, 0.0, 1.00), "hfov": 1.047, "width": 640, "height": 480}   # robots.yaml delivery_bot
TARGET = "patient_a"                                      # registered at reception, re-found in the waiting room
REGISTER = {"robot": (0.5, 1.5, 0.0), "target": (3.5, 1.7, math.pi)}   # robot_spawn and patient_a pose (layout)

# Waiting-room spots (people face the robot side, -y). Chairs are at x 1.5/3.5/5.5, y 9.58.
SPOTS = [(1.5, 9.0), (3.5, 9.0), (5.5, 9.0), (2.5, 8.3), (4.5, 8.3)]
FACE = -math.pi / 2
# Robot viewpoints in the waiting room (x, y, yaw): obs_1..3 of the layout + nearer/oblique views.
# (3.5, 5.4) sees every spot; (3.5, 7.2) is close enough that people are cut at the image edge.
VIEWS = [(2.5, 6.0, 1.5708), (4.5, 6.0, 1.5708), (3.5, 5.8, 1.5708), (3.5, 5.4, 1.5708),
         (3.5, 6.6, 1.5708), (2.0, 6.5, 1.25), (5.0, 6.5, 1.89), (3.5, 7.2, 1.5708)]
PARK_Y = 1.0                                              # behind the reception wall (x > 4): never in view
PARK_X0 = 5.0

# scene -> list of (entity, model, spot index). Entities that do not exist in the world are spawned.
# Each scene is captured with the target present (permutations of spots) and absent.
SCENES = {
    "s0_baseline": [("patient_b", "patient_red", None), ("patient_c", "patient_yellow", None)],
    "s1_same_top": [("d_green_black", "reid_green_black", None), ("d_green_white", "reid_green_white", None),
                    ("patient_c", "patient_yellow", None)],
    "s2_reverse": [("d_black_green", "reid_black_green", None), ("patient_b", "patient_red", None)],
    "s3_near_green": [("d_darkgreen", "reid_darkgreen", None), ("d_teal", "reid_teal", None)],
    "s4_twin": [("d_twin", "patient_green", None), ("patient_b", "patient_red", None)],
    "s5_mix": [("d_green_black", "reid_green_black", None), ("d_darkgreen", "reid_darkgreen", None),
               ("d_teal", "reid_teal", None), ("d_black_green", "reid_black_green", None)],
}
# Held-out scenes (2026-12-01): new look-alikes, other spots and views. Settings picked on SCENES are checked here.
HOLDOUT_SCENES = {
    "h1_lightgreen": [("d_lightgreen", "reid_lightgreen", None), ("patient_b", "patient_red", None)],
    "h2_olive_mix": [("d_olive", "reid_olive", None), ("d_green_navy", "reid_green_navy", None),
                     ("patient_c", "patient_yellow", None)],
    "h3_dark_top": [("d_darkgreen_green", "reid_darkgreen_green", None), ("d_lightgreen", "reid_lightgreen", None)],
    "h4_all": [("d_lightgreen", "reid_lightgreen", None), ("d_olive", "reid_olive", None),
               ("d_green_navy", "reid_green_navy", None), ("d_darkgreen_green", "reid_darkgreen_green", None)],
}
HOLDOUT_SPOTS = [(1.0, 8.8), (2.2, 9.1), (3.4, 8.5), (4.6, 9.1), (5.8, 8.7)]
HOLDOUT_VIEWS = [(2.0, 5.8, 1.5708), (5.0, 5.8, 1.5708), (3.4, 5.6, 1.5708), (3.0, 6.8, 1.40),
                 (4.2, 6.8, 1.75), (1.5, 6.2, 1.10), (5.6, 6.2, 2.05), (3.4, 7.4, 1.5708)]

# Spot assignments per scene variant: index 0 is the target's spot (None = target absent).
VARIANTS = [
    ("t2", [2, 0, 1, 3, 4]),
    ("t0", [0, 2, 1, 4, 3]),
    ("t3", [3, 1, 2, 0, 4]),
    ("absent", [None, 0, 1, 2, 3, 4]),
]


def gz(service, reqtype, req, reptype="gz.msgs.Boolean", timeout=3000):
    cmd = ["gz", "service", "-s", f"/world/{WORLD}/{service}", "--reqtype", reqtype, "--reptype", reptype,
           "--timeout", str(timeout), "--req", req]
    out = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout / 1000 + 5)
    return out.returncode == 0 and "true" in out.stdout


def pose_req(x, y, yaw, z=0.0):
    return (f"position: {{x: {x}, y: {y}, z: {z}}}, "
            f"orientation: {{x: 0, y: 0, z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}")


def set_pose(name, x, y, yaw):
    for _ in range(3):
        if gz("set_pose", "gz.msgs.Pose", f'name: "{name}", ' + pose_req(x, y, yaw)):
            return True
        time.sleep(0.5)
    raise RuntimeError(f"set_pose {name} failed")


def spawn(name, model, x, y, yaw):
    req = f'sdf_filename: "model://{model}", name: "{name}", allow_renaming: false, pose: {{{pose_req(x, y, yaw)}}}'
    if not gz("create", "gz.msgs.EntityFactory", req):
        raise RuntimeError(f"create {name} ({model}) failed")


class Camera:
    def __init__(self):
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, Image
        self.rclpy = rclpy
        rclpy.init()
        self.node = rclpy.create_node("capture_reid_frames")
        self.img, self.info = None, None
        self.node.create_subscription(Image, "/camera/image", self._img, qos_profile_sensor_data)
        self.node.create_subscription(CameraInfo, "/camera/camera_info", self._info, qos_profile_sensor_data)

    def _img(self, msg):
        self.img = msg

    def _info(self, msg):
        self.info = msg

    def wait_ready(self, timeout=180.0):
        t0 = time.time()
        while time.time() - t0 < timeout and (self.img is None or self.info is None):
            self.rclpy.spin_once(self.node, timeout_sec=0.5)
        if self.img is None or self.info is None:
            raise RuntimeError("no /camera/image or /camera/camera_info")

    def grab(self, settle=1.5):
        """Frame received after ``settle`` wall seconds (poses set before the call must be rendered)."""
        t_end = time.time() + settle
        while time.time() < t_end:
            self.rclpy.spin_once(self.node, timeout_sec=0.1)
        self.img = None
        while self.img is None:
            self.rclpy.spin_once(self.node, timeout_sec=0.5)
        m = self.img
        a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
        return (cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if m.encoding == "rgb8" else a.copy()), m.header.stamp

    def close(self):
        self.node.destroy_node()
        self.rclpy.try_shutdown()


def expected_u(robot, person, fx, cx):
    """Image column and range of a person's centre seen from the robot camera (None if behind / out of view)."""
    rx, ry, ryaw = robot
    camx = rx + CAM["xyz"][0] * math.cos(ryaw)
    camy = ry + CAM["xyz"][0] * math.sin(ryaw)
    dx, dy = person[0] - camx, person[1] - camy
    fwd = dx * math.cos(ryaw) + dy * math.sin(ryaw)
    left = -dx * math.sin(ryaw) + dy * math.cos(ryaw)
    if fwd <= 0.3:
        return None, None
    u = cx - fx * left / fwd
    return (u if -50 <= u <= CAM["width"] + 50 else None), math.hypot(dx, dy)


def launch_sim(out: Path):
    env = dict(os.environ, LIBGL_ALWAYS_SOFTWARE="1", DISPLAY=os.environ.get("DISPLAY", ":0"))
    env["ROS_DOMAIN_ID"] = str(os.getpid() % 100 + 101)
    env["GZ_PARTITION"] = f"reid_capture_{os.getpid()}"
    os.environ.update({k: env[k] for k in ("ROS_DOMAIN_ID", "GZ_PARTITION", "LIBGL_ALWAYS_SOFTWARE")})
    log = open(out / "launch.log", "w")
    proc = subprocess.Popen(["ros2", "launch", "hospital_sim", "hospital.launch.py", "scenario:=false"],
                            stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True)
    return proc


def stop_sim(proc):
    for sig, wait in ((signal.SIGINT, 15), (signal.SIGTERM, 5), (signal.SIGKILL, 1)):
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            return
        try:
            proc.wait(wait)
            return
        except subprocess.TimeoutExpired:
            pass


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, default=ROOT / "data/runtime/reid" / time.strftime("%Y%m%d-%H%M%S"))
    ap.add_argument("--scenes", default="", help="comma list (default: all of the chosen set)")
    ap.add_argument("--holdout", action="store_true", help="capture HOLDOUT_SCENES with their spots and views")
    ap.add_argument("--settle", type=float, default=1.5)
    args = ap.parse_args()
    global SCENES, SPOTS, VIEWS
    if args.holdout:
        SCENES, SPOTS, VIEWS = HOLDOUT_SCENES, HOLDOUT_SPOTS, HOLDOUT_VIEWS
    scenes = [s for s in args.scenes.split(",") if s] or list(SCENES)
    out = args.out
    (out / "frames").mkdir(parents=True, exist_ok=True)
    proc = launch_sim(out)
    print(f"out={out} ROS_DOMAIN_ID={os.environ['ROS_DOMAIN_ID']} GZ_PARTITION={os.environ['GZ_PARTITION']}", flush=True)
    cam = None
    try:
        time.sleep(15)
        cam = Camera()
        cam.wait_ready()
        info = cam.info
        fx, cx = float(info.k[0]), float(info.k[2])
        spawned = set()
        parked = {}                                      # entity -> parking x

        def park(name):
            if name not in parked:
                parked[name] = PARK_X0 + 0.8 * len(parked)
            set_pose(name, parked[name], PARK_Y, 0.0)

        everyone = {"patient_a": "patient_green", "patient_b": "patient_red", "patient_c": "patient_yellow"}
        for s in scenes:
            for name, model, _ in SCENES[s]:
                everyone.setdefault(name, model)
        for name, model in everyone.items():
            if not name.startswith("patient_"):
                spawn(name, model, PARK_X0, PARK_Y, 0.0)
                spawned.add(name)
            park(name)

        records = open(out / "frames.jsonl", "a")

        def record(scene, frame, robot, people):
            img, stamp = cam.grab(args.settle)
            path = out / "frames" / scene / f"{frame}.png"
            path.parent.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(path), img)
            gt = []
            for name, (model, x, y) in people.items():
                u, rng = expected_u(robot, (x, y), fx, cx)
                gt.append({"entity": name, "model": model, "xy": [x, y], "is_target": name == TARGET,
                           "u": u, "range": rng})
            rec = {"scene": scene, "frame": frame, "image": str(path.relative_to(out)), "robot": list(robot),
                   "stamp": [stamp.sec, stamp.nanosec], "fx": fx, "cx": cx, "people": gt,
                   "role": "register" if scene == "register" else "search"}
            records.write(json.dumps(rec) + "\n")
            records.flush()
            print(f"{scene}/{frame}: {len(gt)} people", flush=True)

        # Registration: only the target at reception, robot at its spawn pose.
        set_pose(TARGET, *REGISTER["target"])
        set_pose(ROBOT, *REGISTER["robot"])
        record("register", "r0", REGISTER["robot"], {TARGET: ("patient_green", *REGISTER["target"][:2])})
        set_pose(ROBOT, 1.0, 1.5, 0.0)
        record("register", "r1", (1.0, 1.5, 0.0), {TARGET: ("patient_green", *REGISTER["target"][:2])})

        for s in scenes:
            members = [(TARGET, "patient_green")] + [(n, m) for n, m, _ in SCENES[s]]
            for vname, spots in VARIANTS:
                people = {}
                for name in everyone:
                    park(name)
                idx = list(spots) if spots[0] is not None else spots[1:]
                ents = members if spots[0] is not None else members[1:]
                for (name, model), k in zip(ents, idx):
                    x, y = SPOTS[k]
                    set_pose(name, x, y, FACE)
                    people[name] = (model, x, y)
                for i, view in enumerate(VIEWS):
                    set_pose(ROBOT, *view)
                    record(s, f"{vname}_v{i}", view, people)
        records.close()
    finally:
        if cam is not None:
            cam.close()
        stop_sim(proc)
        subprocess.run(["ros2", "daemon", "stop"], capture_output=True, timeout=20)
    return 0


if __name__ == "__main__":
    sys.exit(main())
