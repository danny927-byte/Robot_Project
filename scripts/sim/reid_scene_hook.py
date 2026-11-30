"""Re-identification delivery scenes for demo_harness.py (simulation side only, hospital_small).

Runs inside run_delivery_demo.sh hooks (same ROS_DOMAIN_ID / GZ_PARTITION):

    python3 scripts/sim/reid_scene_hook.py setup <scene>     # PRE_START_HOOK: spawn the extra people
    python3 scripts/sim/reid_scene_hook.py absent &          # POST_START_HOOK (background): after the
                                                            # scenario node seats patient_a, move it away

Like scenario_node, this is the simulated world, not the robot: perception and mission never get
these names or poses. ``SCENES`` is also the ground truth that reid_delivery_eval.py scores against.
"""
from __future__ import annotations

import math
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from capture_reid_frames import set_pose, spawn  # noqa: E402

FACE = -math.pi / 2
# hospital_layout.yaml: patient_b (1.5, 9.0) red, patient_c (3.5, 9.0) yellow, patient_a seated at (5.5, 9.0).
BASE = {"patient_b": ("patient_red", 1.5, 9.0), "patient_c": ("patient_yellow", 3.5, 9.0)}
TARGET_SEAT = ("patient_green", 5.5, 9.0)
AWAY = (8.0, 1.5)                 # closed room behind the reception wall: never seen by the robot

SCENES = {
    # name: (extra people {entity: (model, x, y)}, target in the waiting room?)
    "present": ({}, True),
    "same_top_absent": ({"d_green_white": ("reid_green_white", 2.5, 8.3)}, False),
    "near_green_absent": ({"d_darkgreen": ("reid_darkgreen", 2.5, 8.3)}, False),
    "twin": ({"d_twin": ("patient_green", 2.5, 8.3)}, True),
}


def ground_truth(scene: str) -> dict:
    """entity -> (model, x, y) of everyone in the waiting room for ``scene``; patient_a is the target."""
    extra, present = SCENES[scene]
    people = dict(BASE, **extra)
    if present:
        people["patient_a"] = TARGET_SEAT
    return people


def setup(scene: str) -> None:
    for name, (model, x, y) in SCENES[scene][0].items():
        spawn(name, model, x, y, FACE)
        print(f"spawned {name} ({model}) at ({x}, {y})", flush=True)


def absent(timeout: float = 900.0, delay: float = 5.0) -> None:
    """Wait for state to_pharmacy (when scenario_node seats patient_a), then move patient_a away."""
    cmd = ["ros2", "topic", "echo", "--qos-durability", "transient_local", "--qos-reliability", "reliable",
           "--field", "state", "/delivery/status", "delivery_interfaces/msg/DeliveryStatus"]
    t0 = time.time()
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, text=True)
    try:
        for line in proc.stdout:
            if line.strip() == "to_pharmacy":
                break
            if time.time() - t0 > timeout:
                print("absent: to_pharmacy not seen", flush=True)
                return
    finally:
        proc.kill()
    time.sleep(delay)
    for _ in range(3):
        set_pose("patient_a", *AWAY, 0.0)
        time.sleep(2.0)
    print(f"absent: patient_a moved to {AWAY} at +{time.time() - t0:.0f} s", flush=True)


def main(argv) -> int:
    if len(argv) >= 2 and argv[0] == "setup" and argv[1] in SCENES:
        setup(argv[1])
    elif argv[:1] == ["absent"]:
        absent()
    else:
        print(__doc__, file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
