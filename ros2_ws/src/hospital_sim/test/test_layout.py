"""Static checks of the generated hospital layout (no Gazebo, no ROS).

Checks that the committed map/world are in sync with the layout, every named
location is reachable for a robot disc on the static map, observation points
see the seats within the camera FOV, and the QR textures decode.
"""
import math
import os
import sys
import unittest
from collections import deque

import cv2
import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(PKG, "scripts"))
import generate_world as gw  # noqa: E402

ROBOT_RADIUS = 0.22
HFOV = 1.047
CAM_Z = 1.0
VFOV = 2 * math.atan(math.tan(HFOV / 2) * 480 / 640)


def load():
    with open(os.path.join(PKG, "config", "hospital_layout.yaml"), encoding="utf-8") as f:
        return yaml.safe_load(f)


class LayoutTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.layout = load()
        cls.res = cls.layout["map_resolution"]
        cls.pgm = cv2.imread(os.path.join(PKG, "maps", "hospital_small.pgm"), cv2.IMREAD_UNCHANGED)
        with open(os.path.join(PKG, "maps", "hospital_small.yaml"), encoding="utf-8") as f:
            meta = yaml.safe_load(f)
        cls.origin = meta["origin"]
        free = cls.pgm == 254
        r = int(math.ceil(ROBOT_RADIUS / cls.res))
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))
        cls.drivable = cv2.erode(free.astype(np.uint8), k).astype(bool)  # robot centre may be here

    def cell(self, x, y):
        col = int((x - self.origin[0]) / self.res)
        row = self.pgm.shape[0] - 1 - int((y - self.origin[1]) / self.res)
        return row, col

    def test_committed_files_match_layout(self):
        self.assertTrue(np.array_equal(self.pgm, gw.occupancy(self.layout)), "re-run generate_world.py")
        with open(os.path.join(PKG, "worlds", "hospital_small.sdf"), encoding="utf-8") as f:
            self.assertEqual(f.read(), gw.world_sdf(self.layout), "re-run generate_world.py")

    def test_locations_free_and_connected(self):
        locs = self.layout["locations"]
        for name, (x, y, _) in locs.items():
            with self.subTest(location=name):
                self.assertTrue(self.drivable[self.cell(x, y)], f"{name} not drivable")
        start = self.cell(*locs["home"][:2])
        seen = np.zeros_like(self.drivable)
        seen[start] = True
        q = deque([start])
        while q:
            r, c = q.popleft()
            for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                n = (r + dr, c + dc)
                if 0 <= n[0] < seen.shape[0] and 0 <= n[1] < seen.shape[1] and self.drivable[n] and not seen[n]:
                    seen[n] = True
                    q.append(n)
        for name, (x, y, _) in locs.items():
            with self.subTest(reachable=name):
                self.assertTrue(seen[self.cell(x, y)], f"{name} unreachable from home")

    def _in_view(self, cam, target_xy, top_z=1.7):
        cx, cy, yaw = cam
        dx, dy = target_xy[0] - cx, target_xy[1] - cy
        d = math.hypot(dx, dy)
        bearing = math.atan2(dy, dx) - yaw
        bearing = (bearing + math.pi) % (2 * math.pi) - math.pi
        half_w = math.atan2(0.21, d)  # mannequin half width
        horiz = abs(bearing) + half_w <= HFOV / 2
        vert = math.atan2(CAM_Z, d) <= VFOV / 2 and math.atan2(top_z - CAM_Z, d) <= VFOV / 2
        return horiz and vert

    def test_registration_view(self):
        home = self.layout["locations"]["home"]
        a = self.layout["people"]["patient_a"]["pose"]
        self.assertTrue(self._in_view(home, a[:2]), "patient_a not fully in view at registration")
        qr = self.layout["qr_boards"]["qr_prescription"]["pose"]
        d = math.hypot(qr[0] - home[0], qr[1] - home[1])
        px_per_module = 0.4 / 37 * (320 / math.tan(HFOV / 2)) / d
        self.assertGreaterEqual(px_per_module, 3.0, "prescription QR too small in the image")

    def test_every_seat_seen_from_some_observation_point(self):
        people = self.layout["people"]
        seats = [people["patient_a"]["seat"][:2]] + [p["pose"][:2] for k, p in people.items() if k != "patient_a"]
        obs = [v for k, v in self.layout["locations"].items() if k.startswith("obs_")]
        for seat in seats:
            with self.subTest(seat=seat):
                self.assertTrue(any(self._in_view(o, seat) for o in obs))

    def test_qr_textures_decode(self):
        for name, spec in self.layout["qr_boards"].items():
            img = cv2.imread(os.path.join(PKG, "models", name, "materials", "textures", "qr.png"), cv2.IMREAD_GRAYSCALE)
            self.assertEqual(gw.decode_qr(img), [gw.qr_payload(spec)])


if __name__ == "__main__":
    unittest.main()
