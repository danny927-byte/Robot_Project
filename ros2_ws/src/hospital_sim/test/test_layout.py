"""Static checks of the generated hospital layout (no Gazebo, no ROS).

Checks that the committed map/world are in sync with the layout, every named
location is reachable for a robot disc on the static map, observation points
see the seats within the camera FOV, and the QR textures decode.
"""
import math
import os
import sys
import unittest
import xml.etree.ElementTree as ET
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


PASSERBY_HALF_WIDTH = 0.3
PASSING_GAP = 0.6  # free width beside a passer-by: robot diameter 0.44 m + margin


def load(name="hospital_layout.yaml"):
    return gw.load_layout(os.path.join(PKG, "config", name))


class LayoutChecks:
    """Checks shared by every layout; subclasses set LAYOUT_FILE."""
    LAYOUT_FILE = None

    @classmethod
    def setUpClass(cls):
        cls.layout = load(cls.LAYOUT_FILE)
        cls.world_name = cls.layout["world_name"]
        cls.res = cls.layout["map_resolution"]
        cls.pgm = cv2.imread(os.path.join(PKG, "maps", f"{cls.world_name}.pgm"), cv2.IMREAD_UNCHANGED)
        with open(os.path.join(PKG, "maps", f"{cls.world_name}.yaml"), encoding="utf-8") as f:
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

    def test_public_models_replace_primitive_people_and_furniture(self):
        world = gw.world_sdf(self.layout)
        self.assertIn("patient_green", world)
        self.assertIn("patient_red", world)
        self.assertIn("patient_yellow", world)
        self.assertIn("nursesstation", world)
        self.assertNotIn("head_vis", world)
        self.assertNotIn("<render_engine>ogre2", world)

    def test_qr_backing_is_behind_positive_x_front(self):
        for name, spec in self.layout['qr_boards'].items():
            model = ET.fromstring(gw.qr_model(name, spec))
            back = model.find("link[@name='board']/visual[@name='back']")
            x = float(back.find('pose').text.split()[0])
            thickness = float(back.find('geometry/box/size').text.split()[0])
            self.assertLess(x + thickness / 2, 0, 'backing occludes the +x facing QR')

    def test_committed_files_match_layout(self):
        self.assertTrue(np.array_equal(self.pgm, gw.occupancy(self.layout)), "re-run generate_world.py")
        with open(os.path.join(PKG, "worlds", f"{self.world_name}.sdf"), encoding="utf-8") as f:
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
        spec = self.layout["qr_boards"]["qr_prescription"]
        x, y, z, yaw = spec['pose']
        cam_x = home[0] + .10 * math.cos(home[2])
        cam_y = home[1] + .10 * math.sin(home[2])
        fx = 320 / math.tan(HFOV / 2)
        projected = []
        for side in (-1, 1):
            dx = x - math.sin(yaw) * side * spec['size']/2 - cam_x
            dy = y + math.cos(yaw) * side * spec['size']/2 - cam_y
            depth = dx*math.cos(home[2]) + dy*math.sin(home[2])
            lateral = -dx*math.sin(home[2]) + dy*math.cos(home[2])
            self.assertGreater(depth, .1)
            self.assertLessEqual(abs(math.atan2(lateral, depth)), HFOV/2, 'QR corner outside image')
            for vertical in (-1, 1):
                self.assertLessEqual(abs(math.atan2(z+vertical*spec['size']/2-CAM_Z, depth)), VFOV/2)
            projected.append(fx*lateral/depth)
        modules = gw.encode_qr(gw.qr_payload(spec), module_px=1, border_modules=4).shape[1]
        self.assertGreaterEqual(abs(projected[1]-projected[0])/modules, 3, 'QR modules too small')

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
            self.assertTrue(gw.texture_decodes(img, gw.qr_payload(spec)), name)

    def test_passersby_in_world_and_not_patients(self):
        world = gw.world_sdf(self.layout)
        for name, spec in self.layout.get("passersby", {}).items():
            with self.subTest(passerby=name):
                self.assertIn(f"<name>{name}</name>", world)
                self.assertIn(f"model://{spec['asset']}", world)
                self.assertNotIn(name, self.layout["people"])
                self.assertNotIn("seat", spec)

    def test_passersby_leave_corridor_passable(self):
        free = self.pgm == 254
        for name, spec in self.layout.get("passersby", {}).items():
            x, y, _ = spec["pose"]
            row, col = self.cell(x, y)
            with self.subTest(passerby=name):
                self.assertTrue(free[row, col], f"{name} stands inside a wall or furniture")
                left = col
                while left > 0 and free[row, left - 1]:
                    left -= 1
                right = col
                while right < free.shape[1] - 1 and free[row, right + 1]:
                    right += 1
                x_left = self.origin[0] + left * self.res
                x_right = self.origin[0] + (right + 1) * self.res
                gap = max(x - PASSERBY_HALF_WIDTH - x_left, x_right - (x + PASSERBY_HALF_WIDTH))
                self.assertGreaterEqual(gap, PASSING_GAP, f"{name} blocks the corridor")


# Measured on MaleVisitorStatic (docs/superpowers/specs/2026-11-24-reobserve-scene-check-design.md).
TROUSERS_Z = (0.36, 0.92)
PERSON_HALF_WIDTH = 0.21


class ReobserveLayoutTests(LayoutChecks, unittest.TestCase):
    LAYOUT_FILE = "hospital_reobserve_layout.yaml"

    def test_public_models_replace_primitive_people_and_furniture(self):
        world = gw.world_sdf(self.layout)
        self.assertIn("model://patient_blue_black", world)
        self.assertIn("model://patient_blue_beige", world)
        self.assertIn("nursesstation", world)
        self.assertIn("<model name='partitions'>", world)

    def _camera(self, name):
        x, y, yaw = self.layout["locations"][name]
        return x + 0.10 * math.cos(yaw), y + 0.10 * math.sin(yaw), yaw

    def _people(self):
        people = self.layout["people"]
        return {"target": people["patient_a"]["seat"][:2], "lookalike": people["patient_b"]["pose"][:2]}

    def _screen_crossing(self, cam, person):
        """(t, x) where the floor-plan sight line camera->person crosses the screen's front face."""
        x1, y1, x2, y2, _ = self.layout["partitions"]["reobserve_screen"]
        cx, cy, _ = cam
        t = (y1 - cy) / (person[1] - cy)
        return t, cx + t * (person[0] - cx)

    def _bearing(self, cam, person):
        b = math.atan2(person[1] - cam[1], person[0] - cam[0]) - cam[2]
        return (b + math.pi) % (2 * math.pi) - math.pi

    def test_front_view_hides_both_lower_bodies(self):
        cam = self._camera("reobserve_front")
        x1, _, x2, _, height = self.layout["partitions"]["reobserve_screen"]
        for who, person in self._people().items():
            with self.subTest(person=who):
                t, x = self._screen_crossing(cam, person)
                self.assertTrue(0 < t < 1 and x1 <= x <= x2, "screen not between camera and person")
                shadow = CAM_Z - (CAM_Z - height) / t   # sight line over the screen top at the person
                self.assertGreaterEqual(shadow, TROUSERS_Z[1], "trousers visible above the screen")
                self.assertTrue(self._in_view(cam, person))

    def test_side_view_shows_target_lower_body(self):
        cam = self._camera("reobserve_side")
        x1, _, x2, _, _ = self.layout["partitions"]["reobserve_screen"]
        people = self._people()
        for dx in (-PERSON_HALF_WIDTH, 0.0, PERSON_HALF_WIDTH):
            t, x = self._screen_crossing(cam, (people["target"][0] + dx, people["target"][1]))
            self.assertFalse(0 < t < 1 and x1 <= x <= x2, f"screen hides target trousers (offset {dx})")
        for who, person in people.items():
            with self.subTest(person=who):
                self.assertTrue(self._in_view(cam, person))
        gap = abs(self._bearing(cam, people["target"]) - self._bearing(cam, people["lookalike"]))
        halves = sum(math.atan2(PERSON_HALF_WIDTH, math.dist(cam[:2], p)) for p in people.values())
        self.assertGreater(gap, halves, "people overlap in the side view")


class SmallHospitalLayoutTests(LayoutChecks, unittest.TestCase):
    LAYOUT_FILE = "hospital_layout.yaml"


class LobbyHospitalLayoutTests(LayoutChecks, unittest.TestCase):
    LAYOUT_FILE = "hospital_lobby_layout.yaml"


if __name__ == "__main__":
    unittest.main()
