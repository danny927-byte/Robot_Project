"""Static checks of the generated hospital layout (no Gazebo, no ROS).

Checks that the committed map/world are in sync with the layout, every named
location is reachable for a robot disc on the static map, observation points
see the seats within the camera FOV, and the QR textures decode.
Camera views are checked for every robot profile in config/robots.yaml
(camera height, offset, pitch, HFOV and image size come from there).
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

ROBOT_RADIUS = 0.22  # largest robot (delivery_bot); turtlebot4 is 0.18
with open(os.path.join(PKG, "config", "robots.yaml"), encoding="utf-8") as _f:
    ROBOTS = yaml.safe_load(_f)


def project(robot_pose, cam, point):
    """Pixel (u, v) and forward depth of a map point for a camera of a robots.yaml profile.

    robot_pose is (x, y, yaw) of base_link on the floor. Pinhole model with
    fx = fy = width / (2 tan(hfov / 2)), principal point at the image centre
    (Gazebo rgbd_camera). Negative pitch looks up (ROS rpy).
    """
    x0, y0, yaw = robot_pose
    ox, oy, oz = cam["xyz"]
    pitch = cam["rpy"][1]
    cx = x0 + ox * math.cos(yaw) - oy * math.sin(yaw)
    cy = y0 + ox * math.sin(yaw) + oy * math.cos(yaw)
    dx, dy, dz = point[0] - cx, point[1] - cy, point[2] - oz
    fwd = dx * math.cos(yaw) + dy * math.sin(yaw)
    left = -dx * math.sin(yaw) + dy * math.cos(yaw)
    depth = fwd * math.cos(pitch) - dz * math.sin(pitch)
    up = fwd * math.sin(pitch) + dz * math.cos(pitch)
    f = cam["width"] / (2 * math.tan(cam["hfov"] / 2))
    return cam["width"] / 2 - f * left / depth, cam["height"] / 2 - f * up / depth, depth


def in_image(cam, uvd):
    u, v, depth = uvd
    return depth > 0.1 and 0 <= u <= cam["width"] and 0 <= v <= cam["height"]


PASSERBY_HALF_WIDTH = 0.3
PASSING_GAP = 0.6  # free width beside a passer-by: robot diameter 0.44 m + margin
ROUTE_CLEARANCE = 0.6  # route grid keeps this far from walls (0.7 no longer fits the 1.5 m pharmacy door)
# The grid route hugs the inside of turns; Nav2 drives up to ~1.3 m off it (passerby_1 on the corridor centre
# line, 1.24 m off the grid route, meets the robot head-on). A walker farther than this never meets the robot
# (passerby_4 at x 10.4, 2.88 m off: min gap > 1.7 m in all 10 crowd runs, docs/08 2026-12-02).
MEETS_ROUTE = 1.5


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

    @staticmethod
    def _in_view(robot_pose, cam, target_xy, top_z=1.7, half_w=0.21):
        """Whole mannequin (feet to top_z, half width half_w facing the camera) inside the image."""
        x, y = target_xy
        dx, dy = x - robot_pose[0], y - robot_pose[1]
        d = math.hypot(dx, dy) or 1.0
        nx, ny = -dy / d, dx / d  # sideways, perpendicular to the line of sight
        corners = [(x + s * half_w * nx, y + s * half_w * ny, z) for s in (-1, 1) for z in (0.0, top_z)]
        return all(in_image(cam, project(robot_pose, cam, c)) for c in corners)

    def _qr_view(self, robot_pose, cam, spec):
        """Assert all QR corners are in the image and modules are >= 3 px wide."""
        x, y, z, yaw = spec['pose']
        half = spec['size'] / 2
        us = []
        for side in (-1, 1):
            for vertical in (-1, 1):
                corner = (x - math.sin(yaw) * side * half, y + math.cos(yaw) * side * half, z + vertical * half)
                uvd = project(robot_pose, cam, corner)
                self.assertTrue(in_image(cam, uvd), f'QR corner outside image: {uvd}')
                us.append(uvd[0])
        modules = gw.encode_qr(gw.qr_payload(spec), module_px=1, border_modules=4).shape[1]
        self.assertGreaterEqual((max(us) - min(us)) / modules, 3, 'QR modules too small')

    def test_registration_view(self):
        home = self.layout["locations"]["home"]
        a = self.layout["people"]["patient_a"]["pose"]
        for robot, profile in ROBOTS.items():
            with self.subTest(robot=robot):
                cam = profile["camera"]
                self.assertTrue(self._in_view(home, cam, a[:2]), "patient_a not fully in view at registration")
                self._qr_view(home, cam, self.layout["qr_boards"]["qr_prescription"])

    def test_pharmacy_bag_qr_view(self):
        for robot, profile in ROBOTS.items():
            with self.subTest(robot=robot):
                self._qr_view(self.layout["locations"]["pharmacy"], profile["camera"],
                              self.layout["qr_boards"]["qr_bag"])

    def test_every_seat_seen_from_some_observation_point(self):
        people = self.layout["people"]
        seats = [people["patient_a"]["seat"][:2]] + [p["pose"][:2] for k, p in people.items() if k != "patient_a"]
        obs = [v for k, v in self.layout["locations"].items() if k.startswith("obs_")]
        for robot, profile in ROBOTS.items():
            for seat in seats:
                with self.subTest(robot=robot, seat=seat):
                    self.assertTrue(any(self._in_view(o, profile["camera"], seat) for o in obs))

    def test_whole_person_in_view_at_verify_standoff(self):
        """mission_node re-verifies the target from verify_standoff (2.5 m) facing the person."""
        for robot, profile in ROBOTS.items():
            with self.subTest(robot=robot):
                self.assertTrue(self._in_view((0.0, 0.0, 0.0), profile["camera"], (2.5, 0.0)))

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

    def test_seat_walk_stays_clear(self):
        """A patient's walk to the seat (scenario_node seat_walk) keeps 0.25 m from walls and furniture
        (except the last 0.3 m into the seat, which stands against its chair)."""
        free = (self.pgm == 254).astype(np.uint8)
        r = int(round(0.25 / self.res))
        clear = cv2.erode(free, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))).astype(bool)
        for name, spec in self.layout["people"].items():
            if "seat_walk" not in spec:
                continue
            pts = [tuple(p) for p in spec["seat_walk"]["path"]] + [tuple(spec["seat"][:2])]
            with self.subTest(person=name):
                self.assertEqual(pts[0], tuple(spec["pose"][:2]), "seat_walk must start at the registration pose")
                self.assertGreater(spec["seat_walk"]["speed"], 0)
                for k, ((ax, ay), (bx, by)) in enumerate(zip(pts, pts[1:])):
                    n = max(1, int(np.hypot(bx - ax, by - ay) / 0.05))
                    last = n - 6 if k == len(pts) - 2 else n
                    for i in range(last + 1):
                        x, y = ax + (bx - ax) * i / n, ay + (by - ay) * i / n
                        row, col = self.cell(x, y)
                        self.assertTrue(clear[row, col], f"{name} walk hits a wall or furniture at ({x:.2f}, {y:.2f})")

    def test_standing_passersby_out_of_home_view(self):
        """Walkers stand at their pose until the robot leaves home: a second person there fails registration."""
        home = self.layout["locations"]["home"]
        for name, spec in self.layout.get("passersby", {}).items():
            x, y, _ = spec["pose"]
            for robot, prof in ROBOTS.items():
                with self.subTest(passerby=name, robot=robot):
                    uvd = project(home, prof["camera"], (x, y, 1.0))
                    visible = in_image(prof["camera"], (uvd[0], prof["camera"]["height"] / 2, uvd[2]))
                    self.assertFalse(visible and not self._wall_blocks(home[:2], (x, y)),
                                     f"{name} visible to {robot} from home")

    def _route_cells(self):
        """Shortest grid route home -> pharmacy -> waiting_room -> home, ROUTE_CLEARANCE from walls."""
        free = (self.pgm == 254).astype(np.uint8)
        r = int(math.ceil(ROUTE_CLEARANCE / self.res))
        ok = cv2.erode(free, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))).astype(bool)
        locs = self.layout["locations"]
        stops = [locs[k][:2] for k in ("home", "pharmacy", "waiting_room", "home")]
        steps = [(dr, dc) for dr in (-1, 0, 1) for dc in (-1, 0, 1) if dr or dc]
        cells = []
        for a, b in zip(stops, stops[1:]):
            start, goal = self.cell(*a), self.cell(*b)
            ok_ab = ok.copy()
            ok_ab[start] = ok_ab[goal] = True   # stops sit nearer than ROUTE_CLEARANCE to furniture
            prev = {start: None}
            q = deque([start])
            while q and goal not in prev:
                cur = q.popleft()
                for dr, dc in steps:
                    n = (cur[0] + dr, cur[1] + dc)
                    if 0 <= n[0] < ok.shape[0] and 0 <= n[1] < ok.shape[1] and ok_ab[n] and n not in prev:
                        prev[n] = cur
                        q.append(n)
            self.assertIn(goal, prev, f"no route {a} -> {b} with {ROUTE_CLEARANCE} m clearance")
            n = goal
            while n is not None:
                cells.append(n)
                n = prev[n]
        return [(self.origin[0] + (c + 0.5) * self.res, self.origin[1] + (self.pgm.shape[0] - 1 - r_ + 0.5) * self.res)
                for r_, c in cells]

    def test_walk_paths_meet_the_robot_route(self):
        """A walker that never comes near the robot route adds nothing to a crowd comparison."""
        walks = {n: s["walk"]["path"] for n, s in self.layout.get("passersby", {}).items() if "walk" in s}
        if not walks:
            self.skipTest("no walkers in this layout")
        route = np.array(self._route_cells())
        for name, path in walks.items():
            pts = []
            for (x0, y0), (x1, y1) in zip(path, path[1:]):
                n = max(1, int(math.dist((x0, y0), (x1, y1)) / self.res))
                pts += [(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n) for i in range(n + 1)]
            d = min(float(np.min(np.hypot(route[:, 0] - x, route[:, 1] - y))) for x, y in pts)
            with self.subTest(passerby=name):
                self.assertLessEqual(d, MEETS_ROUTE, f"{name} stays {d:.2f} m from the robot route")

    def _wall_blocks(self, a, b):
        """True if a wall rectangle crosses the segment a-b (walls are taller than every camera)."""
        n = max(2, int(math.dist(a, b) / 0.02))
        for x1, y1, x2, y2 in gw.wall_boxes(self.layout):
            for i in range(1, n):
                x, y = a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n
                if x1 <= x <= x2 and y1 <= y <= y2:
                    return True
        return False

    def test_decor_people_out_of_view_and_paths(self):
        decor = self.layout.get("decor", {})
        if not decor:
            self.skipTest("no decor in this layout")
        with open(os.path.join(PKG, "worlds", f"{self.world_name}_decor.sdf"), encoding="utf-8") as f:
            self.assertEqual(f.read(), gw.world_sdf(self.layout, decor=True), "re-run generate_world.py")
        locs = self.layout["locations"]
        # Where the robot looks for people: registration at home, the waiting-room views.
        views = [locs["home"]] + [v for k, v in locs.items() if k.startswith("obs_") or k == "waiting_room"]
        walks = [s["walk"]["path"] for s in self.layout.get("passersby", {}).values() if "walk" in s]
        free = self.pgm == 254
        for name, spec in decor.items():
            x, y, _ = spec["pose"]
            with self.subTest(decor=name):
                self.assertNotIn(name, self.layout["people"])
                row, col = self.cell(x, y)
                self.assertTrue(free[row, col], f"{name} stands inside a wall or furniture")
                self.assertFalse(0 < x < 6.5 and 6 < y < 12, f"{name} is in the waiting room")
                for robot, prof in ROBOTS.items():
                    for view in views:
                        uvd = project(view, prof["camera"], (x, y, 1.0))
                        visible = in_image(prof["camera"], (uvd[0], prof["camera"]["height"] / 2, uvd[2]))
                        self.assertFalse(visible and not self._wall_blocks(view[:2], (x, y)),
                                         f"{name} visible to {robot} from {view}")
                for path in walks:
                    for (x0, y0), (x1, y1) in zip(path, path[1:]):
                        t = max(0.0, min(1.0, ((x - x0) * (x1 - x0) + (y - y0) * (y1 - y0))
                                         / max(1e-9, (x1 - x0) ** 2 + (y1 - y0) ** 2)))
                        d = math.dist((x, y), (x0 + t * (x1 - x0), y0 + t * (y1 - y0)))
                        self.assertGreater(d, 1.5, f"{name} stands on a walker path")

    def test_walk_paths_stay_free_and_out_of_the_waiting_room(self):
        free = self.pgm == 254
        seats = [s["seat"][:2] for s in self.layout["people"].values() if "seat" in s]
        seats += [s["pose"][:2] for n, s in self.layout["people"].items() if "seat" not in s and n != "patient_a"]
        for name, spec in self.layout.get("passersby", {}).items():
            if "walk" not in spec:
                continue
            path = spec["walk"]["path"]
            with self.subTest(passerby=name):
                self.assertGreater(spec["walk"]["speed"], 0)
                for (x0, y0), (x1, y1) in zip(path, path[1:]):
                    n = max(1, int(math.dist((x0, y0), (x1, y1)) / self.res))
                    for i in range(n + 1):
                        x, y = x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n
                        r = PASSERBY_HALF_WIDTH
                        for px, py in ((x, y), (x - r, y), (x + r, y), (x, y - r), (x, y + r)):
                            row, col = self.cell(px, py)
                            self.assertTrue(free[row, col], f"{name} walks into a wall at ({px:.2f}, {py:.2f})")
                        for sx, sy in seats:   # keep away from the seated patients (re-identification scene)
                            self.assertGreater(math.dist((x, y), (sx, sy)), 2.0, f"{name} passes a patient")


class SmallHospitalLayoutTests(LayoutChecks, unittest.TestCase):
    LAYOUT_FILE = "hospital_layout.yaml"


class LobbyHospitalLayoutTests(LayoutChecks, unittest.TestCase):
    LAYOUT_FILE = "hospital_lobby_layout.yaml"


class CrowdLobbyLayoutTests(LayoutChecks, unittest.TestCase):
    LAYOUT_FILE = "hospital_lobby_crowd_layout.yaml"


if __name__ == "__main__":
    unittest.main()
