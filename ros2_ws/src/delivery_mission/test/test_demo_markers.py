"""RViz demo overlay text (no ROS): place labels from the lobby layout and mission state lines."""
import os
import sys
import unittest
from pathlib import Path

import yaml

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from delivery_mission.core import demo_markers as D  # noqa: E402
from delivery_mission.core import mission as M  # noqa: E402

LAYOUT = Path(__file__).resolve().parents[2] / "hospital_sim" / "config" / "hospital_lobby_layout.yaml"


class DemoMarkerTests(unittest.TestCase):
    def test_lobby_places(self):
        locations = yaml.safe_load(LAYOUT.read_text(encoding="utf-8"))["locations"]
        labels = {key: (label, x, y) for key, label, x, y in D.place_labels(locations)}
        self.assertEqual(labels["home"], ("Reception (home)", 1.0, 3.0))
        self.assertEqual(labels["pharmacy"][0], "Pharmacy")
        self.assertEqual(labels["waiting_room"][0], "Waiting room entrance")
        self.assertEqual(labels["obs_2"][0], "Viewpoint 2")

    def test_every_mission_state_has_text(self):
        states = [v for k, v in vars(M).items() if k.isupper() and isinstance(v, str) and k not in ("MATCH", "HOLD")]
        self.assertIn("to_pharmacy", states)
        for state in states:
            self.assertIn(state, D.STATE_TEXT, state)

    def test_state_lines(self):
        self.assertEqual(D.state_line("to_pharmacy"), "Driving to pharmacy [to_pharmacy]")
        self.assertEqual(D.state_line("failed", "preparation_timeout"),
                         "Delivery failed: returning home [failed] (preparation_timeout)")
        self.assertEqual(D.state_line(""), "No mission")
        self.assertEqual(D.mission_banner("handover", "D-1"), "Delivery D-1\nHanding over medicine [handover]")

    def test_ascii_only(self):  # RViz text font has no Hangul glyphs
        for text in list(D.STATE_TEXT.values()) + list(D.PLACE_LABELS.values()):
            self.assertTrue(text.isascii(), text)


if __name__ == "__main__":
    unittest.main()
