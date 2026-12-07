"""RViz demo 'Decision' panel text (no ROS): QR status from mission states and the re-ID decision line."""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from delivery_mission.core import demo_markers as D  # noqa: E402
from delivery_mission.core import mission as M  # noqa: E402


class DecisionPanelTests(unittest.TestCase):
    def test_order_matches_mission_states(self):
        for s in D.ORDER:
            self.assertIn(s, vars(M).values(), s)

    def test_qr_progress(self):
        self.assertEqual(D.qr_lines("idle"), ["Prescription QR: waiting", "Bag QR: pending"])
        self.assertEqual(D.qr_lines("to_pharmacy"), ["Prescription QR: verified", "Bag QR: pending"])
        self.assertEqual(D.qr_lines("scan_bag")[1], "Bag QR: checking...")
        self.assertEqual(D.qr_lines("handover")[1], "Bag QR: matches prescription")
        self.assertEqual(D.qr_lines("failed", "bag_mismatch:x", "scan_bag")[1], "Bag QR: MISMATCH")
        self.assertEqual(D.qr_lines("failed", "preparation_timeout", "wait_ready"),
                         ["Prescription QR: verified", "Bag QR: pending"])

    def test_reid_line(self):
        self.assertEqual(D.reid_line(None, "D1"), "Re-ID: not started")
        m = {"delivery_id": "D1", "decision": "match", "reason": "ok", "candidates": 2, "best": 0.825, "margin": 0.647}
        self.assertEqual(D.reid_line(m, "D1"), "Re-ID: 2 candidate(s) -> MATCH 0.82, margin 0.65")
        self.assertEqual(D.reid_line(m, "D2"), "Re-ID: not started")   # previous delivery's result
        h = {"delivery_id": "D1", "decision": "hold", "reason": "below_min_score", "candidates": 2, "best": 0.176,
             "margin": 0.025}
        self.assertEqual(D.reid_line(h, "D1"), "Re-ID: 2 candidate(s) -> HOLD 0.18 (below_min_score)")

    def test_ascii_only(self):  # RViz text font has no Hangul glyphs
        self.assertTrue(D.decision_panel("handover", "", "handover", None, "D1").isascii())


if __name__ == "__main__":
    unittest.main()
