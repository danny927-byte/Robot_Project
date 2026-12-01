"""Unit tests for patient_perception.core with SYNTHETIC images.

These verify extraction, storage and decision logic only. Passing them says
nothing about re-identification accuracy on real Gazebo people.
Run:  python3 -m unittest discover -s test -v   (from the package root)
"""
import dataclasses
import os
import sys
import tempfile
import unittest

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from patient_perception.core import (  # noqa: E402
    HOLD, MATCH, Candidate, FeatureConfig, FeatureVersionMismatch, MatchConfig,
    compare_appearance, extract_appearance, load_appearance, load_config,
    match_candidates, save_appearance,
)

CONFIG_YAML = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                           "config", "appearance_features.yaml")

W, H = 320, 240
BBOX = (100, 20, 180, 230)  # x1, y1, x2, y2


def hsv_color(h, s, v):
    return tuple(int(c) for c in cv2.cvtColor(np.uint8([[[h, s, v]]]), cv2.COLOR_HSV2BGR)[0, 0])


BLUE = hsv_color(115, 220, 200)
RED_LOW = hsv_color(2, 220, 200)     # red just above 0
RED_HIGH = hsv_color(177, 220, 200)  # red just below 180 (wrap-around)
BLACK = (20, 20, 20)
WHITE = (235, 235, 235)
LIGHT = (205, 205, 205)              # light, low-saturation trousers
BG = (128, 128, 128)
SKIN = hsv_color(12, 120, 210)


def person(upper, lower, bbox=BBOX, noise=0.0, seed=0, size=(W, H)):
    """Draw a box 'person': head, upper body, lower body."""
    width, height = size
    img = np.full((height, width, 3), BG, np.uint8)
    x1, y1, x2, y2 = bbox
    bh = y2 - y1

    def rect(top, bottom, color):
        cv2.rectangle(img, (int(x1), int(y1 + top * bh)), (int(x2) - 1, int(y1 + bottom * bh) - 1), color, -1)

    rect(0.00, 0.15, SKIN)
    rect(0.15, 0.53, upper)
    rect(0.53, 0.98, lower)
    if noise:
        rng = np.random.default_rng(seed)
        img = np.clip(img.astype(np.float32) + rng.normal(0, noise, img.shape), 0, 255).astype(np.uint8)
    return img


class CoreTestBase(unittest.TestCase):
    def setUp(self):
        self.fcfg, self.mcfg = load_config(CONFIG_YAML)

    def app(self, upper, lower, bbox=BBOX, noise=4.0, seed=0, **kw):
        return extract_appearance(person(upper, lower, bbox, noise, seed), bbox, self.fcfg, **kw)

    def score(self, a, b, mcfg=None):
        return compare_appearance(a, b, mcfg or self.mcfg).score


class ColourTests(CoreTestBase):
    def test_same_clothes_high_different_low(self):
        ref = self.app(BLUE, BLACK, seed=1)
        self.assertGreater(self.score(ref, self.app(BLUE, BLACK, seed=2)), 0.9)
        self.assertLess(self.score(ref, self.app(RED_LOW, WHITE, seed=3)), 0.3)

    def test_blue_vs_red_upper(self):
        upper_only = MatchConfig(weights={"upper": 1.0})
        s = self.score(self.app(BLUE, BLACK), self.app(RED_LOW, BLACK, seed=5), upper_only)
        self.assertLess(s, 0.2)

    def test_red_hue_wraparound(self):
        upper_only = MatchConfig(weights={"upper": 1.0})
        s = self.score(self.app(RED_LOW, BLACK), self.app(RED_HIGH, BLACK, seed=7), upper_only)
        self.assertGreater(s, 0.85, "hue 2 and hue 177 are both red")

    def test_black_white_use_brightness(self):
        lower_only = MatchConfig(weights={"lower": 1.0})
        black = self.app(BLUE, BLACK)
        self.assertLess(black.parts["lower"].chroma_fraction, 0.05)
        self.assertGreater(self.score(black, self.app(BLUE, BLACK, seed=9), lower_only), 0.9)
        self.assertLess(self.score(black, self.app(BLUE, WHITE, seed=9), lower_only), 0.2)

    def test_chroma_brightness_bins_separate_dark_shade(self):
        """Same hue and saturation, different brightness (green vs dark green): only chroma_val_bins tells them apart."""
        green, dark = hsv_color(60, 215, 200), hsv_color(60, 215, 100)
        upper_only = MatchConfig(weights={"upper": 1.0})
        hue_sat_only = dataclasses.replace(self.fcfg, chroma_val_bins=1)
        g1 = extract_appearance(person(green, BLACK, BBOX, 4.0, 0), BBOX, hue_sat_only)
        d1 = extract_appearance(person(dark, BLACK, BBOX, 4.0, 4), BBOX, hue_sat_only)
        self.assertGreater(compare_appearance(g1, d1, upper_only).score, 0.8)
        self.assertEqual(self.fcfg.chroma_val_bins, 3)   # shipped config
        cfg = self.fcfg
        a = extract_appearance(person(green, BLACK, BBOX, 4.0, 0), BBOX, cfg)
        b = extract_appearance(person(dark, BLACK, BBOX, 4.0, 4), BBOX, cfg)
        same = extract_appearance(person(green, BLACK, BBOX, 4.0, 5), BBOX, cfg)
        self.assertLess(compare_appearance(a, b, upper_only).score, 0.2)
        self.assertGreater(compare_appearance(a, same, upper_only).score, 0.9)
        self.assertEqual(a.parts["upper"].hist.shape, (cfg.hue_bins * cfg.sat_bins * 3 + cfg.val_bins,))
        self.assertNotEqual(hue_sat_only.version, self.fcfg.version)

    def test_histogram_normalised(self):
        part = self.app(BLUE, BLACK).parts["upper"]
        self.assertTrue(part.valid)
        self.assertAlmostEqual(float(part.hist.sum()), 1.0, places=5)
        expected_len = self.fcfg.hue_bins * self.fcfg.sat_bins * self.fcfg.chroma_val_bins + self.fcfg.val_bins
        self.assertEqual(part.hist.shape, (expected_len,))


class ValidityTests(CoreTestBase):
    def test_bbox_outside_image_is_invalid(self):
        app = extract_appearance(person(BLUE, BLACK), (400, 300, 480, 400), self.fcfg)
        self.assertFalse(app.valid)
        self.assertEqual({p.reason for p in app.parts.values()}, {"bbox_too_small"})

    def test_empty_and_degenerate_bbox(self):
        img = person(BLUE, BLACK)
        for bbox in [(150, 100, 150, 200), (180, 230, 100, 20), (float("nan"), 0, 10, 10)]:
            app = extract_appearance(img, bbox, self.fcfg)
            self.assertFalse(app.valid, bbox)
            self.assertEqual(app.parts["upper"].reason, "empty_bbox")

    def test_lower_body_out_of_frame(self):
        bbox = (100, 60, 180, 440)  # lower region starts below the 240 px image
        app = extract_appearance(person(BLUE, BLACK, bbox), bbox, self.fcfg)
        self.assertTrue(app.parts["upper"].valid)
        self.assertFalse(app.parts["lower"].valid)
        self.assertIn(app.parts["lower"].reason, {"outside_image", "truncated"})

    def test_partial_comparison_uses_common_parts_only(self):
        ref = self.app(BLUE, BLACK)
        bbox = (100, 60, 180, 440)
        cand = extract_appearance(person(BLUE, BLACK, bbox, 4.0, 3), bbox, self.fcfg)
        one_part = dataclasses.replace(self.mcfg, min_common_parts=1)
        cmp = compare_appearance(ref, cand, one_part)
        self.assertEqual(cmp.used_parts, ("upper",))
        self.assertAlmostEqual(cmp.score, cmp.part_scores["upper"])  # weights renormalised
        # Shipped config needs both parts: a candidate with its lower body cut is not compared.
        self.assertEqual(self.mcfg.min_common_parts, 2)
        self.assertEqual(compare_appearance(ref, cand, self.mcfg).reason, "no_common_valid_parts")

    def test_occlusion_mask_invalidates_part(self):
        mask = np.zeros((H, W), np.uint8)
        mask[120:240, :] = 255  # hide the lower body
        app = extract_appearance(person(BLUE, BLACK), BBOX, self.fcfg, occlusion_mask=mask)
        self.assertTrue(app.parts["upper"].valid)
        self.assertEqual(app.parts["lower"].reason, "too_few_pixels")

    def test_no_common_parts_is_not_comparable(self):
        mask_lower = np.zeros((H, W), np.uint8); mask_lower[120:, :] = 255
        mask_upper = np.zeros((H, W), np.uint8); mask_upper[:125, :] = 255
        a = extract_appearance(person(BLUE, BLACK), BBOX, self.fcfg, occlusion_mask=mask_lower)
        b = extract_appearance(person(BLUE, BLACK), BBOX, self.fcfg, occlusion_mask=mask_upper)
        cmp = compare_appearance(a, b, self.mcfg)
        self.assertIsNone(cmp.score)
        self.assertEqual(cmp.reason, "no_common_valid_parts")

    def test_bad_image_rejected(self):
        with self.assertRaises(ValueError):
            extract_appearance(np.zeros((10, 10), np.uint8), (0, 0, 5, 5), self.fcfg)
        with self.assertRaises(ValueError):
            extract_appearance(np.zeros((10, 10, 3), np.float32), (0, 0, 5, 5), self.fcfg)


class DecisionTests(CoreTestBase):
    def cands(self, specs):
        return [Candidate(observation_id=oid, appearance=self.app(u, l, seed=i + 10), frame_id="camera_optical")
                for i, (oid, u, l) in enumerate(specs)]

    def test_no_candidates(self):
        res = match_candidates(self.app(BLUE, BLACK), [], self.mcfg)
        self.assertEqual((res.decision, res.reason), (HOLD, "no_candidates"))

    def test_clear_match(self):
        res = match_candidates(self.app(BLUE, BLACK),
                               self.cands([("o1", RED_LOW, BLACK), ("o2", BLUE, BLACK)]), self.mcfg)
        self.assertEqual((res.decision, res.best.observation_id), (MATCH, "o2"))
        self.assertGreaterEqual(res.margin, self.mcfg.min_margin)

    def test_tied_candidates_hold(self):
        res = match_candidates(self.app(BLUE, BLACK),
                               self.cands([("o1", BLUE, BLACK), ("o2", BLUE, BLACK)]), self.mcfg)
        self.assertEqual((res.decision, res.reason), (HOLD, "ambiguous"))

    def test_below_min_score_hold(self):
        res = match_candidates(self.app(BLUE, BLACK), self.cands([("o1", RED_LOW, WHITE)]), self.mcfg)
        self.assertEqual((res.decision, res.reason), (HOLD, "below_min_score"))

    def test_upper_only_vs_upper_and_lower(self):
        """Proposal scene: blue/black, red/black, blue/light. Target blue/black."""
        ref = self.app(BLUE, BLACK)
        cands = self.cands([("a", RED_LOW, BLACK), ("b", BLUE, BLACK), ("c", BLUE, LIGHT)])
        upper_only = dataclasses.replace(self.mcfg, weights={"upper": 1.0}, min_common_parts=1)
        self.assertEqual(match_candidates(ref, cands, upper_only).reason, "ambiguous")
        res = match_candidates(ref, cands, self.mcfg)
        self.assertEqual((res.decision, res.best.observation_id), (MATCH, "b"))

    def test_unobservable_candidate_forces_hold(self):
        ref = self.app(BLUE, BLACK)
        hidden_mask = np.zeros((H, W), np.uint8); hidden_mask[:, :] = 255
        hidden = Candidate("o9", extract_appearance(person(BLUE, BLACK), BBOX, self.fcfg,
                                                    occlusion_mask=hidden_mask))
        cands = self.cands([("o1", BLUE, BLACK), ("o2", RED_LOW, WHITE)]) + [hidden]
        self.assertEqual(match_candidates(ref, cands, self.mcfg).reason, "unobservable_candidate")
        relaxed = dataclasses.replace(self.mcfg, hold_on_unobservable_candidate=False)
        self.assertEqual(match_candidates(ref, cands, relaxed).decision, MATCH)

    def test_config_version_mismatch_raises(self):
        other = dataclasses.replace(self.fcfg, hue_bins=12)
        self.assertNotEqual(other.version, self.fcfg.version)
        a = self.app(BLUE, BLACK)
        b = extract_appearance(person(BLUE, BLACK), BBOX, other)
        with self.assertRaises(FeatureVersionMismatch):
            compare_appearance(a, b, self.mcfg)
        with self.assertRaises(FeatureVersionMismatch):
            match_candidates(a, [Candidate("o1", b)], self.mcfg)


class StorageAndConfigTests(CoreTestBase):
    def test_save_reload_roundtrip(self):
        ref = self.app(BLUE, BLACK)
        cand = self.app(BLUE, BLACK, seed=4)
        with tempfile.TemporaryDirectory() as tmp:
            path = save_appearance(ref, os.path.join(tmp, "delivery", "ref.json"))
            loaded = load_appearance(path)
        self.assertEqual(loaded.config_version, ref.config_version)
        for part in ("upper", "lower"):
            np.testing.assert_array_equal(loaded.parts[part].hist, ref.parts[part].hist)
        self.assertEqual(self.score(loaded, cand), self.score(ref, cand))

    def test_unknown_schema_rejected(self):
        data = self.app(BLUE, BLACK).to_dict()
        data["schema_version"] = 99
        from patient_perception.core import Appearance
        with self.assertRaises(ValueError):
            Appearance.from_dict(data)

    def test_version_stable_and_independent_of_matching(self):
        self.assertEqual(self.fcfg.version, FeatureConfig().version)  # YAML == code defaults
        self.assertTrue(self.fcfg.version.startswith("hsv-hist/"))
        # changing matching thresholds must not change the feature version
        fcfg2, _ = load_config(CONFIG_YAML)
        self.assertEqual(fcfg2.version, self.fcfg.version)

    def test_invalid_config_rejected(self):
        bad = dataclasses.replace(self.fcfg, hue_bins=7)
        with self.assertRaises(ValueError):
            bad.validate()
        with self.assertRaises(ValueError):
            MatchConfig(weights={"hat": 1.0}).validate()


if __name__ == "__main__":
    unittest.main()
