"""Unit tests for core.reid (synthetic data; the OSNet test runs only when weights/ has the model)."""
import unittest
from pathlib import Path

import numpy as np

from patient_perception.core.matching import HOLD, MATCH
from patient_perception.core.reid import OnnxReidEmbedder, cosine, l2_normalise, match_embeddings, preprocess

WEIGHTS = Path(__file__).resolve().parents[4] / "weights/osnet/osnet_x0_25_msmt17.onnx"


class PreprocessTest(unittest.TestCase):
    def test_shape_and_normalisation(self):
        img = np.full((480, 640, 3), 255, np.uint8)
        blob = preprocess(img, (100, 50, 200, 400))
        self.assertEqual(blob.shape, (1, 3, 256, 128))
        # white -> (1 - mean) / std per RGB channel
        self.assertAlmostEqual(float(blob[0, 0, 0, 0]), (1 - 0.485) / 0.229, places=4)

    def test_empty_or_outside_crop(self):
        img = np.zeros((100, 100, 3), np.uint8)
        self.assertIsNone(preprocess(img, (50, 50, 51, 90)))
        self.assertIsNone(preprocess(img, (200, 10, 300, 90)))
        self.assertIsNotNone(preprocess(img, (-20, -20, 40, 60)))   # clipped to the image


class MatchEmbeddingsTest(unittest.TestCase):
    def setUp(self):
        self.ref = l2_normalise(np.array([1.0, 0.0, 0.0]))

    def test_match_when_clear(self):
        res = match_embeddings(self.ref, [("a", np.array([0.9, 0.1, 0])), ("b", np.array([0.1, 1.0, 0]))], 0.8, 0.1)
        self.assertEqual((res.decision, res.best_id), (MATCH, "a"))

    def test_hold_reasons(self):
        self.assertEqual(match_embeddings(self.ref, [], 0.8, 0.1).reason, "no_candidates")
        self.assertEqual(match_embeddings(None, [("a", self.ref)], 0.8, 0.1).reason, "reference_invalid")
        low = match_embeddings(self.ref, [("a", np.array([0.5, 0.5, 0.5]))], 0.8, 0.1)
        self.assertEqual((low.decision, low.reason), (HOLD, "below_min_score"))
        amb = match_embeddings(self.ref, [("a", np.array([1.0, 0.1, 0])), ("b", np.array([1.0, 0.12, 0]))], 0.8, 0.1)
        self.assertEqual(amb.reason, "ambiguous")
        unobs = match_embeddings(self.ref, [("a", self.ref), ("b", None)], 0.8, 0.1)
        self.assertEqual(unobs.reason, "unobservable_candidate")
        self.assertEqual(match_embeddings(self.ref, [("a", self.ref), ("b", None)], 0.8, 0.1,
                                          hold_on_unobservable=False).decision, MATCH)

    def test_cosine(self):
        self.assertAlmostEqual(cosine(np.array([2.0, 0]), np.array([5.0, 0])), 1.0)
        self.assertAlmostEqual(cosine(np.array([1.0, 0]), np.array([0, 3.0])), 0.0)


@unittest.skipUnless(WEIGHTS.is_file(), "OSNet weights not downloaded")
class OsnetTest(unittest.TestCase):
    def test_embedding_is_unit_and_deterministic(self):
        emb = OnnxReidEmbedder(WEIGHTS)
        rng = np.random.default_rng(0)
        img = rng.integers(0, 255, (480, 640, 3), dtype=np.uint8)
        a, b = emb.embed(img, (100, 50, 200, 400)), emb.embed(img, (100, 50, 200, 400))
        self.assertEqual(a.shape, (512,))
        self.assertAlmostEqual(float(np.linalg.norm(a)), 1.0, places=5)
        self.assertAlmostEqual(cosine(a, b), 1.0, places=6)
        self.assertEqual(OnnxReidEmbedder(WEIGHTS, feature="gap").embed(img, (100, 50, 200, 400)).shape, (128,))


if __name__ == "__main__":
    unittest.main()
