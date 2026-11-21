"""Detector pre/post-processing tests with synthetic network outputs (no weights)."""
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from patient_perception.core.detector import letterbox, parse_output, unletterbox  # noqa: E402


class LetterboxTests(unittest.TestCase):
    def test_letterbox_roundtrip(self):
        img = np.zeros((480, 640, 3), np.uint8)
        boxed, lb = letterbox(img, 640)
        self.assertEqual(boxed.shape, (640, 640, 3))
        self.assertEqual((lb.scale, lb.pad_x, lb.pad_y), (1.0, 0.0, 80.0))
        self.assertEqual(unletterbox((100, 180, 200, 380), lb, 640, 480), (100.0, 100.0, 200.0, 300.0))

    def test_small_image_scaled(self):
        _, lb = letterbox(np.zeros((240, 320, 3), np.uint8), 640)
        self.assertEqual((lb.scale, lb.pad_y), (2.0, 80.0))
        self.assertEqual(unletterbox((200, 280, 400, 680), lb, 320, 240), (100.0, 100.0, 200.0, 240.0))


class ParseTests(unittest.TestCase):
    def setUp(self):
        _, self.lb = letterbox(np.zeros((480, 640, 3), np.uint8), 640)

    def test_yolov8_layout_with_nms_and_class_filter(self):
        n, c = 200, 80   # real exports: N=8400 >> 4+C; the smaller axis is the channel axis
        out = np.zeros((1, 4 + c, n), np.float32)
        def put(i, cx, cy, w, h, cls, s):
            out[0, :4, i] = (cx, cy, w, h)
            out[0, 4 + cls, i] = s
        put(0, 150, 280, 100, 200, 0, 0.9)    # person
        put(1, 152, 282, 100, 200, 0, 0.8)    # duplicate of 0 -> NMS
        put(2, 450, 280, 80, 200, 0, 0.7)     # second person
        put(3, 300, 300, 50, 50, 56, 0.95)    # chair: other class
        put(4, 500, 300, 50, 100, 0, 0.2)     # below threshold
        dets = parse_output(out, self.lb, 640, 480)
        self.assertEqual(len(dets), 2)
        self.assertAlmostEqual(dets[0].score, 0.9, places=5)
        self.assertEqual(dets[0].bbox, (100.0, 100.0, 200.0, 300.0))  # mapped back to original pixels
        transposed = parse_output(out.transpose(0, 2, 1), self.lb, 640, 480)
        self.assertEqual([d.bbox for d in transposed], [d.bbox for d in dets])

    def test_end_to_end_layout(self):
        out = np.array([[[100, 180, 200, 380, 0.85, 0],
                         [300, 300, 340, 340, 0.9, 56],
                         [400, 180, 460, 380, 0.3, 0]]], np.float32)
        dets = parse_output(out, self.lb, 640, 480)
        self.assertEqual([d.bbox for d in dets], [(100.0, 100.0, 200.0, 300.0)])

    def test_box_inside_larger_person_box_dropped(self):
        # Full body plus an extra upper-body box of the same person (IoU ~0.35, NMS keeps both),
        # a second person beside them, and a person half-overlapping the first.
        out = np.array([[[221, 172, 322, 524, 0.86, 0],     # full body
                         [222, 173, 322, 297, 0.66, 0],     # upper body inside it -> dropped
                         [454, 172, 558, 524, 0.80, 0],     # another person
                         [280, 172, 380, 524, 0.70, 0]]],   # overlaps ~42% of its area -> kept
                       np.float32)
        dets = parse_output(out, self.lb, 640, 480)
        self.assertEqual(len(dets), 3)
        self.assertNotIn(0.66, [round(d.score, 2) for d in dets])
        kept_all = parse_output(out, self.lb, 640, 480, max_contained=0.0)
        self.assertEqual(len(kept_all), 4)

    def test_bad_shape(self):
        with self.assertRaises(ValueError):
            parse_output(np.zeros((2, 2, 2, 2)), self.lb, 640, 480)


if __name__ == "__main__":
    unittest.main()
