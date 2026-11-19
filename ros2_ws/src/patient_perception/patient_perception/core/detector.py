"""Person detection pre/post-processing (ROS-independent).

The detector itself is a pretrained YOLO exported to ONNX and run with
OpenCV DNN on CPU (docs/08 model choice). Weights are NOT in Git: put them
under ``weights/`` and record the source URL/version in docs/08.

Supported ONNX output layouts:

* ``(1, 4 + C, N)`` or ``(1, N, 4 + C)``: YOLOv8/YOLO11 style, boxes as
  (cx, cy, w, h) in network-input pixels plus per-class scores; NMS here.
* ``(1, N, 6)``: end-to-end (NMS-free, e.g. YOLO26 export) rows
  (x1, y1, x2, y2, score, class).

Boxes are mapped back from the letterboxed network input to ORIGINAL image
pixels before anything else uses them (docs/07 5.7).
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional, Tuple, Union

import cv2
import numpy as np

PERSON_CLASS = 0  # COCO


@dataclass(frozen=True)
class Letterbox:
    scale: float
    pad_x: float
    pad_y: float
    size: int


@dataclass(frozen=True)
class Detection:
    bbox: Tuple[float, float, float, float]   # x1, y1, x2, y2 in original image pixels
    score: float
    class_id: int = PERSON_CLASS


def letterbox(image: np.ndarray, size: int = 640, fill: int = 114) -> Tuple[np.ndarray, Letterbox]:
    h, w = image.shape[:2]
    scale = min(size / w, size / h)
    nw, nh = int(round(w * scale)), int(round(h * scale))
    pad_x, pad_y = (size - nw) / 2.0, (size - nh) / 2.0
    resized = cv2.resize(image, (nw, nh), interpolation=cv2.INTER_LINEAR)
    top, left = int(round(pad_y - 0.1)), int(round(pad_x - 0.1))
    out = cv2.copyMakeBorder(resized, top, size - nh - top, left, size - nw - left,
                             cv2.BORDER_CONSTANT, value=(fill, fill, fill))
    return out, Letterbox(scale, float(left), float(top), size)


def unletterbox(box: Tuple[float, float, float, float], lb: Letterbox, width: int, height: int
                ) -> Tuple[float, float, float, float]:
    x1, y1, x2, y2 = box
    x1, x2 = (x1 - lb.pad_x) / lb.scale, (x2 - lb.pad_x) / lb.scale
    y1, y2 = (y1 - lb.pad_y) / lb.scale, (y2 - lb.pad_y) / lb.scale
    clip = lambda v, hi: float(min(max(v, 0.0), float(hi)))  # noqa: E731
    return clip(x1, width), clip(y1, height), clip(x2, width), clip(y2, height)


def parse_output(output: np.ndarray, lb: Letterbox, width: int, height: int,
                 conf_threshold: float = 0.4, nms_iou: float = 0.5,
                 class_id: int = PERSON_CLASS, min_box_px: float = 8.0) -> List[Detection]:
    out = np.asarray(output, dtype=np.float32)
    if out.ndim == 3:
        out = out[0]
    if out.ndim != 2:
        raise ValueError(f"unexpected output shape {output.shape}")

    if out.shape[1] == 6 and out.shape[0] != 6:          # end-to-end rows
        rows = out[(out[:, 5].round() == class_id) & (out[:, 4] >= conf_threshold)]
        boxes = [tuple(float(v) for v in r[:4]) for r in rows]
        scores = [float(r[4]) for r in rows]
        keep = list(range(len(boxes)))
    else:
        if out.shape[0] < out.shape[1]:                  # (4+C, N) -> (N, 4+C); assumes N > 4+C (8400 vs 84)
            out = out.T
        if out.shape[1] < 5 + class_id:
            raise ValueError(f"output has no class {class_id}: shape {out.shape}")
        scores_all = out[:, 4 + class_id]
        sel = out[scores_all >= conf_threshold]
        boxes, scores = [], []
        for r in sel:
            cx, cy, w, h = (float(v) for v in r[:4])
            boxes.append((cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2))
            scores.append(float(r[4 + class_id]))
        xywh = [[b[0], b[1], b[2] - b[0], b[3] - b[1]] for b in boxes]
        keep = list(np.asarray(cv2.dnn.NMSBoxes(xywh, scores, conf_threshold, nms_iou)).reshape(-1)) if boxes else []

    dets = []
    for i in keep:
        box = unletterbox(boxes[i], lb, width, height)
        if box[2] - box[0] < min_box_px or box[3] - box[1] < min_box_px:
            continue
        dets.append(Detection(box, scores[i], class_id))
    dets.sort(key=lambda d: -d.score)
    return dets


class OnnxPersonDetector:
    """CPU person detector via OpenCV DNN. Not verified with real weights yet."""

    def __init__(self, model_path: Union[str, Path], input_size: int = 640,
                 conf_threshold: float = 0.4, nms_iou: float = 0.5) -> None:
        path = Path(model_path)
        if not path.is_file():
            raise FileNotFoundError(f"detector weights not found: {path} (weights/ is not in Git)")
        self.net = cv2.dnn.readNetFromONNX(str(path))
        self.input_size, self.conf, self.iou = input_size, conf_threshold, nms_iou

    def detect(self, image_bgr: np.ndarray) -> List[Detection]:
        h, w = image_bgr.shape[:2]
        boxed, lb = letterbox(image_bgr, self.input_size)
        blob = cv2.dnn.blobFromImage(boxed, 1 / 255.0, (self.input_size, self.input_size), swapRB=True)
        self.net.setInput(blob)
        output = self.net.forward()
        return parse_output(output, lb, w, h, self.conf, self.iou)


def detections_or_none(detector: Optional[OnnxPersonDetector], image_bgr: np.ndarray) -> List[Detection]:
    return detector.detect(image_bgr) if detector is not None else []
