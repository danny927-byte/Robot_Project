"""Person re-identification embedding (OSNet ONNX on CPU via OpenCV DNN), ROS-independent.

Used as an alternative appearance feature to the HSV histograms in ``appearance.py``, for the
offline HSV vs OSNet comparison (docs/08). Weights are NOT in Git: ``weights/osnet/`` with the
source URL and sha256 recorded in docs/08.

OpenCV 4.6 cannot run the exported torchreid head as is: the dynamic ``Reshape`` after the
global average pool hands a 4-D blob to ``Gemm`` and the fully-connected layer asserts. So the
network is run up to the last ``GlobalAveragePool`` and the head (Linear -> BatchNorm1d -> ReLU,
torchreid ``OSNet.fc``) is applied here in NumPy with the weights read from the same network.
If the whole network runs (newer OpenCV), its output is used directly.

Score convention: cosine similarity of L2-normalised embeddings, in [-1, 1] (ReLU features are
non-negative, so in practice [0, 1]). It is not an identity probability. Decision rule mirrors
``matching.match_candidates``: MATCH only when best >= min_score and best - second >= min_margin.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import List, Optional, Sequence, Tuple, Union

import cv2
import numpy as np

from .matching import HOLD, MATCH

BBox = Tuple[float, float, float, float]

IMAGENET_MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
IMAGENET_STD = np.array([0.229, 0.224, 0.225], dtype=np.float32)


def preprocess(image_bgr: np.ndarray, bbox: BBox, size: Tuple[int, int] = (128, 256)) -> Optional[np.ndarray]:
    """Crop ``bbox`` (original image pixels), resize to ``size`` (w, h), RGB, ImageNet-normalise, NCHW.

    Returns None for an empty crop.
    """
    h, w = image_bgr.shape[:2]
    x1, y1, x2, y2 = (int(round(v)) for v in bbox)
    x1, y1, x2, y2 = max(0, x1), max(0, y1), min(w, x2), min(h, y2)
    if x2 - x1 < 2 or y2 - y1 < 2:
        return None
    crop = cv2.resize(image_bgr[y1:y2, x1:x2], size, interpolation=cv2.INTER_LINEAR)
    rgb = cv2.cvtColor(crop, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
    rgb = (rgb - IMAGENET_MEAN) / IMAGENET_STD
    return np.ascontiguousarray(rgb.transpose(2, 0, 1)[None])


def l2_normalise(v: np.ndarray) -> np.ndarray:
    v = np.asarray(v, dtype=np.float32).ravel()
    n = float(np.linalg.norm(v))
    return v / n if n > 0 else v


def cosine(a: np.ndarray, b: np.ndarray) -> float:
    return float(np.dot(l2_normalise(a), l2_normalise(b)))


class OnnxReidEmbedder:
    """OSNet (torchreid export) embedder. ``feature``: "fc" (512-d head, torchreid eval output) or "gap"."""

    def __init__(self, model_path: Union[str, Path], feature: str = "fc", input_size: Tuple[int, int] = (128, 256),
                 bn_eps: float = 1e-5) -> None:
        path = Path(model_path)
        if not path.is_file():
            raise FileNotFoundError(f"re-id weights not found: {path} (weights/ is not in Git)")
        if feature not in ("fc", "gap"):
            raise ValueError(f"feature must be 'fc' or 'gap', not {feature!r}")
        self.net = cv2.dnn.readNetFromONNX(str(path))
        self.feature, self.input_size, self.bn_eps = feature, input_size, bn_eps
        self.name = f"osnet-{path.stem}-{feature}"
        names = list(self.net.getLayerNames())
        self._direct = self._runs_whole_net()
        gaps = [n for n in names if "GlobalAveragePool" in n]
        if not gaps:
            raise ValueError("no GlobalAveragePool layer in the re-id network")
        self._gap = gaps[-1]
        tail = names[names.index(self._gap) + 1:]
        gemm = next((n for n in tail if "Gemm" in n or "MatMul" in n), None)
        bn = next((n for n in tail if "BatchNormalization" in n), None)
        self._head = None
        if gemm is not None:
            w, b = self._params(gemm)
            head = {"w": w.reshape(w.shape[0], -1), "b": b.ravel()}
            if bn is not None:
                mean, var, scale, shift = (p.ravel() for p in self._params(bn))
                head.update(mean=mean, var=var, scale=scale, shift=shift)
            head["relu"] = any("Relu" in n for n in tail[tail.index(gemm):])
            self._head = head
        if feature == "fc" and self._head is None and not self._direct:
            raise ValueError("network has no fc head; use feature='gap'")

    def _params(self, layer: str) -> List[np.ndarray]:
        lid, out, i = self.net.getLayerId(layer), [], 0
        while True:
            try:
                out.append(np.asarray(self.net.getParam(lid, i), dtype=np.float32))
            except cv2.error:
                return out
            i += 1

    def _runs_whole_net(self) -> bool:
        w, h = self.input_size
        try:
            self.net.setInput(np.zeros((1, 3, h, w), np.float32))
            self.net.forward()
            return True
        except cv2.error:
            return False

    def _apply_head(self, g: np.ndarray) -> np.ndarray:
        hd = self._head
        y = hd["w"] @ g + hd["b"]
        if "mean" in hd:
            y = (y - hd["mean"]) / np.sqrt(hd["var"] + self.bn_eps) * hd["scale"] + hd["shift"]
        return np.maximum(y, 0.0) if hd["relu"] else y

    def embed(self, image_bgr: np.ndarray, bbox: BBox) -> Optional[np.ndarray]:
        blob = preprocess(image_bgr, bbox, self.input_size)
        if blob is None:
            return None
        self.net.setInput(blob)
        if self.feature == "fc" and self._direct:
            return l2_normalise(self.net.forward())
        g = np.asarray(self.net.forward(self._gap), dtype=np.float32).ravel()
        return l2_normalise(g if self.feature == "gap" else self._apply_head(g))


@dataclass
class EmbeddingMatch:
    decision: str                                  # MATCH or HOLD
    reason: str
    best_id: Optional[str] = None
    best_score: Optional[float] = None
    second_score: Optional[float] = None
    margin: Optional[float] = None
    ranked: List[Tuple[str, float]] = field(default_factory=list)


def match_embeddings(reference: Optional[np.ndarray], candidates: Sequence[Tuple[str, Optional[np.ndarray]]],
                     min_score: float, min_margin: float, hold_on_unobservable: bool = True) -> EmbeddingMatch:
    """Same decision structure as ``matching.match_candidates`` with cosine scores.

    ``candidates`` are (observation_id, embedding or None). observation_id is a per-frame handle only.
    """
    if not candidates:
        return EmbeddingMatch(HOLD, "no_candidates")
    if reference is None:
        return EmbeddingMatch(HOLD, "reference_invalid")
    ranked = sorted(((cid, cosine(reference, e)) for cid, e in candidates if e is not None),
                    key=lambda t: (-t[1], t[0]))
    unobservable = any(e is None for _, e in candidates)
    res = EmbeddingMatch(HOLD, "", ranked=ranked)
    if not ranked:
        res.reason = "no_comparable_candidates"
        return res
    res.best_id, res.best_score = ranked[0]
    if len(ranked) > 1:
        res.second_score = ranked[1][1]
        res.margin = res.best_score - res.second_score
    if unobservable and hold_on_unobservable:
        res.reason = "unobservable_candidate"
    elif res.best_score < min_score:
        res.reason = "below_min_score"
    elif res.margin is not None and res.margin < min_margin:
        res.reason = "ambiguous"
    else:
        res.decision, res.reason = MATCH, "ok"
    return res
