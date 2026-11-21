"""QR encode/decode with OpenCV only (no pyzbar/ZBar dependency).

``encode_qr`` makes the textures placed in the Gazebo world and the test
images. ``decode_qr`` reads a camera frame (bgr8 or mono8). Rendered Gazebo
frames (640x480, ogre, software rendering) decoded at the reception and
pharmacy poses on 2026-11-20; other distances/angles are untested (docs/08).
"""
from __future__ import annotations

from typing import List

import cv2
import numpy as np


def encode_qr(text: str, module_px: int = 8, border_modules: int = 4) -> np.ndarray:
    """Return a mono8 QR image (black modules on white, with a quiet zone)."""
    if module_px < 1 or border_modules < 0:
        raise ValueError("module_px >= 1 and border_modules >= 0 required")
    encoder = cv2.QRCodeEncoder.create()
    code = encoder.encode(text)  # 1 px per module, 0 = black, 255 = white
    if code is None or code.size == 0:
        raise ValueError("QR encoding failed")
    if code.ndim == 3:
        code = cv2.cvtColor(code, cv2.COLOR_BGR2GRAY)
    # Some OpenCV builds already add a quiet zone; strip it so the size is predictable.
    dark = np.argwhere(code < 128)
    (y0, x0), (y1, x1) = dark.min(axis=0), dark.max(axis=0)
    code = code[y0:y1 + 1, x0:x1 + 1]
    code = cv2.copyMakeBorder(code, border_modules, border_modules, border_modules, border_modules,
                              cv2.BORDER_CONSTANT, value=255)
    return cv2.resize(code, None, fx=module_px, fy=module_px, interpolation=cv2.INTER_NEAREST)


def decode_qr(image: np.ndarray) -> List[str]:
    """Decode every readable QR code in the image. Unreadable codes are skipped."""
    if image is None or not isinstance(image, np.ndarray) or image.size == 0:
        return []
    gray = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    texts = _decode_gray(gray)
    if not texts:
        # OpenCV 4.6 sometimes detects but fails to decode a code that fills the frame or
        # touches its edge (e.g. 140-char payload at 6-7 px/module). A white margin fixes it.
        pad = max(16, min(gray.shape[:2]) // 10)
        texts = _decode_gray(cv2.copyMakeBorder(gray, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=255))
    return texts


def _decode_gray(gray: np.ndarray) -> List[str]:
    detector = cv2.QRCodeDetector()
    texts: List[str] = []
    try:
        ok, decoded, _points, _ = detector.detectAndDecodeMulti(gray)
        if ok:
            texts.extend(t for t in decoded if t)
    except cv2.error:
        pass
    if not texts:
        text, _points, _ = detector.detectAndDecode(gray)
        if text:
            texts.append(text)
    # Keep order, drop duplicates.
    return list(dict.fromkeys(texts))
