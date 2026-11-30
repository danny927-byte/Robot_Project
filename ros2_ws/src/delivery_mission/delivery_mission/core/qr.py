"""QR encode/decode with OpenCV only (no pyzbar/ZBar dependency).

``encode_qr`` makes the textures placed in the Gazebo world and the test
images. ``decode_qr`` reads a camera frame (bgr8 or mono8). Rendered Gazebo
frames (640x480, ogre, software rendering) decoded at the reception and
pharmacy poses on 2026-11-20. When OpenCV's QRCodeDetector fails, cropped/enlarged codes and
then WeChatQRCode (opencv contrib, part of Ubuntu's python3-opencv) are tried (docs/08).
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
    if not texts:
        # OpenCV 4.6 can locate a code yet fail to decode it in the full frame (TurtleBot 4 OAK-D tilted
        # up 0.25 rad in the lobby world, 800x600, 2026-11-28). Decoding a crop around each located
        # code, enlarged 2x, reads it.
        texts = _decode_located_crops(gray)
    if not texts:
        # At ~3-4 px/module the rendered modules alias with the pixel grid and QRCodeDetector reads
        # roughly half the frames, depending on sub-pixel placement (TurtleBot 4 camera tilt changes,
        # 2026-11-30). WeChatQRCode (opencv contrib, ZXing-style binarizer) reads them.
        texts = _decode_wechat(gray)
    return texts


_WECHAT = None


def _decode_wechat(gray: np.ndarray) -> List[str]:
    """WeChatQRCode without its CNN models (no model files needed). Empty if contrib is missing."""
    global _WECHAT
    if _WECHAT is None:
        factory = getattr(cv2, "wechat_qrcode_WeChatQRCode", None)
        if factory is None:
            _WECHAT = False
        else:
            try:
                _WECHAT = factory()
            except cv2.error:
                _WECHAT = False
    if _WECHAT is False:
        return []
    try:
        decoded, _points = _WECHAT.detectAndDecode(gray)
    except cv2.error:
        return []
    return list(dict.fromkeys(t for t in decoded if t))


def _decode_located_crops(gray: np.ndarray) -> List[str]:
    detector = cv2.QRCodeDetector()
    try:
        ok, points = detector.detectMulti(gray)
        if not ok or points is None:  # detectMulti missed the lobby code that detect() finds
            ok, points = detector.detect(gray)
    except cv2.error:
        return []
    if not ok or points is None:
        return []
    h, w = gray.shape[:2]
    texts: List[str] = []
    for quad in np.asarray(points, dtype=np.float32).reshape(-1, 4, 2):
        (x0, y0), (x1, y1) = quad.min(axis=0), quad.max(axis=0)
        margin = 0.25 * max(x1 - x0, y1 - y0)
        xa, ya = max(0, int(x0 - margin)), max(0, int(y0 - margin))
        xb, yb = min(w, int(np.ceil(x1 + margin))), min(h, int(np.ceil(y1 + margin)))
        if xb - xa < 8 or yb - ya < 8:
            continue
        crop = cv2.resize(gray[ya:yb, xa:xb], None, fx=2, fy=2, interpolation=cv2.INTER_LINEAR)
        texts.extend(_decode_gray(crop))
    return list(dict.fromkeys(texts))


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
