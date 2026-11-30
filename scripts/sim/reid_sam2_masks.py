"""SAM 2.1 person masks for the re-identification frame set (offline, CPU), for reid_offline_eval.py --masks.

    ~/venvs/vlm/bin/python scripts/sim/reid_sam2_masks.py data/runtime/reid/<run> \
        [--ckpt weights/sam2/sam2.1_hiera_tiny.pt] [--cfg configs/sam2.1/sam2.1_hiera_t.yaml]

For every frame (registration and search) the same YOLO detector as the delivery node finds people; each
person box is the SAM 2 prompt (one mask per box, no ground truth used). Writes
``<run>/sam2/<scene>/<frame>.npz`` (``masks``: N x H x W bool in detection order, ``boxes``, ``scores``) and an
overlay PNG next to it for the demo, plus ``<run>/sam2/timing.csv`` (encoder and per-box decoder ms).
Existing files are skipped, so an interrupted run continues.
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ros2_ws/src/patient_perception"))
from patient_perception.core.detector import OnnxPersonDetector  # noqa: E402

COLORS = [(0, 200, 255), (255, 120, 0), (0, 255, 0), (255, 0, 200), (200, 200, 0), (0, 0, 255)]


def overlay(img, masks, boxes):
    out = img.copy()
    for i, (m, b) in enumerate(zip(masks, boxes)):
        c = np.array(COLORS[i % len(COLORS)], np.uint8)
        out[m] = (0.45 * out[m] + 0.55 * c).astype(np.uint8)
        x1, y1, x2, y2 = (int(v) for v in b)
        cv2.rectangle(out, (x1, y1), (x2, y2), tuple(int(v) for v in c), 2)
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", type=Path)
    ap.add_argument("--detector", type=Path, default=ROOT / "weights/yolo26n.onnx")
    ap.add_argument("--ckpt", type=Path, default=ROOT / "weights/sam2/sam2.1_hiera_tiny.pt")
    ap.add_argument("--cfg", default="configs/sam2.1/sam2.1_hiera_t.yaml")
    ap.add_argument("--threads", type=int, default=8)
    args = ap.parse_args()

    import torch
    from sam2.build_sam import build_sam2
    from sam2.sam2_image_predictor import SAM2ImagePredictor

    torch.set_num_threads(args.threads)
    predictor = SAM2ImagePredictor(build_sam2(args.cfg, str(args.ckpt), device="cpu"))
    det = OnnxPersonDetector(args.detector)
    out_root = args.run / "sam2"
    out_root.mkdir(exist_ok=True)
    timing = open(out_root / "timing.csv", "a", newline="")
    tw = csv.writer(timing)
    recs = [json.loads(line) for line in (args.run / "frames.jsonl").read_text().splitlines() if line.strip()]
    for k, r in enumerate(recs):
        dst = out_root / r["scene"] / f"{r['frame']}.npz"
        if dst.exists():
            continue
        dst.parent.mkdir(parents=True, exist_ok=True)
        img = cv2.imread(str(args.run / r["image"]))
        dets = det.detect(img)
        boxes = np.array([d.bbox for d in dets], np.float32).reshape(-1, 4)
        masks, scores = np.zeros((len(dets),) + img.shape[:2], bool), np.zeros(len(dets), np.float32)
        t0 = time.perf_counter()
        with torch.inference_mode():
            predictor.set_image(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
            t_enc = time.perf_counter() - t0
            for i, b in enumerate(boxes):
                t1 = time.perf_counter()
                m, s, _ = predictor.predict(box=b, multimask_output=False)
                masks[i], scores[i] = m[0] > 0, float(s[0])
                tw.writerow([r["scene"], r["frame"], "decoder", f"{(time.perf_counter() - t1) * 1000:.1f}"])
        tw.writerow([r["scene"], r["frame"], "encoder", f"{t_enc * 1000:.1f}"])
        timing.flush()
        np.savez_compressed(dst, masks=masks, boxes=boxes, scores=scores)
        cv2.imwrite(str(dst.with_suffix(".png")), overlay(img, masks, boxes))
        print(f"[{k + 1}/{len(recs)}] {r['scene']}/{r['frame']}: {len(dets)} people, encoder {t_enc:.2f} s", flush=True)
    timing.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
