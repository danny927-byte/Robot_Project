#!/usr/bin/env python3
"""정면·측면 재관찰 장면의 외형 비교 (ROS 없음).

    python3 scripts/sim/reobserve_compare.py results/reobserve/<시각> [--weights weights/yolo26n.onnx]

reobserve_capture.sh 가 저장한 register/front/side 의 rgb.png 를 읽는다.
register 에서 사람 1명을 기준 특징으로 등록하고, front/side 에서 후보마다
YOLO 신뢰도, 상·하의 점수와 visible_fraction, 가중 점수, 1·2위 차이와
MATCH/HOLD(patient_perception.core.match_candidates)를 계산한다.
설정은 patient_perception/config/appearance_features.yaml 그대로 쓴다(바꾸지 않는다).

출력(같은 폴더): results.json, results.csv, <view>/annotated.png, <view>/lower_<i>.png
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path
from typing import Dict, List, Sequence

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ros2_ws/src/patient_perception"))
from patient_perception.core import (  # noqa: E402
    Candidate, FeatureConfig, MatchConfig, extract_appearance, load_config, match_candidates,
)
from patient_perception.core.detector import Detection, OnnxPersonDetector  # noqa: E402

DEFAULT_CONFIG = ROOT / "ros2_ws/src/patient_perception/config/appearance_features.yaml"
DEFAULT_WEIGHTS = ROOT / "weights/yolo26n.onnx"
VIEWS = ("front", "side")


class RegistrationError(RuntimeError):
    pass


def register_reference(image: np.ndarray, dets: Sequence[Detection], feature_cfg: FeatureConfig):
    """Reference appearance from a registration frame that must contain exactly one person."""
    if len(dets) != 1:
        raise RegistrationError(f"registration frame needs exactly 1 person, got {len(dets)}")
    ref = extract_appearance(image, dets[0].bbox, feature_cfg)
    if not ref.valid:
        raise RegistrationError("reference appearance invalid: "
                                + ", ".join(f"{p}={f.reason}" for p, f in ref.parts.items()))
    return ref


def _r(v, n=3):
    return None if v is None else round(float(v), n)


def evaluate_view(image: np.ndarray, dets: Sequence[Detection], reference, feature_cfg: FeatureConfig,
                  match_cfg: MatchConfig) -> Dict:
    """Candidate table and MATCH/HOLD for one observation frame.

    Candidate ``i`` is the i-th detection (sorted by YOLO score); it is a per-frame handle only.
    """
    candidates = [Candidate(observation_id=str(i), appearance=extract_appearance(image, d.bbox, feature_cfg),
                            bbox=d.bbox, detection_score=d.score) for i, d in enumerate(dets)]
    result = match_candidates(reference, candidates, match_cfg)
    comparisons = {c.observation_id: cmp for c, cmp in result.ranked + result.unobservable}
    rank = {c.observation_id: k + 1 for k, (c, _) in enumerate(result.ranked)}
    rows: List[Dict] = []
    for cand in candidates:
        cmp, parts = comparisons[cand.observation_id], cand.appearance.parts
        rows.append({
            "index": int(cand.observation_id),
            "rank": rank.get(cand.observation_id),
            "yolo_score": _r(cand.detection_score),
            "bbox": [round(v, 1) for v in cand.bbox],
            "centre_x": round((cand.bbox[0] + cand.bbox[2]) / 2, 1),
            "upper_score": _r(cmp.part_scores.get("upper")),
            "lower_score": _r(cmp.part_scores.get("lower")),
            "upper_visible_fraction": _r(parts["upper"].visible_fraction),
            "lower_visible_fraction": _r(parts["lower"].visible_fraction),
            "upper_reason": parts["upper"].reason,
            "lower_reason": parts["lower"].reason,
            "lower_roi": list(parts["lower"].roi) if parts["lower"].roi is not None else None,
            "lower_chroma_fraction": _r(parts["lower"].chroma_fraction),
            "lower_v_mean": _r(parts["lower"].v_mean, 1),
            "weighted_score": _r(cmp.score),
        })
    return {
        "decision": result.decision.upper(),
        "reason": result.reason,
        "best_index": int(result.best.observation_id) if result.best is not None else None,
        "best_score": _r(result.best_score),
        "second_score": _r(result.second_score),
        "margin": _r(result.margin),
        "candidates": rows,
    }


def _annotate(image: np.ndarray, view: Dict) -> np.ndarray:
    out = image.copy()
    for row in view["candidates"]:
        x1, y1, x2, y2 = (int(round(v)) for v in row["bbox"])
        best = row["index"] == view["best_index"]
        cv2.rectangle(out, (x1, y1), (x2, y2), (0, 200, 0) if best else (0, 160, 255), 2)
        if row["lower_roi"]:
            a, b, c, d = row["lower_roi"]
            cv2.rectangle(out, (a, b), (c, d), (255, 0, 255), 1)
        label = f"#{row['index']} s={row['weighted_score']} U={row['upper_score']} L={row['lower_score']}"
        cv2.putText(out, label, (x1, max(12, y1 - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 2)
        cv2.putText(out, label, (x1, max(12, y1 - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
    head = f"{view['decision']} ({view['reason']}) margin={view['margin']}"
    cv2.putText(out, head, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3)
    cv2.putText(out, head, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("frames", type=Path, help="reobserve_capture.sh output folder")
    ap.add_argument("--weights", type=Path, default=DEFAULT_WEIGHTS)
    ap.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    args = ap.parse_args(argv)
    feature_cfg, match_cfg = load_config(args.config)
    detector = OnnxPersonDetector(args.weights)

    def load(view):
        img = cv2.imread(str(args.frames / view / "rgb.png"))
        if img is None:
            raise FileNotFoundError(args.frames / view / "rgb.png")
        return img

    reg_img = load("register")
    reg_dets = detector.detect(reg_img)
    report = {"weights": args.weights.name, "feature_version": feature_cfg.version,
              "min_score": match_cfg.min_score, "min_margin": match_cfg.min_margin,
              "weights_upper_lower": [match_cfg.weights.get("upper"), match_cfg.weights.get("lower")],
              "register": {"detections": [{"bbox": [round(v, 1) for v in d.bbox], "yolo_score": _r(d.score)}
                                          for d in reg_dets]}}
    try:
        reference = register_reference(reg_img, reg_dets, feature_cfg)
    except RegistrationError as exc:
        report["register"]["error"] = str(exc)
        (args.frames / "results.json").write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n")
        print(f"registration failed: {exc}", file=sys.stderr)
        return 1
    report["register"]["parts"] = {p: {"reason": f.reason, "visible_fraction": _r(f.visible_fraction),
                                       "chroma_fraction": _r(f.chroma_fraction), "v_mean": _r(f.v_mean, 1)}
                                   for p, f in reference.parts.items()}
    lower = reference.parts["lower"].roi
    if lower:
        cv2.imwrite(str(args.frames / "register" / "lower_ref.png"), reg_img[lower[1]:lower[3], lower[0]:lower[2]])
    cv2.imwrite(str(args.frames / "register" / "annotated.png"), _annotate(reg_img, {
        "decision": "REGISTER", "reason": "ok", "margin": None, "best_index": 0,
        "candidates": [{"index": 0, "bbox": reg_dets[0].bbox, "lower_roi": lower,
                        "weighted_score": 1.0, "upper_score": None, "lower_score": None}]}))

    with open(args.frames / "results.csv", "w", newline="") as fh:
        writer = None
        for view in VIEWS:
            img = load(view)
            result = evaluate_view(img, detector.detect(img), reference, feature_cfg, match_cfg)
            report[view] = result
            cv2.imwrite(str(args.frames / view / "annotated.png"), _annotate(img, result))
            for row in result["candidates"]:
                if row["lower_roi"]:
                    a, b, c, d = row["lower_roi"]
                    cv2.imwrite(str(args.frames / view / f"lower_{row['index']}.png"), img[b:d, a:c])
                flat = {"view": view, "decision": result["decision"], "reason": result["reason"],
                        "margin": result["margin"], **{k: v for k, v in row.items()}}
                if writer is None:
                    writer = csv.DictWriter(fh, fieldnames=list(flat))
                    writer.writeheader()
                writer.writerow(flat)
            print(f"{view}: {result['decision']} ({result['reason']}) best=#{result['best_index']} "
                  f"score={result['best_score']} second={result['second_score']} margin={result['margin']}")
            for row in result["candidates"]:
                print(f"  #{row['index']} x={row['centre_x']} yolo={row['yolo_score']} "
                      f"U={row['upper_score']}(vf {row['upper_visible_fraction']}) "
                      f"L={row['lower_score']}(vf {row['lower_visible_fraction']}, {row['lower_reason']}) "
                      f"w={row['weighted_score']}")
    (args.frames / "results.json").write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
