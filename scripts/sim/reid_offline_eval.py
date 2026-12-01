"""HSV vs OSNet (vs 둘의 결합) 외형 재식별 오프라인 채점 (docs/08).

capture_reid_frames.py가 저장한 프레임으로, 배송 노드와 같은 탐지기(YOLO ONNX)와 같은 판정 구조
(최고 점수 ≥ min_score, 1·2위 차이 ≥ min_margin이면 MATCH, 아니면 HOLD)로 방법별 결과를 낸다.

    python3 scripts/sim/reid_offline_eval.py data/runtime/reid/<이름> \
        [--detector weights/yolo26n.onnx] [--reid weights/osnet/osnet_x0_25_msmt17.onnx] [--dev s0_baseline,s1_same_top]

- 참조 외형: 접수 프레임(register/r0)의 사람 1명. 재탐색 프레임마다 검출된 모든 사람이 후보다.
- 정답: 레이아웃상 사람 위치를 카메라에 투영한 열(u)과 검출 박스 중심을 맞춰 붙인다(채점 전용).
  두 사람이 한 박스에 겹쳐 구분할 수 없으면 그 검출은 ambiguous로 표시하고, 그 프레임은 채점에서 뺀다.
- HSV는 배포 설정(config/appearance_features.yaml) 그대로다. OSNet과 결합(fused)의 임계값은 --dev 장면에서만
  고르고(개발 장면에서 오인계 0을 지키며 정답 MATCH 최대), 나머지 장면(시험)에 그대로 적용한다.
- 결과: <run>/eval/frames.csv(프레임·방법별), <run>/eval/summary.md, summary.json
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import time
from collections import defaultdict
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ros2_ws/src/patient_perception"))
from patient_perception.core import Candidate, extract_appearance, load_config, match_candidates  # noqa: E402
from patient_perception.core.detector import OnnxPersonDetector  # noqa: E402
from patient_perception.core.reid import OnnxReidEmbedder, cosine, match_embeddings  # noqa: E402

MATCH, HOLD = "match", "hold"
TUNED = ("hsv_tuned", "hsv_minpart", "osnet", "fused")
METHODS = ("hsv",) + TUNED


def label_detections(dets, people, edge_px=15.0):
    """Ground-truth entity per detection from projected person columns; 'ambiguous' / 'unknown' otherwise.

    A person matches a box when its projected centre column lies inside the box widened by ``edge_px``
    (a person cut at the image edge has its centre outside the image). Several people inside one box:
    the one nearest the box centre wins if clearly nearer (by a quarter of the box width), else ambiguous.
    """
    labels = []
    for d in dets:
        x1, _, x2, _ = d.bbox
        uc, w = (x1 + x2) / 2, x2 - x1
        near = sorted((abs(p["u"] - uc), p["entity"]) for p in people
                      if p["u"] is not None and x1 - edge_px <= p["u"] <= x2 + edge_px)
        if not near:
            labels.append("unknown")
        elif len(near) == 1 or near[1][0] - near[0][0] > 0.25 * w:
            labels.append(near[0][1])
        else:
            labels.append("ambiguous")
    return labels


def decide(ranked, min_score, min_margin):
    """ranked: [(label, score)] best first -> (decision, chosen label, best, margin)."""
    if not ranked:
        return HOLD, None, None, None
    best = ranked[0][1]
    margin = best - ranked[1][1] if len(ranked) > 1 else None
    ok = best >= min_score and (margin is None or margin >= min_margin)
    return (MATCH if ok else HOLD), ranked[0][0], best, margin


def outcome(decision, chosen, target_visible, target="patient_a"):
    if decision == MATCH:
        return "correct_match" if chosen == target else "wrong_match"
    return "hold_target_visible" if target_visible else "hold_target_absent"


def auc(pos, neg):
    if not pos or not neg:
        return None
    wins = sum((p > n) + 0.5 * (p == n) for p in pos for n in neg)
    return wins / (len(pos) * len(neg))


def wilson(k, n, z=1.96):
    if n == 0:
        return None
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return max(0.0, c - h), min(1.0, c + h)


def tune(rows, method):
    """Grid search on dev rows: zero wrong MATCH first, then most correct MATCH, then larger thresholds."""
    best = None
    for s in np.arange(0.30, 0.99, 0.01):
        for m in np.arange(0.0, 0.31, 0.01):
            wrong = correct = 0
            for r in rows:
                dec, ch, _, _ = decide(r["ranked"][method], s, m)
                if dec == MATCH:
                    correct += ch == "patient_a"
                    wrong += ch != "patient_a"
            key = (-wrong, correct, s, m)
            if best is None or key > best[0]:
                best = (key, float(round(s, 2)), float(round(m, 2)))
    return best[1], best[2]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", type=Path)
    ap.add_argument("--detector", type=Path, default=ROOT / "weights/yolo26n.onnx")
    ap.add_argument("--reid", type=Path, default=ROOT / "weights/osnet/osnet_x0_25_msmt17.onnx")
    ap.add_argument("--features", type=Path, default=ROOT / "ros2_ws/src/patient_perception/config/appearance_features.yaml")
    ap.add_argument("--dev", default="s0_baseline,s1_same_top", help="scenes for picking thresholds; on a held-out set use fixed rules via --extra-match instead")
    ap.add_argument("--fuse-w", type=float, default=0.5, help="fused = w * osnet + (1 - w) * hsv")
    ap.add_argument("--threads", type=int, default=4)
    ap.add_argument("--masks", type=Path, help="reid_sam2_masks.py output (<run>/sam2): adds hsv_sam2, the shipped "
                    "HSV rule on pixels inside each person's SAM 2 mask only")
    ap.add_argument("--extra-match", action="append", default=[], metavar="NAME=YAML",
                    help="another HSV decision rule: the `matching:` section of YAML (features unchanged), "
                         "run through the same match_candidates as the node. Repeatable.")
    args = ap.parse_args()
    cv2.setNumThreads(args.threads)
    dev = set(args.dev.split(","))

    fcfg, mcfg = load_config(args.features)
    extra = {}
    for item in args.extra_match:
        name, path = item.split("=", 1)
        efcfg, extra[f"hsv:{name}"] = load_config(path)
        if efcfg.version != fcfg.version:
            raise SystemExit(f"{path}: feature settings differ from {args.features}; only `matching:` may change")
    global METHODS
    global TUNED
    if args.masks:
        TUNED = TUNED[:1] + ("hsv_sam2_tuned",) + TUNED[1:]
    sam_extra = {k.replace("hsv:", "hsv_sam2:"): c for k, c in extra.items()} if args.masks else {}
    METHODS = ("hsv",) + (("hsv_sam2",) if args.masks else ()) + tuple(extra) + tuple(sam_extra) + TUNED

    def sam_masks(rec, dets):
        """Exclusion masks (non-zero = not this person) from the SAM 2 cache; boxes must match the detections."""
        z = np.load(args.masks / rec["scene"] / f"{rec['frame']}.npz")
        if len(z["boxes"]) == len(dets) == 0:
            return []
        if len(z["boxes"]) != len(dets) or not np.allclose(z["boxes"], [d.bbox for d in dets], atol=1.0):
            raise SystemExit(f"SAM 2 cache boxes differ from detections: {rec['scene']}/{rec['frame']}")
        return [(~m).astype(np.uint8) for m in z["masks"]]
    det = OnnxPersonDetector(args.detector)
    emb = OnnxReidEmbedder(args.reid)
    recs = [json.loads(line) for line in (args.run / "frames.jsonl").read_text().splitlines() if line.strip()]
    reg = next(r for r in recs if r["scene"] == "register" and r["frame"] == "r0")
    img = cv2.imread(str(args.run / reg["image"]))
    rdets = det.detect(img)
    if len(rdets) != 1:
        raise SystemExit(f"registration frame has {len(rdets)} people")
    ref_hsv = extract_appearance(img, rdets[0].bbox, fcfg)
    ref_sam = extract_appearance(img, rdets[0].bbox, fcfg, occlusion_mask=sam_masks(reg, rdets)[0]) if args.masks else None
    ref_emb = emb.embed(img, rdets[0].bbox)

    rows, skipped = [], defaultdict(int)
    timing = defaultdict(list)
    for r in recs:
        if r["role"] != "search":
            continue
        img = cv2.imread(str(args.run / r["image"]))
        t0 = time.perf_counter()
        dets = det.detect(img)
        timing["detect"].append(time.perf_counter() - t0)
        labels = label_detections(dets, r["people"])
        if "ambiguous" in labels:
            skipped["ambiguous_label"] += 1
            continue
        t0 = time.perf_counter()
        apps = [extract_appearance(img, d.bbox, fcfg) for d in dets]
        timing["hsv_feature"].append(time.perf_counter() - t0)
        t0 = time.perf_counter()
        embs = [emb.embed(img, d.bbox) for d in dets]
        timing["osnet_feature"].append(time.perf_counter() - t0)

        cands = [Candidate(str(i), a, d.bbox) for i, (a, d) in enumerate(zip(apps, dets))]
        hres = match_candidates(ref_hsv, cands, mcfg)
        model_of = {p["entity"]: p["model"] for p in r["people"]}
        parts = {labels[int(c.observation_id)]: cmp.part_scores for c, cmp in hres.ranked + hres.unobservable}
        hsvlike = {}
        variants = [("hsv", mcfg, ref_hsv, cands)] + [(k, c, ref_hsv, cands) for k, c in extra.items()]
        if args.masks:
            t0 = time.perf_counter()
            sam_c = [Candidate(str(i), extract_appearance(img, d.bbox, fcfg, occlusion_mask=m), d.bbox)
                     for i, (d, m) in enumerate(zip(dets, sam_masks(r, dets)))]
            timing["hsv_sam2_feature"].append(time.perf_counter() - t0)
            variants.append(("hsv_sam2", mcfg, ref_sam, sam_c))
            variants += [(k, c, ref_sam, sam_c) for k, c in sam_extra.items()]
        parts_by = {}
        for name, cfg, ref_x, cands_x in variants:
            res = match_candidates(ref_x, cands_x, cfg)
            parts_by[name] = {labels[int(c.observation_id)]: cmp.part_scores for c, cmp in res.ranked + res.unobservable}
            hsvlike[name] = (res.decision, labels[int(res.best.observation_id)] if res.best else None, res.best_score,
                             res.margin, res.reason, [(labels[int(c.observation_id)], cmp.score) for c, cmp in res.ranked])
        hsv_score = {c.observation_id: cmp.score for c, cmp in hres.ranked}
        os_score = {str(i): (cosine(ref_emb, e) if e is not None else None) for i, e in enumerate(embs)}
        ranked = {}
        for name, scores in (("osnet", os_score),
                             ("fused", {k: (args.fuse_w * os_score[k] + (1 - args.fuse_w) * hsv_score[k])
                                        if os_score.get(k) is not None and hsv_score.get(k) is not None else None
                                        for k in os_score})):
            ranked[name] = sorted(((labels[int(k)], v) for k, v in scores.items() if v is not None), key=lambda t: -t[1])
        ranked["hsv_rank"] = [(labels[int(c.observation_id)], cmp.score) for c, cmp in hres.ranked]
        ranked["hsv_tuned"] = ranked["hsv_rank"]           # same scores, thresholds picked on the dev scenes
        if "hsv_sam2" in hsvlike:
            ranked["hsv_sam2_tuned"] = hsvlike["hsv_sam2"][5]
        # Same HSV features, stricter rule: the weaker of upper/lower decides (same top, other trousers -> low).
        ranked["hsv_minpart"] = sorted(((labels[int(c.observation_id)], min(cmp.part_scores.values()))
                                        for c, cmp in hres.ranked if len(cmp.part_scores) == 2), key=lambda t: -t[1])
        rows.append({
            "scene": r["scene"], "frame": r["frame"], "split": "dev" if r["scene"] in dev else "test",
            "n_det": len(dets), "labels": labels, "target_visible": "patient_a" in labels,
            "hsvlike": hsvlike, "model_of": model_of, "parts": parts, "parts_by": parts_by,
            "ranked": ranked,
        })

    dev_rows = [r for r in rows if r["split"] == "dev"]
    th = {"hsv": (mcfg.min_score, mcfg.min_margin)}
    th.update({k: (c.min_score, c.min_margin) for k, c in list(extra.items()) + list(sam_extra.items())})
    for m in TUNED:
        th[m] = tune(dev_rows, m)
    # Ceiling: thresholds picked on the test scenes themselves, twin scene excluded (identical clothes
    # cannot be told apart by appearance). Shows separability, not a deployable setting.
    oracle_rows = [r for r in rows if r["split"] == "test" and "twin" not in r["scene"]]
    oracle = {}
    for m in ("hsv_rank",) + tuple(t for t in TUNED if t != "hsv_tuned"):
        s_, g_ = tune(oracle_rows, m)
        ok = sum(decide(r["ranked"][m], s_, g_)[:2] == (MATCH, "patient_a") for r in oracle_rows)
        bad = sum(decide(r["ranked"][m], s_, g_)[0] == MATCH and decide(r["ranked"][m], s_, g_)[1] != "patient_a"
                  for r in oracle_rows)
        oracle["hsv" if m == "hsv_rank" else m] = (s_, g_, ok, bad, sum(r["target_visible"] for r in oracle_rows))

    out = args.run / "eval"
    out.mkdir(exist_ok=True)
    agg = defaultdict(lambda: defaultdict(int))
    wrong_by = defaultdict(int)
    scores = defaultdict(lambda: {"pos": [], "neg": []})
    with open(out / "frames.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["scene", "split", "frame", "n_det", "labels", "target_visible", "method", "decision", "reason",
                    "chosen", "chosen_model", "chosen_upper", "chosen_lower", "best", "margin", "outcome", "rank1"])
        for r in rows:
            for m in METHODS:
                if m in r["hsvlike"]:
                    dec, ch, best, margin, reason, rk = r["hsvlike"][m]
                else:
                    rk = r["ranked"][m]
                    dec, ch, best, margin = decide(rk, *th[m])
                    reason = ""
                oc = outcome(dec, ch, r["target_visible"])
                model = "target" if ch == "patient_a" else r["model_of"].get(ch, ch or "")
                ps = r["parts_by"].get(m, r["parts"]).get(ch, {}) if ch else {}   # HSV parts of the chosen one
                if oc == "wrong_match":
                    wrong_by[(m, model, "visible" if r["target_visible"] else "absent")] += 1
                rank1 = (rk[0][0] == "patient_a") if (rk and r["target_visible"]) else None
                for key in (("all", m), (r["split"], m), (r["scene"], m)):
                    a = agg[key]
                    a["frames"] += 1
                    a[oc] += 1
                    a["target_visible"] += r["target_visible"]
                    a["rank1_ok"] += bool(rank1)
                for lab, sc in rk:
                    if lab != "unknown":
                        scores[(r["split"], m)]["pos" if lab == "patient_a" else "neg"].append(sc)
                w.writerow([r["scene"], r["split"], r["frame"], r["n_det"], "|".join(r["labels"]),
                            int(r["target_visible"]), m, dec, reason, ch, model,
                            f"{ps['upper']:.3f}" if "upper" in ps else "", f"{ps['lower']:.3f}" if "lower" in ps else "",
                            f"{best:.3f}" if best is not None else "",
                            f"{margin:.3f}" if margin is not None else "", oc, "" if rank1 is None else int(rank1)])

    def ms(k):
        v = np.array(timing[k]) * 1000
        return f"{np.percentile(v, 50):.1f} / {np.percentile(v, 95):.1f}" if len(v) else "-"

    lines = [f"# 재식별 오프라인 채점: {args.run.name}", "",
             f"- 탐지기 `{args.detector.name}`, 재식별 `{args.reid.name}`, 결합 가중치 OSNet {args.fuse_w}",
             f"- 재탐색 프레임 {len(rows)}장(정답 붙이기 불가로 제외 {dict(skipped) or 0}), 개발 장면 {sorted(dev)}",
             "- 임계값(min_score / min_margin): " + ", ".join(f"{m} {s:.2f} / {g:.2f}" for m, (s, g) in th.items())
             + " (HSV는 배포값, 나머지는 개발 장면에서 고름)", "",
             "| 범위 | 방법 | 프레임 | 대상 보임 | 정답 MATCH | 오인계(MATCH 오답) | 대상 보일 때 HOLD | 대상 없을 때 HOLD | Rank-1 | AUC |",
             "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
    summary = {"thresholds": th, "skipped": dict(skipped), "groups": {}}
    groups = ["dev", "test"] + sorted({r["scene"] for r in rows})
    for g in groups:
        for m in METHODS:
            a = agg.get((g, m))
            if not a:
                continue
            vis, absent = a["target_visible"], a["frames"] - a["target_visible"]
            sc = scores.get((g, m)) if g in ("dev", "test") else None
            au = auc(sc["pos"], sc["neg"]) if sc else None
            lines.append(f"| {g} | {m} | {a['frames']} | {vis} | {a['correct_match']}/{vis} | {a['wrong_match']} | "
                         f"{a['hold_target_visible']} | {a['hold_target_absent']}/{absent} | {a['rank1_ok']}/{vis} | "
                         f"{'' if au is None else f'{au:.3f}'} |")
            summary["groups"][f"{g}/{m}"] = dict(a, auc=au, wrong_ci=wilson(a["wrong_match"], a["frames"]))
    lines += ["", "상한(시험 장면에서 직접 고른 임계값, 똑같은 옷 장면 제외, 배포용 아님): " + ", ".join(
        f"{m} {o[0]:.2f}/{o[1]:.2f} 정답 MATCH {o[2]}/{o[4]} 오인계 {o[3]}" for m, o in oracle.items())]
    summary["oracle"] = oracle
    lines += ["", "오인계가 고른 사람(개발+시험 전체, 옷 자산별 프레임 수)", "",
              "| 방법 | 고른 사람 | 대상 보임 | 대상 없음 |", "| --- | --- | --- | --- |"]
    for (m, model) in sorted({(m, model) for m, model, _ in wrong_by}):
        lines.append(f"| {m} | {model} | {wrong_by[(m, model, 'visible')]} | {wrong_by[(m, model, 'absent')]} |")
    summary["wrong_by"] = {f"{m}/{model}/{v}": n for (m, model, v), n in wrong_by.items()}
    lines += ["", f"처리 시간 p50 / p95 (ms, 프레임당, {args.threads} 스레드): 탐지 {ms('detect')}, "
              f"HSV 특징 {ms('hsv_feature')}, OSNet 특징 {ms('osnet_feature')}"
              + (f", SAM 2 마스크 적용 HSV 특징 {ms('hsv_sam2_feature')} (SAM 2 추론 시간은 <run>/sam2/timing.csv)"
                 if args.masks else "")]
    summary["timing_ms"] = {k: [float(np.percentile(np.array(v) * 1000, q)) for q in (50, 95)] for k, v in timing.items()}
    (out / "summary.md").write_text("\n".join(lines) + "\n")
    (out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print("\n".join(lines))
    return 0


if __name__ == "__main__":
    sys.exit(main())
