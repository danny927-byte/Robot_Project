"""Gemini (Robotics-ER) re-identification on the same frame set, as an extra comparison column (offline).

    python3 scripts/sim/reid_gemini_eval.py data/runtime/reid/<run> [--model gemini-robotics-er-1.5-preview]
    python3 scripts/sim/reid_gemini_eval.py --list-models

The API key is read from ``~/.config/robot_project/gemini_api_key`` (or $GEMINI_API_KEY); it is never printed,
logged or written anywhere else. Only Gazebo images are sent: the registration crop and the search frame with
the delivery node's YOLO boxes drawn and numbered. No ground truth goes into the request.

Answer format asked for: JSON {"match": <box number or null>, "reason": "..."}. MATCH when a number is given,
HOLD when null/unparseable. Answers are cached in ``<run>/gemini/<model>.jsonl`` (raw text, latency) and reused.
Scores: ``<run>/gemini/<model>_frames.csv`` and ``<model>_summary.md`` (same outcome names as reid_offline_eval.py).
Network or quota errors are retried with backoff; a frame that still fails is left out and counted.
"""
from __future__ import annotations

import argparse
import base64
import csv
import json
import os
import re
import sys
import time
import urllib.error
import urllib.request
from collections import defaultdict
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(ROOT / "ros2_ws/src/patient_perception"))
from patient_perception.core.detector import OnnxPersonDetector  # noqa: E402
from reid_offline_eval import HOLD, MATCH, label_detections, outcome, wilson  # noqa: E402

API = "https://generativelanguage.googleapis.com/v1beta"
KEY_FILE = Path.home() / ".config/robot_project/gemini_api_key"
PROMPT = ("Image 1 shows a registered hospital patient. Image 2 shows a waiting room; every detected person has a "
          "numbered box. Which numbered person is the same patient as in image 1, judged by clothing (shirt colour, "
          "trouser colour and their shades)? If nobody clearly matches, or two people look equally likely, answer "
          'null. Reply with JSON only: {"match": <number or null>, "reason": "<one short sentence>"}')


def api_key() -> str:
    key = os.environ.get("GEMINI_API_KEY") or (KEY_FILE.read_text().strip() if KEY_FILE.exists() else "")
    if not key:
        raise SystemExit(f"no API key: put it in {KEY_FILE} (chmod 600)")
    return key


def call(path: str, body=None, timeout=120):
    req = urllib.request.Request(f"{API}/{path}", data=None if body is None else json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json", "x-goog-api-key": api_key()})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read())


def png_part(img):
    ok, buf = cv2.imencode(".png", img)
    return {"inline_data": {"mime_type": "image/png", "data": base64.b64encode(buf.tobytes()).decode()}}


def numbered(img, dets):
    out = img.copy()
    for i, d in enumerate(dets):
        x1, y1, x2, y2 = (int(v) for v in d.bbox)
        cv2.rectangle(out, (x1, y1), (x2, y2), (0, 0, 255), 2)
        cv2.rectangle(out, (x1, y1), (x1 + 26, y1 + 26), (0, 0, 255), -1)
        cv2.putText(out, str(i + 1), (x1 + 5, y1 + 21), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (255, 255, 255), 2)
    return out


def parse(text: str):
    m = re.search(r"\{.*\}", text or "", re.S)
    try:
        d = json.loads(m.group(0)) if m else {}
    except json.JSONDecodeError:
        return None, ""
    n = d.get("match")
    return (int(n) if isinstance(n, (int, float)) or (isinstance(n, str) and n.isdigit()) else None), str(d.get("reason", ""))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", type=Path, nargs="?")
    ap.add_argument("--model", default="gemini-robotics-er-1.5-preview")
    ap.add_argument("--detector", type=Path, default=ROOT / "weights/yolo26n.onnx")
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--min-interval", type=float, default=6.0, help="seconds between requests (free-tier rate limit)")
    ap.add_argument("--list-models", action="store_true")
    ap.add_argument("--cached-only", action="store_true", help="score only frames already answered; send nothing")
    args = ap.parse_args()
    if args.list_models:
        for m in call("models?pageSize=200").get("models", []):
            print(m["name"], "|", m.get("displayName", ""))
        return 0

    out = args.run / "gemini"
    (out / "images").mkdir(parents=True, exist_ok=True)
    cache_path = out / f"{args.model}.jsonl"
    cache = {}
    if cache_path.exists():
        for line in cache_path.read_text().splitlines():
            if line.strip():
                c = json.loads(line)
                cache[c["key"]] = c
    cache_f = open(cache_path, "a")
    det = OnnxPersonDetector(args.detector)
    recs = [json.loads(line) for line in (args.run / "frames.jsonl").read_text().splitlines() if line.strip()]
    reg = next(r for r in recs if r["scene"] == "register" and r["frame"] == "r0")
    rimg = cv2.imread(str(args.run / reg["image"]))
    rdet = det.detect(rimg)
    if len(rdet) != 1:
        raise SystemExit(f"registration frame has {len(rdet)} people")
    x1, y1, x2, y2 = (int(v) for v in rdet[0].bbox)
    ref = rimg[y1:y2, x1:x2]
    search = [r for r in recs if r["role"] == "search"]
    if args.limit:
        search = search[:args.limit]

    rows, failed, last = [], 0, 0.0
    for r in search:
        img = cv2.imread(str(args.run / r["image"]))
        dets = det.detect(img)
        labels = label_detections(dets, r["people"])
        if "ambiguous" in labels:
            continue
        key = f"{r['scene']}/{r['frame']}"
        if key not in cache and args.cached_only:
            continue
        if key not in cache:
            frame = numbered(img, dets)
            cv2.imwrite(str(out / "images" / f"{key.replace('/', '__')}.png"), frame)
            body = {"contents": [{"parts": [{"text": "Image 1:"}, png_part(ref), {"text": "Image 2:"}, png_part(frame),
                                            {"text": PROMPT}]}],
                    "generationConfig": {"temperature": 0.0}}
            text, ms = None, None
            for attempt in range(5):
                wait = args.min_interval - (time.time() - last)
                if wait > 0:
                    time.sleep(wait)
                last = time.time()
                try:
                    t0 = time.perf_counter()
                    resp = call(f"models/{args.model}:generateContent", body)
                    ms = round((time.perf_counter() - t0) * 1000, 1)
                    text = "".join(p.get("text", "") for p in resp["candidates"][0]["content"]["parts"])
                    break
                except (urllib.error.HTTPError, urllib.error.URLError, KeyError, TimeoutError) as exc:
                    code = getattr(exc, "code", "")
                    print(f"{key}: attempt {attempt + 1} failed ({code or type(exc).__name__})", flush=True)
                    time.sleep(min(120, 10 * 2 ** attempt))
            if text is None:
                failed += 1
                continue
            cache[key] = {"key": key, "text": text, "ms": ms, "n_det": len(dets)}
            cache_f.write(json.dumps(cache[key]) + "\n")
            cache_f.flush()
            print(f"{key}: {ms / 1000:.1f} s: {text[:120]!r}", flush=True)
        n, reason = parse(cache[key]["text"])
        idx = n - 1 if n is not None and 1 <= n <= len(dets) else None
        dec, ch = (MATCH, labels[idx]) if idx is not None else (HOLD, None)
        tv = "patient_a" in labels
        model_of = {p["entity"]: p["model"] for p in r["people"]}
        rows.append({"scene": r["scene"], "frame": r["frame"], "target_visible": int(tv), "n_det": len(dets),
                     "decision": dec, "chosen": ch or "",
                     "chosen_model": "target" if ch == "patient_a" else model_of.get(ch, ch or ""),
                     "outcome": outcome(dec, ch, tv), "ms": cache[key]["ms"], "reason": reason})
    cache_f.close()
    if not rows:
        print(f"no rows (failed {failed})")
        return 1
    with open(out / f"{args.model}_frames.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    agg = defaultdict(lambda: defaultdict(int))
    wrong_by = defaultdict(int)
    for row in rows:
        for g in ("all", row["scene"]):
            a = agg[g]
            a["frames"] += 1
            a["vis"] += row["target_visible"]
            a[row["outcome"]] += 1
        if row["outcome"] == "wrong_match":
            wrong_by[row["chosen_model"]] += 1
    ms = [row["ms"] for row in rows if row["ms"]]
    lines = [f"# Gemini 재식별 ({args.model}): {args.run.name}", "",
             f"- 원본 `{cache_path}`, 프레임별 `{out / (args.model + '_frames.csv')}`, 보낸 번호 상자 영상 `{out / 'images'}`",
             f"- 실패해 뺀 프레임: {failed}", "",
             "| 범위 | 프레임 | 대상 보임 | 정답 MATCH | 오인계 | 대상 보일 때 HOLD | 대상 없을 때 HOLD |",
             "| --- | --- | --- | --- | --- | --- | --- |"]
    for g, a in agg.items():
        lines.append(f"| {g} | {a['frames']} | {a['vis']} | {a['correct_match']}/{a['vis']} | {a['wrong_match']} | "
                     f"{a['hold_target_visible']} | {a['hold_target_absent']}/{a['frames'] - a['vis']} |")
    lines += ["", f"오인계 95% 구간(전체 프레임 대비): {wilson(agg['all']['wrong_match'], agg['all']['frames'])}",
              "오인계가 고른 사람: " + (", ".join(f"{k} {v}" for k, v in wrong_by.items()) or "없음"),
              f"응답 시간 p50 / p95 {np.percentile(ms, 50) / 1000:.1f} / {np.percentile(ms, 95) / 1000:.1f} s" if ms else ""]
    (out / f"{args.model}_summary.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))
    return 0


if __name__ == "__main__":
    sys.exit(main())
