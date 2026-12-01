"""VLM re-identification on the same frame set (offline, CPU): clothing attributes or pairwise verification.

    ~/venvs/vlm/bin/python scripts/sim/reid_vlm_eval.py data/runtime/reid/<run> --mode attr   [--limit N]
    ~/venvs/vlm/bin/python scripts/sim/reid_vlm_eval.py data/runtime/reid/<run> --mode verify [--limit N]

Same YOLO detections as the delivery node; the reference is the person in register/r0. No ground truth goes
into a prompt: the VLM sees only image crops.

- attr (V1): for the reference and every candidate crop, ask for top colour, bottom colour and whether the
  bottom is visible (JSON). MATCH only when exactly one candidate has the reference's top AND bottom colour and
  every candidate's bottom is visible; otherwise HOLD.
- verify (V2): one image with the reference crop (left) and a candidate crop (right): "same clothes? yes/no +
  reason". MATCH only when exactly one candidate gets "yes"; otherwise HOLD.

Answers (with the raw text, for the demo) are cached in ``<run>/vlm/<mode>.jsonl`` and reused, so runs can be
interrupted. Scores: ``<run>/vlm/<mode>_frames.csv`` and ``<run>/vlm/<mode>_summary.md`` (same outcome names as
reid_offline_eval.py). Every number in the summary comes from these files.
"""
from __future__ import annotations

import argparse
import csv
import json
import re
import sys
import time
from collections import defaultdict
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(ROOT / "ros2_ws/src/patient_perception"))
from patient_perception.core.detector import OnnxPersonDetector  # noqa: E402
from reid_offline_eval import HOLD, MATCH, label_detections, outcome, wilson  # noqa: E402

COLOURS = ["red", "yellow", "green", "dark green", "teal", "blue", "black", "white", "gray", "other"]
ATTR_PROMPT = ("Look at the person in the image. Reply with JSON only, keys: "
               '"top" (colour of the shirt), "bottom" (colour of the trousers), "bottom_visible" ("yes" or "no"). '
               f"Use one of these colours: {', '.join(COLOURS)}.")
VERIFY_PROMPT = ("The image has two people side by side. Left: a registered patient. Right: a person seen now. "
                 "Do they wear the same shirt colour AND the same trouser colour? "
                 'Start your answer with "yes" or "no", then give a short reason.')


PART_COLOURS = ["red", "yellow", "light green", "green", "dark green", "olive", "teal", "blue", "navy",
                "black", "white", "gray", "other"]
PART_PROMPT = ("What colour is the person's {item} in this image? Ignore the flat gray background and the skin. "
               f"Answer with exactly one of: {', '.join(PART_COLOURS)}.")
ITEM = {"upper": "shirt", "lower": "trousers"}
SHADE_PROMPT = ("Left: clothing of a registered patient. Right: clothing of a person seen now (gray = background removed). "
                "Are they the same colour AND the same shade (not clearly lighter or darker)? "
                'Start your answer with "yes" or "no", then give a short reason.')
# Part regions as fractions of the person box (same as config/appearance_features.yaml).
PARTS = {"upper": (0.20, 0.50, 0.15), "lower": (0.55, 0.90, 0.15)}


def part_patch(img, box, mask, part, size=160):
    """Clothing region of one person, pixels outside the SAM 2 mask set to gray, scaled so the long side is ``size``."""
    top, bottom, side = PARTS[part]
    x1, y1, x2, y2 = box
    w, h = x2 - x1, y2 - y1
    a, b = int(max(0, x1 + side * w)), int(min(img.shape[1], x2 - side * w))
    c, d = int(max(0, y1 + top * h)), int(min(img.shape[0], y1 + bottom * h))
    if b - a < 4 or d - c < 4:
        return None
    patch = img[c:d, a:b].copy()
    if mask is not None:
        patch[~mask[c:d, a:b]] = 128
    k = size / max(patch.shape[:2])
    return cv2.resize(patch, (max(1, int(patch.shape[1] * k)), max(1, int(patch.shape[0] * k))),
                      interpolation=cv2.INTER_NEAREST)


def parse_colour(text: str) -> str:
    t = text.strip().lower()
    for c in sorted(PART_COLOURS, key=len, reverse=True):   # "dark green" before "green"
        if c in t:
            return c
    return ""


def crop(img, box, pad=0.05):
    h, w = img.shape[:2]
    x1, y1, x2, y2 = box
    px, py = (x2 - x1) * pad, (y2 - y1) * pad
    x1, y1, x2, y2 = int(max(0, x1 - px)), int(max(0, y1 - py)), int(min(w, x2 + px)), int(min(h, y2 + py))
    return img[y1:y2, x1:x2]


def pair(left, right, height=384):
    def fit(c):
        return cv2.resize(c, (max(1, int(c.shape[1] * height / c.shape[0])), height))
    gap = np.full((height, 16, 3), 255, np.uint8)
    return np.hstack([fit(left), gap, fit(right)])


class Vlm:
    def __init__(self, path: Path, threads: int, max_new_tokens: int):
        import torch
        from transformers import AutoModelForImageTextToText, AutoProcessor
        torch.set_num_threads(threads)
        self.torch = torch
        self.proc = AutoProcessor.from_pretrained(str(path))
        self.model = AutoModelForImageTextToText.from_pretrained(str(path), torch_dtype=torch.float32).eval()
        self.max_new_tokens = max_new_tokens

    def ask(self, image_path: Path, prompt: str) -> str:
        # The model's chat template written out by hand: transformers' apply_chat_template needs jinja2 >= 3.1.6
        # and the system jinja2 here is 3.1.2. Same text as chat_template.json renders for one image + text turn.
        from PIL import Image
        text = f"<|im_start|>User:<image>{prompt}<end_of_utterance>\nAssistant:"
        inputs = self.proc(text=text, images=[Image.open(image_path).convert("RGB")], return_tensors="pt")
        with self.torch.inference_mode():
            out = self.model.generate(**inputs, do_sample=False, max_new_tokens=self.max_new_tokens)
        return self.proc.batch_decode(out[:, inputs["input_ids"].shape[1]:], skip_special_tokens=True)[0].strip()


def parse_attr(text: str):
    m = re.search(r"\{.*\}", text, re.S)
    try:
        d = json.loads(m.group(0)) if m else {}
    except json.JSONDecodeError:
        d = {}
    norm = lambda v: str(v).strip().lower() if v is not None else ""  # noqa: E731
    return {"top": norm(d.get("top")), "bottom": norm(d.get("bottom")),
            "bottom_visible": norm(d.get("bottom_visible")) in ("yes", "true")}


def parse_verify(text: str) -> bool:
    return text.strip().lower().startswith("yes")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", type=Path)
    ap.add_argument("--mode", choices=("attr", "verify", "parts", "shade"), required=True)
    ap.add_argument("--masks", type=Path, help="reid_sam2_masks.py output (<run>/sam2), required for parts/shade")
    ap.add_argument("--model", type=Path, default=ROOT / "weights/smolvlm2-2.2b")
    ap.add_argument("--detector", type=Path, default=ROOT / "weights/yolo26n.onnx")
    ap.add_argument("--limit", type=int, default=0, help="only the first N search frames (0 = all)")
    ap.add_argument("--scenes", default="", help="comma list of scenes to include (default all)")
    ap.add_argument("--threads", type=int, default=16)
    ap.add_argument("--max-new-tokens", type=int, default=60)
    args = ap.parse_args()

    out = args.run / "vlm"
    (out / "crops").mkdir(parents=True, exist_ok=True)
    cache_path = out / f"{args.mode}.jsonl"
    cache = {}
    if cache_path.exists():
        for line in cache_path.read_text().splitlines():
            if line.strip():
                c = json.loads(line)
                cache[c["key"]] = c
    cache_f = open(cache_path, "a")
    vlm = None
    det = OnnxPersonDetector(args.detector)

    def answer(key, image, prompt):
        nonlocal vlm
        if key in cache:
            return cache[key]
        path = out / "crops" / f"{args.mode}__{key.replace('/', '__')}.png"
        cv2.imwrite(str(path), image)
        if vlm is None:
            vlm = Vlm(args.model, args.threads, args.max_new_tokens)
        t0 = time.perf_counter()
        text = vlm.ask(path, prompt)
        rec = {"key": key, "text": text, "ms": round((time.perf_counter() - t0) * 1000, 1), "image": str(path)}
        cache[key] = rec
        cache_f.write(json.dumps(rec) + "\n")
        cache_f.flush()
        print(f"{key}: {rec['ms'] / 1000:.1f} s: {text[:100]!r}", flush=True)
        return rec

    recs = [json.loads(line) for line in (args.run / "frames.jsonl").read_text().splitlines() if line.strip()]
    reg = next(r for r in recs if r["scene"] == "register" and r["frame"] == "r0")
    rimg = cv2.imread(str(args.run / reg["image"]))
    rdet = det.detect(rimg)
    if len(rdet) != 1:
        raise SystemExit(f"registration frame has {len(rdet)} people")
    ref_crop = crop(rimg, rdet[0].bbox)
    ref_attr = parse_attr(answer("register/r0/0", ref_crop, ATTR_PROMPT)["text"]) if args.mode == "attr" else None

    def masks_for(rec, n):
        if args.mode not in ("parts", "shade"):
            return [None] * n
        z = np.load(args.masks / rec["scene"] / f"{rec['frame']}.npz")
        if len(z["masks"]) != n:
            raise SystemExit(f"SAM 2 cache differs from detections: {rec['scene']}/{rec['frame']}")
        return list(z["masks"])

    rmask = masks_for(reg, 1)[0]
    ref_patch = {p: part_patch(rimg, rdet[0].bbox, rmask, p) for p in PARTS}
    ref_colour = ({p: parse_colour(answer(f"register/r0/0/{p}", ref_patch[p], PART_PROMPT.format(item=ITEM[p]))["text"]) for p in PARTS}
                  if args.mode == "parts" else None)

    scenes = set(filter(None, args.scenes.split(",")))
    search = [r for r in recs if r["role"] == "search" and (not scenes or r["scene"] in scenes)]
    if args.limit:
        search = search[:args.limit]
    rows = []
    for r in search:
        img = cv2.imread(str(args.run / r["image"]))
        dets = det.detect(img)
        labels = label_detections(dets, r["people"])
        if "ambiguous" in labels:
            continue
        model_of = {p["entity"]: p["model"] for p in r["people"]}
        yes, unobservable, notes, ms = [], False, [], 0.0
        masks = masks_for(r, len(dets))
        for i, d in enumerate(dets):
            key = f"{r['scene']}/{r['frame']}/{i}"
            if args.mode in ("parts", "shade"):
                same, desc = True, []
                for p in PARTS:
                    patch = part_patch(img, d.bbox, masks[i], p)
                    if patch is None:
                        unobservable, same = True, False
                        desc.append(f"{p}:-")
                        continue
                    if args.mode == "parts":
                        a = answer(f"{key}/{p}", patch, PART_PROMPT.format(item=ITEM[p]))
                        col = parse_colour(a["text"])
                        same &= col == ref_colour[p] and col != ""
                        desc.append(f"{p}:{col or a['text'][:15]}")
                    else:
                        a = answer(f"{key}/{p}", pair(ref_patch[p], patch, height=160), SHADE_PROMPT)
                        ok = parse_verify(a["text"])
                        same &= ok
                        desc.append(f"{p}:{'yes' if ok else 'no'}")
                    ms += a["ms"]
                if same:
                    yes.append(i)
                notes.append(f"{labels[i]}:" + ",".join(desc))
                continue
            if args.mode == "attr":
                a = answer(key, crop(img, d.bbox), ATTR_PROMPT)
                at = parse_attr(a["text"])
                unobservable |= not at["bottom_visible"]
                if at["top"] == ref_attr["top"] and at["bottom"] == ref_attr["bottom"]:
                    yes.append(i)
                notes.append(f"{labels[i]}:{at['top']}/{at['bottom']}{'' if at['bottom_visible'] else '(hidden)'}")
            else:
                a = answer(key, pair(ref_crop, crop(img, d.bbox)), VERIFY_PROMPT)
                if parse_verify(a["text"]):
                    yes.append(i)
                notes.append(f"{labels[i]}:{a['text'][:40]}")
            ms += a["ms"]
        if len(yes) == 1 and not unobservable:
            dec, ch = MATCH, labels[yes[0]]
            reason = "ok"
        else:
            dec, ch = HOLD, None
            reason = "unobservable" if unobservable else ("none" if not yes else "ambiguous")
        tv = "patient_a" in labels
        rows.append({"scene": r["scene"], "frame": r["frame"], "target_visible": int(tv), "n_det": len(dets),
                     "decision": dec, "reason": reason, "chosen": ch or "",
                     "chosen_model": "target" if ch == "patient_a" else model_of.get(ch, ch or ""),
                     "yes": len(yes), "outcome": outcome(dec, ch, tv), "vlm_ms": round(ms, 1),
                     "answers": " | ".join(notes)})
    cache_f.close()
    if not rows:
        return 0
    with open(out / f"{args.mode}_frames.csv", "w", newline="") as f:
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
    calls = [c["ms"] for k, c in cache.items() if not k.startswith("register")]
    lines = [f"# VLM 재식별 ({args.mode}): {args.run.name}", "",
             f"- 모델 `{args.model.name}`, 원본 `{cache_path}`, 프레임별 `{out / (args.mode + '_frames.csv')}`",
             (f"- 참조 속성: {ref_attr}" if ref_attr else f"- 참조 부위 색: {ref_colour}" if ref_colour
              else "- 참조: register/r0 크롭(왼쪽)"), "",
             "| 범위 | 프레임 | 대상 보임 | 정답 MATCH | 오인계 | 대상 보일 때 HOLD | 대상 없을 때 HOLD |",
             "| --- | --- | --- | --- | --- | --- | --- |"]
    for g, a in agg.items():
        lines.append(f"| {g} | {a['frames']} | {a['vis']} | {a['correct_match']}/{a['vis']} | {a['wrong_match']} | "
                     f"{a['hold_target_visible']} | {a['hold_target_absent']}/{a['frames'] - a['vis']} |")
    ci = wilson(agg["all"]["wrong_match"], agg["all"]["frames"])
    lines += ["", f"오인계 95% 구간(전체 프레임 대비): {ci}", "오인계가 고른 사람: " + (", ".join(f"{k} {v}" for k, v in wrong_by.items()) or "없음"),
              f"VLM 호출 {len(calls)}회, 호출당 p50 / p95 {np.percentile(calls, 50) / 1000:.1f} / {np.percentile(calls, 95) / 1000:.1f} s"
              if calls else ""]
    (out / f"{args.mode}_summary.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))
    return 0


if __name__ == "__main__":
    sys.exit(main())
