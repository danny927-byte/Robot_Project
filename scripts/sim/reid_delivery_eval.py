"""Score re-identification delivery runs from demo_harness.py (reid_* scenarios): who got the medicine.

    python3 scripts/sim/reid_delivery_eval.py results/demo/<harness run>

Reads ``runs.csv`` (scenario, run_dir) and each run's ``launch.log``. The handed-over person is the
ground-truth person (reid_scene_hook.ground_truth) nearest to the last successful ``locate`` position
before ``virtual handover complete`` (map frame; in hospital_small the map frame matches the world).
Writes ``reid_runs.csv`` and ``reid_summary.md`` next to runs.csv. Every number in the summary comes
from these files.

Outcomes: correct_handover, wrong_handover (someone else got the medicine), held_to_end
(failed target_not_found: never confident), other (any other end state).
"""
from __future__ import annotations

import csv
import math
import re
import sys
from collections import defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from reid_scene_hook import ground_truth  # noqa: E402

_STATE = re.compile(r"\[delivery_mission\]: \[[^\]]+\] (\S+)(?: (.*))?$")
_FIND = re.compile(r"\[appearance\]: find \S+: (\w+) (\S+) best=([0-9.]+|nan)")
_LOCATE = re.compile(r"\[appearance\]: locate \S+: ok pos=\((-?[0-9.]+),(-?[0-9.]+)\)")
MAX_DIST = 0.8   # m between the located position and a ground-truth person


def scene_of(scenario: str) -> str:
    return re.sub(r"_legacy$", "", scenario.removeprefix("reid_"))


def parse(run_dir: Path, scenario: str) -> dict:
    lines = (run_dir / "launch.log").read_text(errors="ignore").splitlines()
    state, reason, last_pos, handover_pos = "unknown", "", None, None
    finds, holds, matches, moves, verify_fail = 0, defaultdict(int), [], 0, 0
    for line in lines:
        m = _FIND.search(line)
        if m:
            finds += 1
            if m.group(1) == "hold":
                holds[m.group(2)] += 1
            else:
                matches.append(m.group(3))
            continue
        m = _LOCATE.search(line)
        if m:
            last_pos = (float(m.group(1)), float(m.group(2)))
            continue
        m = _STATE.search(line)
        if not m:
            continue
        st, rest = m.group(1), (m.group(2) or "").strip()
        moves += st == "search_move"
        verify_fail += "verify_failed" in rest
        if st == "virtual" and rest.startswith("handover complete"):
            handover_pos = last_pos
        if st in ("done", "failed", "cancelled") and state == "unknown":
            state, reason = st, rest
    people = ground_truth(scene_of(scenario))
    who, model, dist = "", "", None
    if handover_pos is not None:
        name, (mdl, x, y) = min(people.items(), key=lambda kv: math.dist(handover_pos, kv[1][1:]))
        dist = math.dist(handover_pos, (x, y))
        who, model = (name, mdl) if dist <= MAX_DIST else ("unknown", "")
    if state == "done" and who == "patient_a":
        outcome = "correct_handover"
    elif state == "done" and who:
        outcome = "wrong_handover"
    elif state == "failed" and reason.startswith("target_not_found"):
        outcome = "held_to_end"
    else:
        outcome = "other"
    return {"scenario": scenario, "run_dir": str(run_dir), "state": state, "reason": reason, "outcome": outcome,
            "handed_to": who, "handed_model": model,
            "handover_pos": "" if handover_pos is None else f"{handover_pos[0]:.2f},{handover_pos[1]:.2f}",
            "dist_m": "" if dist is None else f"{dist:.2f}", "finds": finds, "holds": sum(holds.values()),
            "hold_reasons": " ".join(f"{k}:{v}" for k, v in sorted(holds.items())),
            "match_scores": " ".join(matches), "search_moves": moves, "verify_failed": verify_fail}


def main(argv) -> int:
    if len(argv) != 1:
        print(__doc__, file=sys.stderr)
        return 2
    out = Path(argv[0])
    rows = [parse(Path(r["run_dir"]), r["scenario"]) for r in csv.DictReader(open(out / "runs.csv"))
            if r["scenario"].startswith("reid_") and Path(r["run_dir"]).is_dir()]
    with open(out / "reid_runs.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    lines = [f"# 재식별 전체 배송 채점: {out}", "", f"원본: `{out / 'runs.csv'}`, 회차별 `{out / 'reid_runs.csv'}`", "",
             "| 장면 | 회차 | 정답 인계 | 잘못된 인계 | 끝까지 보류 | 기타 | 판정 호출(평균) | HOLD(평균) | 관찰 지점 이동(평균) | 인계받은 사람 |",
             "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
    for sc in dict.fromkeys(r["scenario"] for r in rows):
        rs = [r for r in rows if r["scenario"] == sc]
        n = len(rs)
        c = defaultdict(int)
        for r in rs:
            c[r["outcome"]] += 1
        avg = lambda k: f"{sum(r[k] for r in rs) / n:.1f}"  # noqa: E731
        given = ", ".join(f"{k}×{v}" for k, v in sorted(
            {m: sum(1 for r in rs if r["handed_to"] == m) for m in {r["handed_to"] for r in rs if r["handed_to"]}}.items()))
        lines.append(f"| {sc} | {n} | {c['correct_handover']} | {c['wrong_handover']} | {c['held_to_end']} | {c['other']} | "
                     f"{avg('finds')} | {avg('holds')} | {avg('search_moves')} | {given or '-'} |")
    (out / "reid_summary.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
