"""Turn one delivery-demo run directory into a flat record (no ROS needed).

A run directory is what ``scripts/sim/run_delivery_demo.sh`` leaves under
``data/runtime/demo/<timestamp>/``: ``launch.log`` (all node output), and optionally
``status.log``, ``summary.txt`` (return-home line) and ``env.txt``. Times come from the
ROS log stamps (wall clock), so they include the real-time factor.
"""
from __future__ import annotations

import math
import re
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import List, Optional

TERMINAL = ("done", "failed", "cancelled")

_STAMP = r"\[(\d+\.\d+)\]"
_MISSION_STATE = re.compile(_STAMP + r" \[delivery_mission\]: \[([^\]]+)\] (\S+)(?: (.*))?$")
_NAV_WAIT = re.compile(_STAMP + r" \[delivery_mission\]: nav#\d+ waiting for Nav2")
_NAV_READY = re.compile(_STAMP + r" \[delivery_mission\]: nav#\d+ Nav2 ready(, settling ([0-9.]+) s)?")
_RETURN_HOME = re.compile(_STAMP + r" \[delivery_mission\]: nav#\d+ return_home -> \S+ \((-?[0-9.]+), (-?[0-9.]+)\)")
_BT_RESULT = re.compile(_STAMP + r" \[bt_navigator\]: Goal (succeeded|failed|canceled|was aborted)")
_FIND = re.compile(r"\[appearance\]: find \S+: (\w+) \S+ best=([0-9.]+|nan)")
_WATCHDOG = re.compile(r"\[nav2_bringup_watchdog\]: (\w+): .*driving the nodes directly")
_WATCHDOG_ANY = re.compile(r"\[nav2_bringup_watchdog\]: (\w+): \w+ (unconfigured|inactive) -> transition")
_CHANGE_STATE_LOST = re.compile(r"\[(\w+)\.rclcpp\]: failed to send response to /\w+/change_state")
_PASSERBY = re.compile(r"\[passerby_walker\]: passerby_dist (.*)$")
_PASSERBY_ONE = re.compile(r"(\w+): min=([0-9.]+|inf)m paused=([0-9.]+)s")
_RECOVERY = re.compile(r"\[behavior_server\]: Running (\w+)")
_RETURN_SUMMARY = re.compile(r"^== 복귀: (\S+)(?: ([0-9.]+) s)?(?:.*목표까지 ([0-9.]+) m)?")


@dataclass
class RunRecord:
    run_dir: str
    args: str = ""
    state: str = "unknown"          # done / failed / cancelled / unknown (no terminal state seen)
    reason: str = ""
    delivery_id: str = ""
    mission_s: Optional[float] = None   # scan_prescription -> terminal state
    nav2_wait_s: Optional[float] = None  # first "waiting for Nav2" -> "Nav2 ready" (0 if never waited)
    nav2_settle_s: float = 0.0
    change_state_lost: str = ""     # nodes whose change_state response was lost, e.g. "map_server"
    watchdog_groups: str = ""       # groups the watchdog drove directly, e.g. "localization"
    search_points: str = ""         # e.g. "obs_1>obs_2"
    first_hold_best: Optional[float] = None
    match_scores: str = ""          # every MATCH best score in order, e.g. "0.892 0.900"
    progress_failures: int = 0
    pose_not_available: int = 0
    return_result: str = ""         # succeeded / failed / ... / "" if no return_home
    return_s: Optional[float] = None
    return_err_m: Optional[float] = None
    passerby_min_m: Optional[float] = None   # closest walker centre to base_link before the terminal state
    passerby_paused_s: Optional[float] = None  # walkers' total pause (robot right in front of them)
    recoveries: str = ""            # Nav2 behaviors run before the terminal state, e.g. "spin backup"
    launch_died: str = ""           # processes that died with a non-zero code before cleanup
    notes: List[str] = field(default_factory=list)

    def row(self) -> dict:
        d = asdict(self)
        d["notes"] = "; ".join(self.notes)
        return d


def _f(x: str) -> Optional[float]:
    try:
        v = float(x)
    except ValueError:
        return None
    return None if math.isnan(v) else v


def parse_run(run_dir: Path) -> RunRecord:
    run_dir = Path(run_dir)
    rec = RunRecord(run_dir=str(run_dir))
    env = run_dir / "env.txt"
    if env.exists():
        m = re.search(r"args=(.*?) ROS_DOMAIN_ID=", env.read_text(errors="ignore"))
        rec.args = m.group(1).strip() if m else ""
    log_path = run_dir / "launch.log"
    if not log_path.exists():
        rec.notes.append("no launch.log")
        return rec
    lines = log_path.read_text(errors="ignore").splitlines()

    t_first = None
    t_wait = t_ready = None
    points: List[str] = []
    lost, groups, died = [], [], []
    matches: List[str] = []
    recov: List[str] = []
    home_line = None
    for i, line in enumerate(lines):
        m = _MISSION_STATE.search(line)
        if m:
            t, did, state, rest = float(m.group(1)), m.group(2), m.group(3), m.group(4) or ""
            if state == "scan_prescription" and t_first is None:
                t_first = t
            if did != "-" and not rec.delivery_id:
                rec.delivery_id = did
            if state == "search_move":
                pm = re.search(r"point=(\S+)", rest)
                if pm:
                    points.append(pm.group(1))
            if state in TERMINAL and rec.state == "unknown":
                rec.state, rec.reason = state, rest.strip()
                if t_first is not None:
                    rec.mission_s = round(t - t_first, 1)
            continue
        m = _NAV_WAIT.search(line)
        if m and t_wait is None:
            t_wait = float(m.group(1))
            continue
        m = _NAV_READY.search(line)
        if m and t_ready is None:
            t_ready = float(m.group(1))
            if m.group(3):
                rec.nav2_settle_s = float(m.group(3))
            continue
        m = _RETURN_HOME.search(line)
        if m:
            home_line = i
            continue
        m = _FIND.search(line)
        if m:
            decision, best = m.group(1), _f(m.group(2))
            if decision == "hold" and rec.first_hold_best is None and best is not None:
                rec.first_hold_best = best
            if decision == "match" and best is not None:
                matches.append(f"{best:.3f}")
            continue
        m = _WATCHDOG.search(line) or _WATCHDOG_ANY.search(line)
        if m and m.group(1) not in groups:
            groups.append(m.group(1))
        m = _CHANGE_STATE_LOST.search(line)
        if m and m.group(1) not in lost:
            lost.append(m.group(1))
        m = _PASSERBY.search(line)
        if m and rec.state == "unknown":
            found = _PASSERBY_ONE.findall(m.group(1))
            mins = [_f(v) for _, v, _ in found if v != "inf"]
            rec.passerby_min_m = min(mins) if mins else None
            rec.passerby_paused_s = round(sum(float(p) for _, _, p in found), 1)
            continue
        m = _RECOVERY.search(line)
        if m and rec.state == "unknown":
            recov.append(m.group(1))
        if "Failed to make progress" in line:
            rec.progress_failures += 1
        if "Initial robot pose is not available" in line:
            rec.pose_not_available += 1
        # Deaths after the terminal state are the cleanup (SIGINT/SIGTERM, gz exits with -11).
        dm = re.search(r"\[ERROR\] \[([\w.]+)-\d+\]: process has died .*exit code (-?\d+)", line)
        if dm and rec.state == "unknown" and dm.group(2) not in ("0", "-2", "-15"):
            died.append(f"{dm.group(1)}({dm.group(2)})")

    if t_wait is not None and t_ready is not None:
        rec.nav2_wait_s = round(t_ready - t_wait, 1)
    elif t_wait is None and t_ready is None and t_first is not None:
        rec.nav2_wait_s = 0.0
    rec.change_state_lost = " ".join(lost)
    rec.watchdog_groups = " ".join(groups)
    rec.search_points = ">".join(points)
    rec.match_scores = " ".join(matches)
    rec.launch_died = " ".join(died)
    rec.recoveries = " ".join(recov)

    _parse_return(run_dir, lines, home_line, rec)
    if rec.state == "unknown":
        rec.notes.append("no terminal state in launch.log")
    return rec


def _parse_return(run_dir: Path, lines: List[str], home_line: Optional[int], rec: RunRecord) -> None:
    summary = run_dir / "summary.txt"
    if summary.exists():
        for line in summary.read_text(errors="ignore").splitlines():
            m = _RETURN_SUMMARY.match(line)
            if m:
                rec.return_result = m.group(1)
                rec.return_s = _f(m.group(2)) if m.group(2) else None
                rec.return_err_m = _f(m.group(3)) if m.group(3) else None
                if rec.return_result != "succeeded" or rec.return_s is not None:
                    return
    if home_line is None:
        return
    t0 = float(_RETURN_HOME.search(lines[home_line]).group(1))
    for line in lines[home_line + 1:]:
        m = _BT_RESULT.search(line)
        if m:
            rec.return_result = m.group(2).replace("was aborted", "aborted")
            rec.return_s = round(float(m.group(1)) - t0, 1)
            return
    if not rec.return_result:
        rec.return_result = "no_result"


def check_expectation(rec: RunRecord, state: str, reason_regex: str = "") -> bool:
    """True when the run ended in the expected terminal state (and reason, if given)."""
    if rec.state != state:
        return False
    return not reason_regex or re.search(reason_regex, rec.reason) is not None


def _stats(values: List[float]) -> str:
    if not values:
        return "-"
    values = sorted(values)
    mid = values[len(values) // 2] if len(values) % 2 else (values[len(values) // 2 - 1] + values[len(values) // 2]) / 2
    return f"{min(values):.1f}–{max(values):.1f} (중앙 {mid:.1f})"


def summarize(records: List[RunRecord], expected_state: str = "done", expected_reason: str = "") -> str:
    """Markdown summary: outcome counts, times of passing runs, start-up incidents, failures."""
    n = len(records)
    passed = [r for r in records if check_expectation(r, expected_state, expected_reason)]
    out = [f"| 항목 | 값 |", "|---|---|",
           f"| 실행 | {n}회 |",
           f"| 기대 결과 `{expected_state}`{(' ' + expected_reason) if expected_reason else ''} | {len(passed)} / {n} |"]
    states = {}
    for r in records:
        key = f"{r.state} {r.reason}".strip()
        states[key] = states.get(key, 0) + 1
    out.append("| 결과별 횟수 | " + ", ".join(f"`{k}` {v}" for k, v in sorted(states.items(), key=lambda kv: -kv[1])) + " |")
    out.append(f"| 미션 시간 (기대 결과, 실제 s) | {_stats([r.mission_s for r in passed if r.mission_s is not None])} |")
    ret = [r for r in records if r.return_result]
    ok_ret = [r for r in ret if r.return_result == "succeeded"]
    out.append(f"| 출발점 복귀 성공 | {len(ok_ret)} / {len(ret)} (복귀 시간 {_stats([r.return_s for r in ok_ret if r.return_s is not None])}) |")
    errs = [r.return_err_m for r in ok_ret if r.return_err_m is not None]
    if errs:
        out.append(f"| 복귀 위치 오차 (m) | {min(errs):.3f}–{max(errs):.3f} |")
    lost = [r for r in records if r.change_state_lost]
    out.append(f"| Nav2 change_state 응답 유실 | {len(lost)}회 ({', '.join(sorted({r.change_state_lost for r in lost})) or '-'}) |")
    wd = [r for r in records if r.watchdog_groups]
    out.append(f"| 감시 노드 개입 | {len(wd)}회 |")
    settle = [r for r in records if r.nav2_settle_s > 0]
    out.append(f"| Nav2 늦게 켜짐 → 대기 (nav2_settle_s) | {len(settle)}회 |")
    out.append(f"| Failed to make progress | {sum(r.progress_failures for r in records)}회 |")
    out.append(f"| Initial robot pose is not available | {sum(r.pose_not_available for r in records)}회 |")
    near = [r.passerby_min_m for r in records if r.passerby_min_m is not None]
    if near:
        out.append(f"| 행인 최소 거리 (중심 간, m) | {_stats(near)} |")
        out.append(f"| 행인 멈춤 합계 (s) | {_stats([r.passerby_paused_s for r in records if r.passerby_paused_s is not None])} |")
    out.append(f"| Nav2 회복 동작 | {sum(len(r.recoveries.split()) for r in records)}회 |")
    holds = [r.first_hold_best for r in records if r.first_hold_best is not None]
    if holds:
        out.append(f"| 첫 HOLD 최고 점수 | {min(holds):.3f}–{max(holds):.3f} |")
    ms = [float(s) for r in records for s in r.match_scores.split()]
    if ms:
        out.append(f"| MATCH 점수 | {min(ms):.3f}–{max(ms):.3f} |")
    pts = {}
    for r in records:
        if r.search_points:
            pts[r.search_points] = pts.get(r.search_points, 0) + 1
    if pts:
        out.append("| 관찰 지점 | " + ", ".join(f"{k} ({v})" for k, v in pts.items()) + " |")
    bad = [r for r in records if r not in passed]
    if bad:
        out.append("")
        out.append("기대와 다른 실행:")
        for r in bad:
            extra = ", ".join(x for x in (
                f"응답 유실 {r.change_state_lost}" if r.change_state_lost else "",
                f"감시 노드 {r.watchdog_groups}" if r.watchdog_groups else "",
                f"pose 미준비 {r.pose_not_available}회" if r.pose_not_available else "",
                f"죽은 프로세스 {r.launch_died}" if r.launch_died else "",
                "; ".join(r.notes)) if x)
            out.append(f"- `{Path(r.run_dir).name}`: `{r.state} {r.reason}`" + (f" ({extra})" if extra else ""))
    return "\n".join(out)
