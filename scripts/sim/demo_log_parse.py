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
from typing import List, Optional, Tuple

TERMINAL = ("done", "failed", "cancelled")

_STAMP = r"\[(\d+\.\d+)\]"
_MISSION_STATE = re.compile(_STAMP + r" \[delivery_mission\]: \[([^\]]+)\] (\S+)(?: (.*))?$")
_NAV_WAIT = re.compile(_STAMP + r" \[delivery_mission\]: nav#\d+ waiting for Nav2")
_NAV_READY = re.compile(_STAMP + r" \[delivery_mission\]: nav#\d+ Nav2 ready(, settling ([0-9.]+) s)?")
_RETURN_HOME = re.compile(_STAMP + r" \[delivery_mission\]: nav#\d+ return_home -> \S+ \((-?[0-9.]+), (-?[0-9.]+)\)")
_BT_RESULT = re.compile(_STAMP + r" \[bt_navigator\]: Goal (succeeded|failed|canceled|was aborted)")
# bt_navigator logs this when it starts a goal; its target tells the return goal from an earlier,
# cancelled one whose "Goal canceled" can come after the return_home line.
_BT_BEGIN = re.compile(r"\[bt_navigator\]: Begin navigating from current location .* to \((-?[0-9.]+), (-?[0-9.]+)\)")
_HOOK_EXIT = re.compile(r"^== (pre-start|post-start) exit=(\d+)")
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
    hook_failed: str = ""           # fault-injection hooks that exited non-zero, e.g. "pre-start(1)"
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
    _parse_hooks(run_dir, rec)

    t_first = None
    t_wait = t_ready = None
    points: List[str] = []
    lost, groups, died = [], [], []
    matches: List[str] = []
    recov: List[str] = []
    for line in lines:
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

    _parse_return(run_dir, lines, rec)
    if rec.state == "unknown":
        rec.notes.append("no terminal state in launch.log")
    return rec


def _parse_hooks(run_dir: Path, rec: RunRecord) -> None:
    hook_log = run_dir / "hook.log"
    if not hook_log.exists():
        return
    failed = [f"{m.group(1)}({m.group(2)})" for m in
              (_HOOK_EXIT.match(line) for line in hook_log.read_text(errors="ignore").splitlines())
              if m and m.group(2) != "0"]
    rec.hook_failed = " ".join(failed)


def find_return(lines: List[str]) -> Optional[Tuple[str, float, Optional[float]]]:
    """Result of the last return_home goal: (result, t_request, t_result), or None without return_home.

    The result is the first bt_navigator result after bt_navigator began a goal to the return_home
    target. A result before that "Begin navigating" line belongs to an earlier goal (e.g. the one
    the mission cancelled), so it is not the return result. Without that line: ("no_result", t0, None).
    """
    home = None
    for i, line in enumerate(lines):
        m = _RETURN_HOME.search(line)
        if m:
            home = (i, float(m.group(1)), m.group(2), m.group(3))
    if home is None:
        return None
    i0, t0, gx, gy = home
    began = False
    for line in lines[i0 + 1:]:
        b = _BT_BEGIN.search(line)
        if b and (b.group(1), b.group(2)) == (gx, gy):
            began = True
            continue
        m = _BT_RESULT.search(line)
        if m and began:
            return m.group(2).replace("was aborted", "aborted"), t0, float(m.group(1))
    return "no_result", t0, None


def _parse_return(run_dir: Path, lines: List[str], rec: RunRecord) -> None:
    """Return result from launch.log (goal-matched); summary.txt adds the AMCL distance to home."""
    found = find_return(lines)
    if found is None:
        return
    rec.return_result, t0, t1 = found
    rec.return_s = round(t1 - t0, 1) if t1 is not None else None
    summary = run_dir / "summary.txt"
    if rec.return_result == "succeeded" and summary.exists():
        for line in summary.read_text(errors="ignore").splitlines():
            m = _RETURN_SUMMARY.match(line)
            if m and m.group(1) == "succeeded" and m.group(3):
                rec.return_err_m = _f(m.group(3))


@dataclass(frozen=True)
class Expectation:
    state: str = "done"
    reason: str = ""                    # regex for the terminal reason, "" = any
    require_return: bool = False        # the return_home goal must have succeeded
    min_nav2_wait_s: Optional[float] = None  # injected late Nav2: the mission must have waited this long

    def label(self) -> str:
        parts = [f"`{self.state}`" + (f" {self.reason}" if self.reason else "")]
        if self.require_return:
            parts.append("복귀 성공")
        if self.min_nav2_wait_s is not None:
            parts.append(f"Nav2 대기 ≥ {self.min_nav2_wait_s:g} s")
        return " + ".join(parts)


def failed_expectations(rec: RunRecord, exp: Expectation) -> List[str]:
    """Why ``rec`` misses ``exp`` (empty list = as expected)."""
    why = []
    if rec.state != exp.state or (exp.reason and re.search(exp.reason, rec.reason) is None):
        why.append(f"결과 {rec.state} {rec.reason}".strip())
    if rec.hook_failed:
        why.append(f"실패 주입 명령 실패 {rec.hook_failed}")
    if exp.require_return and rec.return_result != "succeeded":
        why.append(f"복귀 {rec.return_result or '없음'}")
    if exp.min_nav2_wait_s is not None and (rec.nav2_wait_s is None or rec.nav2_wait_s < exp.min_nav2_wait_s):
        why.append(f"Nav2 대기 {rec.nav2_wait_s} s (주입 미적용)")
    return why


def check_expectation(rec: RunRecord, state, reason_regex: str = "") -> bool:
    """True when the run met the expectation (an Expectation, or a terminal state and reason regex)."""
    exp = state if isinstance(state, Expectation) else Expectation(state, reason_regex)
    return not failed_expectations(rec, exp)


def _stats(values: List[float]) -> str:
    if not values:
        return "-"
    values = sorted(values)
    mid = values[len(values) // 2] if len(values) % 2 else (values[len(values) // 2 - 1] + values[len(values) // 2]) / 2
    return f"{min(values):.1f}–{max(values):.1f} (중앙 {mid:.1f})"


def summarize(records: List[RunRecord], expected_state="done", expected_reason: str = "") -> str:
    """Markdown summary: outcome counts, times of passing runs, start-up incidents, failures."""
    exp = expected_state if isinstance(expected_state, Expectation) else Expectation(expected_state, expected_reason)
    n = len(records)
    passed = [r for r in records if check_expectation(r, exp)]
    out = ["| 항목 | 값 |", "|---|---|",
           f"| 실행 | {n}회 |",
           f"| 기대 결과 {exp.label()} | {len(passed)} / {n} |"]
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
                ", ".join(w for w in failed_expectations(r, exp) if not w.startswith("결과 ")),
                f"응답 유실 {r.change_state_lost}" if r.change_state_lost else "",
                f"감시 노드 {r.watchdog_groups}" if r.watchdog_groups else "",
                f"pose 미준비 {r.pose_not_available}회" if r.pose_not_available else "",
                f"죽은 프로세스 {r.launch_died}" if r.launch_died else "",
                "; ".join(r.notes)) if x)
            out.append(f"- `{Path(r.run_dir).name}`: `{r.state} {r.reason}`" + (f" ({extra})" if extra else ""))
    return "\n".join(out)


def main(argv: Optional[List[str]] = None) -> int:
    """``--return LAUNCH_LOG``: print "<result> <t_request> <t_result>" of the return_home goal (for
    run_delivery_demo.sh); prints nothing while there is no return_home line or no result yet."""
    import argparse
    p = argparse.ArgumentParser(description=main.__doc__)
    p.add_argument("--return", dest="return_log", type=Path, required=True)
    a = p.parse_args(argv)
    found = find_return(a.return_log.read_text(errors="ignore").splitlines()) if a.return_log.exists() else None
    if found is not None and found[2] is not None:
        print(f"{found[0]} {found[1]:.3f} {found[2]:.3f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
