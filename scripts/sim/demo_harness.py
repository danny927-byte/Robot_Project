"""Repeat full delivery demos per scenario and summarize them (server, repository root, after colcon build).

    python3 scripts/sim/demo_harness.py --list
    python3 scripts/sim/demo_harness.py normal --runs 10
    python3 scripts/sim/demo_harness.py normal mppi prep_timeout late_nav2 --runs 1
    python3 scripts/sim/demo_harness.py normal --runs 3 --extra layout:=hospital_lobby_layout.yaml
    python3 scripts/sim/demo_harness.py --parse-only data/runtime/demo/20261123-0243* --expect done

Each run is one ``scripts/sim/run_delivery_demo.sh`` (own ROS_DOMAIN_ID / GZ_PARTITION, own data_dir,
only its own process group cleaned up), so runs are sequential and comparable. Results go to
``results/demo/<timestamp>/`` (Git-ignored): ``runs.csv`` (one row per run, written after every run)
and ``summary.md`` (per scenario: expected outcome count, mission/return times, Nav2 start-up incidents,
appearance scores, unexpected runs). ``--parse-only`` rebuilds the same tables from existing run
directories without starting anything.

Every scenario starts from the unified demo configuration in ``scripts/sim/demo_args.txt`` (TB4, lobby,
MPPI with trajectory display, walkers + decor, LLM guidance, robot screen, Gazebo GUI, demo RViz);
scenario arguments and ``--extra`` override the same keys. ``--no-demo-base`` runs the bare launch
defaults instead (earlier measurements).
"""
from __future__ import annotations

import argparse
import csv
import os
import re
import shlex
import subprocess
import sys
import time
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Optional, Tuple

sys.path.insert(0, str(Path(__file__).resolve().parent))
from demo_log_parse import Expectation, RunRecord, check_expectation, parse_run, summarize  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
RUN_SCRIPT = ROOT / "scripts/sim/run_delivery_demo.sh"
DEMO_ARGS_FILE = ROOT / "scripts/sim/demo_args.txt"
INJECT = f"python3 {shlex.quote(str(ROOT / 'scripts/sim/inject_nav2.py'))}"


@dataclass(frozen=True)
class Scenario:
    description: str
    launch_args: Tuple[str, ...] = ()
    expect_state: str = "done"
    expect_reason: str = "virtual_handover"
    env: Dict[str, str] = field(default_factory=dict)
    expect_return: bool = False              # the robot must also be back at the start
    expect_nav2_wait_s: Optional[float] = None  # late-Nav2 injection: the mission must have waited

    @property
    def expectation(self) -> Expectation:
        return Expectation(self.expect_state, self.expect_reason, self.expect_return, self.expect_nav2_wait_s)


# direct-up runs 8 s after /delivery/start; a normal start is ready in about 0.1 s. Less than this means the
# reset did not take effect, and the run says nothing about a late Nav2.
LATE_NAV2_MIN_WAIT_S = 2.0

SCENARIOS: Dict[str, Scenario] = {
    "normal": Scenario("시연 구성 그대로 전체 배송 (--no-demo-base면 launch 기본값: RPP, fixed 탐색)"),
    "mppi": Scenario("MPPI 제어기 전체 배송", ("controller:=mppi",)),
    "dwb": Scenario("DWB 제어기 전체 배송", ("controller:=dwb",)),
    # Moving passers-by + static decor people (lobby layout walk/decor blocks): RPP vs MPPI. Use with --extra layout:=hospital_lobby_layout.yaml.
    "walk_rpp": Scenario("행인 이동 + RPP 전체 배송", ("walkers:=true", "decor:=true", "controller:=rpp")),
    "walk_mppi": Scenario("행인 이동 + MPPI 전체 배송", ("walkers:=true", "decor:=true", "controller:=mppi")),
    # Same, but the walkers start when the robot leaves the pharmacy, so passerby_1 meets it head-on in the
    # corridor at the same point every run (walk_* start on to_pharmacy and the meeting point drifted).
    # 4 walkers instead of 2: same scenarios with --extra layout:=hospital_lobby_crowd_layout.yaml.
    "walkfix_rpp": Scenario("행인 이동(약국 출발 시 시작) + RPP 전체 배송",
                            ("walkers:=true", "walkers_start:=to_waiting_room", "decor:=true", "controller:=rpp")),
    "walkfix_mppi": Scenario("행인 이동(약국 출발 시 시작) + MPPI 전체 배송",
                             ("walkers:=true", "walkers_start:=to_waiting_room", "decor:=true", "controller:=mppi")),
    # Improvement A: walkfix + wider inflation (0.9 m, scaling 2.0) for both controllers.
    "wide_rpp": Scenario("행인 이동(약국 출발 시 시작) + 여유 거리 확대 + RPP 전체 배송",
                         ("walkers:=true", "walkers_start:=to_waiting_room", "decor:=true", "controller:=rpp",
                          "nav2_extra:=nav2_wide_inflation.yaml")),
    "wide_mppi": Scenario("행인 이동(약국 출발 시 시작) + 여유 거리 확대 + MPPI 전체 배송",
                          ("walkers:=true", "walkers_start:=to_waiting_room", "decor:=true", "controller:=mppi",
                           "nav2_extra:=nav2_wide_inflation.yaml")),
    "coverage_cost": Scenario("coverage_cost 탐색 전략 전체 배송", ("search_strategy:=coverage_cost",)),
    "prep_timeout": Scenario(
        "조제 시간 초과 실패 경로: 약국 조제 600 s, 미션 대기 한도 30 s → failed 후 출발점 복귀",
        ("prep_time_s:=600.0", "prep_timeout_s:=30.0"), "failed", "preparation_timeout", expect_return=True),
    "late_nav2": Scenario(
        "Nav2 늦은 시작 주입: 시작 직전 주행 그룹 RESET, 시작 8 s 뒤 감시 노드처럼 직접 configure·activate"
        " → 미션이 nav2_settle_s만큼 기다린 뒤 배송 완료",
        env={"PRE_START_HOOK": f"{INJECT} reset",
             "POST_START_HOOK": f"sleep 8 && {INJECT} direct-up"}, expect_nav2_wait_s=LATE_NAV2_MIN_WAIT_S),
    "late_nav2_nosettle": Scenario(
        "late_nav2와 같은 주입에서 미션의 대기(nav2_settle_s)를 끔 → 막 켜진 bt_navigator가 첫 목표를"
        " 'Initial robot pose is not available'로 중단해도 주행 재시도(nav_retry_delay_s 2 s)로 배송 완료",
        ("nav2_settle_s:=0.0",),
        env={"PRE_START_HOOK": f"{INJECT} reset",
             "POST_START_HOOK": f"sleep 8 && {INJECT} direct-up"}, expect_nav2_wait_s=LATE_NAV2_MIN_WAIT_S),
}


def demo_args(path: Path = DEMO_ARGS_FILE) -> List[str]:
    """Launch arguments of the unified demo configuration (one per line, # comments)."""
    if not path.exists():
        return []
    return [ln.strip() for ln in path.read_text(encoding="utf-8").splitlines()
            if ln.strip() and not ln.strip().startswith("#")]


def merge_args(*groups) -> List[str]:
    """key:=value lists merged left to right; a later group overrides the same key, order of first use kept.
    ``key:=`` (empty value) removes the key: ros2 launch rejects empty values (2026-12-07, RPP runs died)."""
    merged: Dict[str, str] = {}
    for group in groups:
        for arg in group:
            key, sep, value = arg.partition(":=")
            merged[key if sep else arg] = arg
            if sep and value == "":
                merged.pop(key)
    return list(merged.values())


def run_once(name: str, scenario: Scenario, extra: List[str], env_over: Dict[str, str], log,
             base: Optional[List[str]] = None) -> RunRecord:
    env = dict(os.environ, **scenario.env, **env_over)
    cmd = ["bash", str(RUN_SCRIPT), *merge_args(base or [], scenario.launch_args, extra)]
    log(f"[{name}] {' '.join(shlex.quote(c) for c in cmd)}")
    t0 = time.monotonic()
    proc = subprocess.run(cmd, cwd=ROOT, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    m = re.search(r"^out=(\S+)", proc.stdout, re.M)
    if not m:
        rec = RunRecord(run_dir="?")
        rec.notes.append(f"run_delivery_demo.sh printed no out= line (exit {proc.returncode})")
        log(proc.stdout[-2000:])
        return rec
    run_dir = Path(m.group(1))
    (run_dir / "harness.out").write_text(proc.stdout)
    rec = parse_run(run_dir)
    if proc.returncode != 0:
        rec.notes.append(f"run_delivery_demo.sh exit {proc.returncode}")
    log(f"[{name}] {run_dir.name}: {rec.state} {rec.reason} mission={rec.mission_s}s "
        f"return={rec.return_result} {rec.return_s}s ({time.monotonic() - t0:.0f} s wall)")
    return rec


def write_outputs(out: Path, rows: List[Tuple[str, RunRecord]]) -> None:
    out.mkdir(parents=True, exist_ok=True)
    fields = ["scenario", "expected_ok"] + list(RunRecord(run_dir="").row().keys())
    with open(out / "runs.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for name, rec in rows:
            sc = SCENARIOS.get(name)
            ok = check_expectation(rec, sc.expectation) if sc else ""
            w.writerow({"scenario": name, "expected_ok": ok, **rec.row()})
    parts = [f"# 배송 데모 하네스 결과 — {datetime.now():%Y-%m-%d %H:%M}", ""]
    for name in dict.fromkeys(n for n, _ in rows):
        recs = [r for n, r in rows if n == name]
        sc = SCENARIOS.get(name, Scenario(name))
        args = " ".join(sorted({r.args for r in recs if r.args}))
        parts += [f"## {name}", "", sc.description + (f" (`{args}`)" if args else ""), "",
                  summarize(recs, sc.expectation), ""]
    (out / "summary.md").write_text("\n".join(parts), encoding="utf-8")


def exit_code(rows: List[Tuple[str, RunRecord]], scenarios: Dict[str, Scenario]) -> int:
    """0 only if there was at least one run and every run met its scenario's expectation."""
    if not rows:
        return 1
    return 0 if all(check_expectation(rec, scenarios[name].expectation) for name, rec in rows) else 1


def main(argv: Optional[List[str]] = None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("scenarios", nargs="*", help="scenario names (see --list)")
    p.add_argument("--runs", type=int, default=1, help="runs per scenario")
    p.add_argument("--extra", action="append", default=[], help="extra launch argument, e.g. layout:=...")
    p.add_argument("--warmup", type=int, help="WARMUP for run_delivery_demo.sh (s)")
    p.add_argument("--no-demo-base", action="store_true",
                   help="do not start from scripts/sim/demo_args.txt (the unified demo configuration, default)")
    p.add_argument("--out", type=Path, help="output directory (default results/demo/<timestamp>)")
    p.add_argument("--list", action="store_true", help="list scenarios and exit")
    p.add_argument("--parse-only", nargs="+", type=Path, metavar="RUN_DIR", help="summarize existing run dirs")
    p.add_argument("--expect", default="done", help="--parse-only: expected terminal state")
    p.add_argument("--expect-reason", default="", help="--parse-only: regex for the expected reason")
    p.add_argument("--expect-return", action="store_true", help="--parse-only: also require a successful return home")
    p.add_argument("--min-nav2-wait", type=float, help="--parse-only: require this Nav2 wait (s), e.g. late_nav2 runs")
    a = p.parse_args(argv)

    if a.list:
        for name, sc in SCENARIOS.items():
            print(f"{name:14s} {sc.description}\n{'':14s} launch: {' '.join(sc.launch_args) or '(기본)'}; "
                  f"기대: {sc.expectation.label()}")
        return 0
    if a.parse_only:
        recs = [parse_run(d) for d in a.parse_only if d.is_dir()]
        sc = Scenario("기존 실행 다시 요약", (), a.expect, a.expect_reason,
                      expect_return=a.expect_return, expect_nav2_wait_s=a.min_nav2_wait)
        print(summarize(recs, sc.expectation))
        if a.out:
            SCENARIOS.setdefault("parsed", sc)
            write_outputs(a.out, [("parsed", r) for r in recs])
        return exit_code([("parsed", r) for r in recs], {"parsed": sc})
    unknown = [s for s in a.scenarios if s not in SCENARIOS]
    if not a.scenarios or unknown:
        p.error(f"scenario required; unknown: {unknown}. Known: {', '.join(SCENARIOS)}")
    if not (ROOT / "ros2_ws/install/setup.bash").exists():
        p.error("ros2_ws/install/setup.bash 없음: 먼저 colcon build 하세요")

    out = a.out or ROOT / "results/demo" / datetime.now().strftime("%Y%m%d-%H%M%S")
    out.mkdir(parents=True, exist_ok=True)
    logf = open(out / "harness.log", "a", encoding="utf-8")

    def log(msg: str) -> None:
        line = f"{datetime.now():%H:%M:%S} {msg}"
        print(line, flush=True)
        logf.write(line + "\n")
        logf.flush()

    env_over = {"WARMUP": str(a.warmup)} if a.warmup else {}
    if not a.no_demo_base:
        env_over["NEXT_PATIENT"] = "1"   # demo ending: reset + next patient's QR after the return (run_delivery_demo.sh)
    rows: List[Tuple[str, RunRecord]] = []
    base = [] if a.no_demo_base else demo_args()
    log(f"out={out} scenarios={a.scenarios} runs={a.runs} base={base} extra={a.extra}")
    try:
        for name in a.scenarios:
            for i in range(a.runs):
                log(f"[{name}] run {i + 1}/{a.runs}")
                rows.append((name, run_once(name, SCENARIOS[name], a.extra, env_over, log, base)))
                write_outputs(out, rows)   # keep partial results if the server dies mid-batch
    except KeyboardInterrupt:
        log("interrupted; partial results kept")
        interrupted = True
    else:
        interrupted = False
    write_outputs(out, rows)
    print((out / "summary.md").read_text(encoding="utf-8"))
    return 130 if interrupted else exit_code(rows, SCENARIOS)


if __name__ == "__main__":
    sys.exit(main())
