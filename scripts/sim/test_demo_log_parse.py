"""Unit tests for demo_log_parse with synthetic launch logs (line shapes copied from server runs)."""
import demo_log_parse
from demo_log_parse import Expectation, check_expectation, failed_expectations, parse_run, summarize

DID = "DLV-20261122-174923-2ec970"


def m(t, text):
    return f"[mission_node-12] [INFO] [{t:.6f}] [delivery_mission]: {text}"


def bt(t, text):
    return f"[bt_navigator-19] [INFO] [{t:.6f}] [bt_navigator]: {text}"


def app(t, text):
    return f"[appearance_node-10] [INFO] [{t:.6f}] [appearance]: {text}"


DONE_LOG = [
    m(100.0, "ready: call /delivery/start"),
    m(110.0, "[-] scan_prescription "),
    m(110.2, f"[{DID}] register_appearance "),
    app(110.3, f"registered {DID}: parts=('upper', 'lower') -> /x"),
    m(110.4, f"[{DID}] to_pharmacy "),
    m(110.4, "nav#1 pharmacy -> pharmacy (10.60, 6.90)"),
    m(110.5, "nav#1 waiting for Nav2 (/bt_navigator/get_state = active)"),
    m(110.6, "nav#1 Nav2 ready"),
    m(160.0, f"[{DID}] search_move point=obs_1 round=0"),
    app(171.0, f"find {DID}: hold below_min_score best=0.185 margin=0.010 n=2"),
    m(172.0, f"[{DID}] search_move point=obs_2 round=0"),
    app(184.0, f"find {DID}: match ok best=0.894 margin=0.700 n=2"),
    app(189.0, f"find {DID}: match ok best=0.900 margin=nan n=1"),
    m(240.9, f"[{DID}] done virtual_handover"),
    m(240.9, "nav#7 return_home -> home (0.50, 1.50)"),
    bt(241.0, "Begin navigating from current location (3.10, 7.20) to (0.50, 1.50)"),
    bt(277.7, "Goal succeeded"),
    "[ERROR] [gz-1]: process has died [pid 1, exit code -11, cmd 'gz sim']",
]


def write_run(tmp_path, name, lines, summary=None, args=""):
    d = tmp_path / name
    d.mkdir()
    (d / "launch.log").write_text("\n".join(lines) + "\n")
    (d / "env.txt").write_text(f"out={d} args={args} ROS_DOMAIN_ID=126 GZ_PARTITION=x\n")
    if summary is not None:
        (d / "summary.txt").write_text(summary)
    return d


def test_done_run(tmp_path):
    rec = parse_run(write_run(tmp_path, "done", DONE_LOG, args="controller:=rpp"))
    assert (rec.state, rec.reason, rec.delivery_id) == ("done", "virtual_handover", DID)
    assert rec.args == "controller:=rpp"
    assert rec.mission_s == 130.9
    assert rec.nav2_wait_s == 0.1 and rec.nav2_settle_s == 0.0
    assert rec.search_points == "obs_1>obs_2"
    assert rec.first_hold_best == 0.185
    assert rec.match_scores == "0.894 0.900"
    assert (rec.return_result, rec.return_s) == ("succeeded", 36.8)
    assert rec.launch_died == ""            # gz -11 after the terminal state is the cleanup
    assert check_expectation(rec, "done", "virtual_handover")
    assert not check_expectation(rec, "failed")


def test_summary_line_adds_return_distance(tmp_path):
    summary = "== 결과: state: done reason: virtual_handover\n== 복귀: succeeded 36.9 s AMCL (0.52, 1.47), 목표까지 0.036 m\n"
    rec = parse_run(write_run(tmp_path, "done2", DONE_LOG, summary))
    assert (rec.return_result, rec.return_s, rec.return_err_m) == ("succeeded", 36.8, 0.036)


def test_summary_line_does_not_override_launch_log(tmp_path):
    # summary.txt written by an older run_delivery_demo.sh took the first result after return_home.
    summary = "== 복귀: canceled 0.1 s\n"
    rec = parse_run(write_run(tmp_path, "done3", DONE_LOG, summary))
    assert (rec.return_result, rec.return_s, rec.return_err_m) == ("succeeded", 36.8, None)


def test_late_nav2_failure(tmp_path):
    lines = [
        "[controller_server-16] [WARN] [1.0] [controller_server.rclcpp]: failed to send response to "
        "/controller_server/change_state (timeout): client will not receive response",
        m(10.0, "[-] scan_prescription "),
        m(10.1, f"[{DID}] to_pharmacy "),
        m(10.1, "nav#1 waiting for Nav2 (/bt_navigator/get_state = active)"),
        "[nav2_bringup_watchdog.py-21] [WARN] [26.0] [nav2_bringup_watchdog]: navigation: controller_server inactive -> transition 3",
        m(29.2, "nav#1 Nav2 ready"),
        "[bt_navigator-19] [ERROR] [29.3] [bt_navigator]: Initial robot pose is not available.",
        "[bt_navigator-19] [ERROR] [29.4] [bt_navigator]: Initial robot pose is not available.",
        m(29.5, f"[{DID}] failed nav_failed:pharmacy:status=6"),
        m(29.5, "nav#3 return_home -> home (0.50, 1.50)"),
        "[bt_navigator-19] [WARN] [29.6] [bt_navigator]: [navigate_to_pose] [ActionServer] Aborting handle.",
    ]
    rec = parse_run(write_run(tmp_path, "fail", lines))
    assert (rec.state, rec.reason) == ("failed", "nav_failed:pharmacy:status=6")
    assert rec.mission_s == 19.5 and rec.nav2_wait_s == 19.1
    assert rec.change_state_lost == "controller_server"
    assert rec.watchdog_groups == "navigation"
    assert rec.pose_not_available == 2
    assert rec.return_result == "no_result"


def test_settle_and_death_before_end(tmp_path):
    lines = [
        m(10.0, "[-] scan_prescription "),
        m(10.1, "nav#1 waiting for Nav2 (/bt_navigator/get_state = active)"),
        m(23.0, "nav#1 Nav2 ready, settling 3.0 s"),
        "[ERROR] [appearance_node-10]: process has died [pid 5, exit code 1, cmd 'x']",
    ]
    rec = parse_run(write_run(tmp_path, "died", lines))
    assert rec.state == "unknown" and rec.nav2_settle_s == 3.0 and rec.nav2_wait_s == 12.9
    assert rec.launch_died == "appearance_node(1)"
    assert "no terminal state" in "; ".join(rec.notes)


def test_missing_log(tmp_path):
    d = tmp_path / "empty"
    d.mkdir()
    rec = parse_run(d)
    assert rec.state == "unknown" and rec.notes == ["no launch.log"]


def test_summarize_counts(tmp_path):
    ok = parse_run(write_run(tmp_path, "a", DONE_LOG))
    bad_lines = [m(1.0, "[-] scan_prescription "), m(2.0, f"[{DID}] failed preparation_timeout")]
    bad = parse_run(write_run(tmp_path, "b", bad_lines))
    text = summarize([ok, bad], "done", "virtual_handover")
    assert "| 기대 결과 `done` virtual_handover | 1 / 2 |" in text
    assert "`failed preparation_timeout` 1" in text
    assert "- `b`: `failed preparation_timeout`" in text
    text2 = summarize([bad], "failed", "preparation_timeout")
    assert "| 1 / 1 |" in text2 and "기대와 다른" not in text2


def test_passerby_distance_and_recoveries_until_terminal(tmp_path):
    walker = "[passerby_walker.py-9] [INFO] [{:.6f}] [passerby_walker]: passerby_dist {}"
    beh = "[behavior_server-17] [INFO] [{:.6f}] [behavior_server]: Running {}"
    lines = DONE_LOG[:6] + [
        walker.format(120.0, "passerby_1: min=infm paused=0.0s passerby_2: min=3.10m paused=0.0s"),
        beh.format(125.0, "spin"),
        walker.format(130.0, "passerby_1: min=1.25m paused=0.5s passerby_2: min=0.95m paused=1.0s"),
    ] + DONE_LOG[6:-3] + [
        DONE_LOG[-3],
        walker.format(250.0, "passerby_1: min=0.40m paused=9.0s passerby_2: min=0.95m paused=1.0s"),
        beh.format(251.0, "backup"),
    ] + DONE_LOG[-2:]
    rec = parse_run(write_run(tmp_path, "walk", lines))
    assert rec.state == "done"
    assert rec.passerby_min_m == 0.95          # lines after `done` (return home) are ignored
    assert rec.passerby_paused_s == 1.5
    assert rec.recoveries == "spin"
    assert "행인 최소 거리" in summarize([rec])


PREP_TIMEOUT_START = [
    m(10.0, "[-] scan_prescription "),
    m(10.2, f"[{DID}] to_pharmacy "),
    m(10.2, "nav#1 pharmacy -> pharmacy (10.60, 6.90)"),
    m(10.3, "nav#1 waiting for Nav2 (/bt_navigator/get_state = active)"),
    m(10.3, "nav#1 Nav2 ready"),
    bt(10.4, "Begin navigating from current location (0.50, 1.50) to (10.60, 6.90)"),
    bt(60.0, "Goal succeeded"),
    m(60.1, f"[{DID}] wait_ready "),
    m(91.0, f"[{DID}] failed preparation_timeout"),
    m(91.0, "nav#2 return_home -> home (0.50, 1.50)"),
]
PREP = Expectation("failed", "preparation_timeout", require_return=True)


def test_cancelled_earlier_goal_is_not_the_return_result(tmp_path):
    lines = PREP_TIMEOUT_START + [
        bt(91.1, "Goal canceled"),       # an earlier goal ending after the return_home line
        bt(91.2, "Begin navigating from current location (10.60, 6.90) to (0.50, 1.50)"),
        bt(145.5, "Goal succeeded"),
    ]
    rec = parse_run(write_run(tmp_path, "prep_ok", lines))
    assert (rec.return_result, rec.return_s) == ("succeeded", 54.5)
    assert check_expectation(rec, PREP)


def test_prep_timeout_needs_a_successful_return(tmp_path):
    lines = PREP_TIMEOUT_START + [
        bt(91.2, "Begin navigating from current location (10.60, 6.90) to (0.50, 1.50)"),
        bt(95.0, "Goal canceled"),
    ]
    rec = parse_run(write_run(tmp_path, "prep_bad", lines))
    assert rec.return_result == "canceled"
    assert check_expectation(rec, "failed", "preparation_timeout")   # terminal state alone still matches
    assert not check_expectation(rec, PREP)
    assert failed_expectations(rec, PREP) == ["복귀 canceled"]
    assert "| 기대 결과 `failed` preparation_timeout + 복귀 성공 | 0 / 1 |" in summarize([rec], PREP)
    norun = parse_run(write_run(tmp_path, "prep_none", PREP_TIMEOUT_START))
    assert norun.return_result == "no_result" and not check_expectation(norun, PREP)


def test_late_nav2_needs_the_injection(tmp_path):
    late = Expectation("done", "virtual_handover", min_nav2_wait_s=2.0)
    rec = parse_run(write_run(tmp_path, "not_injected", DONE_LOG))   # Nav2 ready after 0.1 s
    assert check_expectation(rec, "done", "virtual_handover")
    assert failed_expectations(rec, late) == ["Nav2 대기 0.1 s (주입 미적용)"]
    d = write_run(tmp_path, "hook_failed", DONE_LOG)
    (d / "hook.log").write_text("== pre-start: x reset\nRuntimeError: no response\n== pre-start exit=1\n"
                                "== post-start: sleep 8 && x direct-up\n== post-start exit=0\n")
    rec = parse_run(d)
    assert rec.hook_failed == "pre-start(1)"
    assert not check_expectation(rec, "done", "virtual_handover")    # a failed hook fails any scenario
    assert "실패 주입 명령 실패 pre-start(1)" in summarize([rec], late)


def test_return_cli(tmp_path, capsys):
    d = write_run(tmp_path, "cli", DONE_LOG)
    assert demo_log_parse.main(["--return", str(d / "launch.log")]) == 0
    assert capsys.readouterr().out.split() == ["succeeded", "240.900", "277.700"]
    pending = write_run(tmp_path, "pending", DONE_LOG[:-2])
    demo_log_parse.main(["--return", str(pending / "launch.log")])
    assert capsys.readouterr().out == ""
