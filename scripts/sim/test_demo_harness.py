"""demo_harness scenario expectations and exit codes (no ROS; synthetic run directories)."""
import demo_harness as H
from test_demo_log_parse import DONE_LOG, write_run


def test_failure_path_scenarios_check_more_than_the_terminal_state():
    assert H.SCENARIOS["prep_timeout"].expectation.require_return
    for name in ("late_nav2", "late_nav2_nosettle"):
        assert H.SCENARIOS[name].expectation.min_nav2_wait_s == H.LATE_NAV2_MIN_WAIT_S
    assert not H.SCENARIOS["normal"].expectation.require_return   # return is reported separately


def test_parse_only_exit_code(tmp_path, capsys):
    ok = write_run(tmp_path, "ok", DONE_LOG)
    assert H.main(["--parse-only", str(ok)]) == 0
    assert H.main(["--parse-only", str(ok), "--expect", "failed"]) == 1
    assert H.main(["--parse-only", str(ok), "--min-nav2-wait", "2"]) == 1     # Nav2 ready after 0.1 s
    assert H.main(["--parse-only", str(tmp_path / "missing")]) == 1           # nothing parsed
    capsys.readouterr()


def test_repeat_exit_code(tmp_path):
    ok = H.parse_run(write_run(tmp_path, "ok", DONE_LOG))
    assert H.exit_code([("normal", ok)], H.SCENARIOS) == 0
    assert H.exit_code([("normal", ok), ("prep_timeout", ok)], H.SCENARIOS) == 1
    assert H.exit_code([("late_nav2", ok)], H.SCENARIOS) == 1
    assert H.exit_code([], H.SCENARIOS) == 1



def test_merge_later_overrides_same_key():
    assert H.merge_args(["controller:=mppi", "llm:=true"], ("controller:=rpp",), ["x:=1"]) == \
        ["controller:=rpp", "llm:=true", "x:=1"]


def test_demo_args_file_is_the_unified_demo():
    args = H.demo_args()
    assert "robot:=turtlebot4_mast" in args and "controller:=mppi" in args
    assert all(":=" in a for a in args)


def test_merge_empty_value_removes_key():
    assert H.merge_args(["controller:=mppi", "nav2_extra:=x.yaml"], ["controller:=rpp", "nav2_extra:="]) == \
        ["controller:=rpp"]
