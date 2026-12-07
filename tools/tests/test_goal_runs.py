import math

import pytest

from goal_runs import (STILL_S, RunTracker, is_stack_listening, read_goals,
                       result_row, yaw_error_deg)


def drive(tracker, points, start_s=0.0, period_s=0.05):
    for i, point in enumerate(points):
        x, y, yaw = point if len(point) == 3 else (*point, 0.0)
        tracker.feed(start_s + i * period_s, x, y, yaw)


def test_path_length_adds_up_each_step():
    tracker = RunTracker(1.0, 0.0)
    drive(tracker, [(0.0, 0.0), (0.3, 0.4), (0.3, 1.4)])
    assert tracker.path_m == pytest.approx(1.5)


def test_arrives_once_still_near_the_goal():
    tracker = RunTracker(1.0, 0.0)
    still = int(STILL_S / 0.05) + 1
    drive(tracker, [(0.5, 0.0), (0.9, 0.0)] + [(0.95, 0.0)] * still)
    assert tracker.has_arrived()


def test_moving_near_the_goal_is_not_arriving():
    tracker = RunTracker(1.0, 0.0)
    drive(tracker, [(0.9 + 0.01 * i, 0.0) for i in range(40)])
    assert not tracker.has_arrived()


def test_creeping_at_approach_speed_is_not_arriving():
    tracker = RunTracker(1.0, 0.0)
    # 0.05 m/s, both followers' slowest approach: 2.5 mm a pose.
    drive(tracker, [(0.92 + 0.0025 * i, 0.0) for i in range(30)])
    assert not tracker.has_arrived()


def test_turning_on_the_spot_at_the_goal_is_not_arriving():
    tracker = RunTracker(1.0, 0.0)
    drive(tracker, [(0.97, 0.0, 0.05 * i) for i in range(40)])
    assert not tracker.has_arrived()


def test_still_but_far_from_the_goal_is_not_arriving():
    tracker = RunTracker(1.0, 0.0)
    drive(tracker, [(0.5, 0.0)] * 40)
    assert tracker.is_still()
    assert not tracker.has_arrived()


def test_yaw_error_takes_the_short_way_round():
    assert yaw_error_deg(math.radians(179), math.radians(-179)) == \
        pytest.approx(2.0)


def test_reads_goals_in_radians(tmp_path):
    path = tmp_path / "goals.csv"
    path.write_text("goal,x_m,y_m,yaw_deg\n1,0.5,-1.0,90\n")
    assert read_goals(path) == [("1", 0.5, -1.0, pytest.approx(math.pi / 2))]


def test_result_row_measures_from_the_first_pose_to_the_last():
    tracker = RunTracker(1.0, 0.0)
    drive(tracker, [(0.0, 0.0, 0.0), (0.5, 0.0, 0.0),
                    (0.97, 0.0, math.radians(80))])
    assert result_row("1", math.radians(90), tracker, 12.3456) == {
        "goal": "1", "success": True, "time_s": 12.35, "path_m": 0.97,
        "straight_m": 1.0, "end_error_m": 0.03, "end_yaw_error_deg": 10.0}


def test_result_row_of_a_timed_out_run_has_no_time():
    tracker = RunTracker(1.0, 0.0)
    drive(tracker, [(0.0, 0.0), (0.2, 0.0)])
    row = result_row("2", 0.0, tracker, None)
    assert row["success"] is False
    assert row["time_s"] == ""


def test_sends_once_a_stacks_planner_is_matched():
    assert is_stack_listening(["planner"], 1)
    assert is_stack_listening(["bt_navigator", "recorder"], 2)


def test_waits_while_only_a_recorder_listens():
    assert not is_stack_listening(["recorder"], 1)


def test_waits_for_the_planner_seen_but_not_yet_matched():
    assert not is_stack_listening(["recorder", "planner"], 1)
