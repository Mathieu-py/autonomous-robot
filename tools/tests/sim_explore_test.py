import numpy as np
import pytest

from sim_explore import log_times_s, path_length_m, reachable_floor, retraced_share

LOG = """\
[planner_node-1] [INFO] [100.5] [planner]: Exploring
[follower_node-2] [INFO] [101.0] [follower]: Following a path of 7 poses
[planner_node-1] [INFO] [160.0] [planner]: No frontier left: going back to the start
"""


def there_and_back(there_s):
    """Rows of (time, x, y, yaw): 5 m along x at 10 cm a second, and the same
    way back, there_s after it set off."""
    out = [(t, 0.1 * t, 0.0, 0.0) for t in range(51)]
    return np.array(out + [(there_s + t, 5.0 - 0.1 * t, 0.0, 0.0) for t in range(51)])


def test_reads_a_runs_times_from_the_planners_log():
    assert log_times_s(LOG) == (100.5, 160.0, None)
    back = LOG + "[planner_node-1] [INFO] [171.2] [planner]: Explored, and back at the start\n"
    assert log_times_s(back) == (100.5, 160.0, 171.2)


def test_giving_up_on_the_way_back_isnt_back():
    stuck = LOG + ("[planner_node-1] [WARN] [230.0] [planner]: "
                   "Explored, but couldn't get back to the start\n")
    assert log_times_s(stuck)[2] is None


def test_measures_the_path():
    assert path_length_m(there_and_back(60.0)) == pytest.approx(10.0)


def test_the_way_back_is_retraced_but_the_way_there_isnt():
    track = there_and_back(60.0)
    assert retraced_share(track[:51]) == 0.0
    assert retraced_share(track[51:]) == 0.0  # alone, it's new
    assert retraced_share(track) == pytest.approx(0.45, abs=0.06)


def test_floor_past_a_gap_narrower_than_the_robot_isnt_reachable():
    occupied = np.zeros((40, 40), dtype=bool)
    occupied[:, 20] = True
    occupied[18:21, 20] = False  # 15 cm
    reachable = reachable_floor(occupied, 0.05, 20, 5)
    assert reachable[20, 5] and not reachable[20, 35]
    occupied[14:26, 20] = False  # 60 cm
    assert reachable_floor(occupied, 0.05, 20, 5)[20, 35]
