import math
from types import SimpleNamespace

import numpy as np
import pytest

from standing_drift import (DEPARTURE_MARGIN_S, SETTLE_S, moved_m, rigid_fit_m,
                            scan_points, standing_spans)


def room_points(first_m, spacing_m=0.02):
    """Points along the walls of a 4 x 3.5 m room with a box in one corner,
    every spacing_m from first_m along each wall, as a scan would see them."""
    corners = [(-1.5, -2.0), (2.5, -2.0), (2.5, 0.8), (1.8, 0.8), (1.8, 1.5),
               (-1.5, 1.5), (-1.5, -2.0)]
    points = []
    for (x0, y0), (x1, y1) in zip(corners, corners[1:]):
        length = math.hypot(x1 - x0, y1 - y0)
        for along in np.arange(first_m, length, spacing_m):
            points.append((x0 + (x1 - x0) * along / length,
                           y0 + (y1 - y0) * along / length))
    return np.array(points)


def turned(points, turn_deg, shift):
    turn = math.radians(turn_deg)
    rotation = np.array([[math.cos(turn), -math.sin(turn)],
                         [math.sin(turn), math.cos(turn)]])
    return points @ rotation.T + shift


def test_a_stand_runs_from_settled_until_the_next_path():
    assert standing_spans([10.0, 30.0], [5.0, 13.0, 40.0], 50.0) == \
        pytest.approx([(10.0 + SETTLE_S, 13.0 - DEPARTURE_MARGIN_S),
                       (30.0 + SETTLE_S, 40.0 - DEPARTURE_MARGIN_S)])


def test_the_last_stand_runs_to_the_end_of_the_recording():
    assert standing_spans([10.0], [5.0], 20.0) == \
        pytest.approx([(10.0 + SETTLE_S, 20.0)])


def test_a_stand_too_short_for_two_sets_of_scans_is_left_out():
    assert standing_spans([10.0], [11.0], 50.0) == []


def test_a_scan_keeps_only_its_real_ranges_near_enough():
    scan = SimpleNamespace(angle_min=0.0, angle_increment=math.pi / 2,
                           range_min=0.05,
                           ranges=[1.0, math.inf, 2.0, 0.01, 9.0, math.nan])
    assert scan_points(scan) == pytest.approx(np.array([[1.0, 0.0],
                                                        [-2.0, 0.0]]))


def test_the_scans_of_a_still_robot_fit_without_a_move():
    before = room_points(0.0)
    after = room_points(0.01)  # the same walls, other points on them
    assert rigid_fit_m(before, after) < 0.0005


def test_the_fit_finds_how_far_the_scanner_moved():
    before = room_points(0.0)
    after = turned(room_points(0.01), 1.0, np.array([0.02, -0.015]))
    assert rigid_fit_m(before, after) == pytest.approx(0.025, abs=0.001)


def test_a_track_moves_from_its_pose_at_the_start_to_its_pose_at_the_end():
    track = np.array([[0.0, 0.0, 0.0, 0.0],
                      [1.0, 0.0, 0.0, 0.0],
                      [2.0, 0.03, 0.04, 0.0],
                      [3.0, 0.06, 0.08, 0.0]])
    assert moved_m(track, 0.5, 2.0) == pytest.approx(0.05)


def test_a_track_ending_early_stops_at_its_last_pose():
    track = np.array([[0.0, 0.0, 0.0, 0.0], [1.0, 0.03, 0.04, 0.0]])
    assert moved_m(track, 0.0, 5.0) == pytest.approx(0.05)
