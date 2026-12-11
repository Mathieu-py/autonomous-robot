import math

import numpy as np
import pytest

from scan_lag import TURN_MARGIN_S, best_offset_s, scan_headings, turning_spans
from standing_drift_test import room_points, turned


def track_turning(turn_rate_radps, still_s, turn_s, period_s=0.02):
    """(stamp, x, y, yaw) rows: still, turning on the spot, still again."""
    stamps = np.arange(0.0, 2 * still_s + turn_s, period_s)
    yaw = turn_rate_radps * np.clip(stamps - still_s, 0.0, turn_s)
    return np.column_stack([stamps, np.zeros_like(stamps), np.zeros_like(stamps), yaw])


def test_a_turn_spans_its_turning_and_a_margin_either_side():
    spans = turning_spans(track_turning(1.0, still_s=2.0, turn_s=3.0))
    assert len(spans) == 1
    assert spans[0] == pytest.approx((2.0 - TURN_MARGIN_S, 5.0 + TURN_MARGIN_S), abs=0.05)


def test_a_short_turn_is_left_out():
    assert turning_spans(track_turning(1.0, still_s=2.0, turn_s=0.5)) == []


def test_headings_add_up_the_turns_between_scans():
    room = room_points(0.0)
    turns_deg = [0.0, 5.0, 11.0, 18.0]
    # The room turns the other way, seen from the scanner.
    scans = [(i * 0.1, turned(room, -turn, np.zeros(2))) for i, turn in enumerate(turns_deg)]
    # The EKF's guess 1 degree out on every scan.
    track = np.array([(i * 0.1, 0.0, 0.0, math.radians(turn + 1.0 * i))
                      for i, turn in enumerate(turns_deg)])
    assert np.degrees(scan_headings(scans, track)) == pytest.approx(turns_deg, abs=0.05)


def test_the_best_offset_is_how_late_the_scans_were_taken():
    track = track_turning(1.0, still_s=1.0, turn_s=3.0)
    scan_stamps = np.arange(0.5, 4.5, 0.1)
    taken_s = scan_stamps + 0.08
    yaw = np.interp(taken_s, track[:, 0], track[:, 3])
    assert best_offset_s(scan_stamps, yaw - yaw[0], track) == pytest.approx(0.08, abs=0.003)
