import math

import numpy as np

from exact_scan import exact_ranges

RESOLUTION_M = 0.05
ORIGIN = (-1.0, -1.0)


def grid_with(*cells):
    """A 40 x 40 cell map, origin (-1, -1), with the given (col, row) occupied."""
    occupied = np.zeros((40, 40), dtype=bool)
    for col, row in cells:
        occupied[row, col] = True
    return occupied


def test_measures_to_a_walls_face_within_a_millimetre():
    wall = grid_with(*[(30, row) for row in range(40)])  # its face at x 0.5
    ranges = exact_ranges(wall, ORIGIN, RESOLUTION_M, 0.123, 0.0, np.array([0.0]), 3.0)
    assert abs(ranges[0] - (0.5 - 0.123)) <= 0.001


def test_hits_a_lone_cell_at_its_corner():
    # The simulator's own can step past a corner cell a beam only grazes.
    cell = grid_with((30, 30))  # from (0.5, 0.5) to (0.55, 0.55)
    ranges = exact_ranges(cell, ORIGIN, RESOLUTION_M, 0.0, 0.0, np.array([math.pi / 4]), 3.0)
    assert abs(ranges[0] - math.hypot(0.5, 0.5)) <= 0.003


def test_is_infinite_with_nothing_within_range():
    wall = grid_with(*[(30, row) for row in range(40)])
    ranges = exact_ranges(wall, ORIGIN, RESOLUTION_M, 0.0, 0.0, np.array([0.0, math.pi]), 0.4)
    assert np.isinf(ranges).all()
