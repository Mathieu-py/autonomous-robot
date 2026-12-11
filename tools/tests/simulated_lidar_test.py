import math

import numpy as np

from simulated_lidar import BOX_SIZE_M, draw_box, exact_ranges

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


def test_measures_to_each_wall_of_a_room_all_round():
    edges = [(c, r) for c in range(40) for r in range(40) if c in (5, 34) or r in (5, 34)]
    room = grid_with(*edges)  # faces at -0.70 and 0.70 on both axes
    laser_x, laser_y = 0.13, -0.21
    angles = np.linspace(-math.pi, math.pi, 73)
    ranges = exact_ranges(room, ORIGIN, RESOLUTION_M, laser_x, laser_y, angles, 3.0)
    for angle, measured in zip(angles, ranges):
        dx, dy = math.cos(angle), math.sin(angle)
        to_x = ((0.7 if dx > 0 else -0.7) - laser_x) / dx if abs(dx) > 1e-12 else math.inf
        to_y = ((0.7 if dy > 0 else -0.7) - laser_y) / dy if abs(dy) > 1e-12 else math.inf
        assert abs(measured - min(to_x, to_y)) <= 1e-9


def test_sees_a_box_drawn_in():
    occupied = grid_with()
    cells = draw_box(occupied, ORIGIN, RESOLUTION_M, 0.5, 0.0)
    assert cells == 36  # 6 x 6 cells of 5 cm
    ranges = exact_ranges(occupied, ORIGIN, RESOLUTION_M, 0.0, 0.0, np.array([0.0]), 3.0)
    assert abs(ranges[0] - (0.5 - BOX_SIZE_M / 2)) <= 0.001
