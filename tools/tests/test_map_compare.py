import math

import numpy as np

from add_box import OCCUPIED
from map_compare import compare
from seal_map import FREE, UNMAPPED

RESOLUTION_M = 0.05


def room(origin, unmapped_cols=0):
    """A 3 x 2 m room with an L-shaped wall inside, bottom row first, on a map
    one cell bigger all round; its first unmapped_cols columns unmapped."""
    cells = np.full((42, 62), UNMAPPED, dtype=np.uint8)
    cells[1:41, 1:61] = OCCUPIED
    cells[2:40, 2:60] = FREE
    cells[10:30, 30] = OCCUPIED
    cells[10, 30:45] = OCCUPIED
    cells[:, :unmapped_cols] = UNMAPPED
    return cells, np.array(origin, dtype=float), RESOLUTION_M


def test_finds_a_map_that_matches_its_reference_exactly():
    turn_rad, shift, coverage, distances = compare(room((-1.0, -1.0)), room((-1.0, -1.0)))
    assert abs(turn_rad) < 1e-6
    assert np.abs(shift).max() < 1e-6
    assert coverage == 1.0
    assert distances.max() < 1e-6


def test_fits_a_map_in_another_frame_back_onto_its_reference():
    # The same room, its map's origin 7 cm and 4 cm off.
    turn_rad, shift, coverage, distances = compare(room((-0.93, -1.04)), room((-1.0, -1.0)))
    assert abs(turn_rad) < math.radians(0.1)
    assert np.allclose(shift, [-0.07, 0.04], atol=0.005)
    assert coverage == 1.0
    assert np.median(distances) < 0.005


def test_counts_floor_the_explored_map_hasnt_seen():
    _, _, coverage, _ = compare(room((-1.0, -1.0), unmapped_cols=31), room((-1.0, -1.0)))
    floor_cols = np.arange(2, 60)
    seen = (floor_cols >= 31).sum() / len(floor_cols)
    assert abs(coverage - seen) < 0.03  # the inner wall's cells aren't floor
