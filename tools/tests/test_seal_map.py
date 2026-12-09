import numpy as np

from add_box import OCCUPIED
from seal_map import FREE, UNMAPPED, sealed


def floor_with_unmapped(*cells):
    """A 9 x 9 cell floor with the given (col, row) unmapped."""
    pixels = np.full((9, 9), FREE, dtype=np.uint8)
    for col, row in cells:
        pixels[row, col] = UNMAPPED
    return pixels


def test_keeps_a_speck_in_open_floor_floor():
    assert sealed(floor_with_unmapped((4, 4)))[4, 4] == FREE


def test_walls_off_unmapped_space():
    pixels = floor_with_unmapped(*[(col, row) for col in range(5, 9) for row in range(9)])
    result = sealed(pixels)
    assert (result[:, 5:] == OCCUPIED).all()
    assert (result[:, :5] == FREE).all()


def test_leaves_walls_and_floor_as_they_were():
    pixels = floor_with_unmapped()
    pixels[2, 3] = OCCUPIED
    assert (sealed(pixels) == pixels).all()
