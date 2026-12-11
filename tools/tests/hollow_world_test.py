import numpy as np
import pytest

from hollow_world import grown, hollow_world, joined_to
from map_files import FREE, OCCUPIED, UNMAPPED


def room_with_furniture():
    """A 40 x 40 cell map: a 30 x 30 room, with an unmapped 9 x 9 block in it."""
    pixels = np.full((40, 40), UNMAPPED, dtype=np.uint8)
    pixels[5:35, 5:35] = FREE
    pixels[20:29, 20:29] = UNMAPPED
    return pixels


def test_furniture_is_hollow_behind_a_wall_two_cells_thick():
    world = hollow_world(room_with_furniture(), 10, 10, gap_share=0.0)
    across = world[24, 18:31]
    assert (across[[2, 3, 9, 10]] == OCCUPIED).all()
    assert (across[[0, 1, 4, 5, 6, 7, 8, 11, 12]] == FREE).all()


def test_the_room_is_closed_without_gaps():
    world = hollow_world(room_with_furniture(), 10, 10, gap_share=0.0)
    inside = joined_to(world == FREE, 10, 10)
    assert not inside[24, 24] and not inside[1, 1]


def test_gaps_go_right_through_the_wall():
    world = hollow_world(room_with_furniture(), 10, 10, gap_share=1.0)
    assert joined_to(world == FREE, 10, 10)[24, 24]


def test_floor_seen_through_a_narrow_gap_isnt_room():
    pixels = room_with_furniture()
    pixels[12, 35:38] = FREE
    world = hollow_world(pixels, 10, 10, gap_share=0.0)
    assert world[12, 36] == OCCUPIED


def test_refuses_a_start_beside_something():
    with pytest.raises(ValueError):
        hollow_world(room_with_furniture(), 6, 6)


def test_grows_a_mask_by_cells():
    mask = np.zeros((5, 5), dtype=bool)
    mask[2, 2] = True
    assert grown(mask).sum() == 9
