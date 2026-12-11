"""Copies a saved map as a solid world, its unmapped space made wall, for the
simulator to explore: a saved map is open to unmapped space wherever the LiDAR
saw past something, and there the simulator's robot would drive off into
nothing. Unmapped specks in open floor, which SLAM's rays leave, stay floor, as
the planner takes them (frontiers.hpp). Maps are map_saver's .yaml and .pgm,
named without the extension.
Run: python3 tools/solid_world.py ~/maps/room ~/maps/room-solid"""
import os
import sys

import numpy as np

from map_files import FREE, OCCUPIED, UNMAPPED, read_map, write_map_like

SPECK_FREE_NEIGHBOURS = 5  # as frontiers.hpp's kSpeckFreeNeighbours


def solid_world(pixels):
    """The image, top row first, with unmapped cells wall, but for specks with
    at least SPECK_FREE_NEIGHBOURS free cells of their 8 neighbours."""
    height, width = pixels.shape
    free = np.pad(pixels == FREE, 1)
    free_neighbours = sum(free[1 + d_row:1 + d_row + height, 1 + d_col:1 + d_col + width]
                          for d_row in (-1, 0, 1) for d_col in (-1, 0, 1)
                          if (d_row, d_col) != (0, 0))
    result = pixels.copy()
    unmapped = pixels == UNMAPPED
    result[unmapped & (free_neighbours >= SPECK_FREE_NEIGHBOURS)] = FREE
    result[unmapped & (free_neighbours < SPECK_FREE_NEIGHBOURS)] = OCCUPIED
    return result


def write_solid_world(source, destination):
    """Writes the solid copy; how many cells became wall."""
    before, _, _ = read_map(source)
    after = solid_world(before)
    write_map_like(source, destination, after)
    return int(((after == OCCUPIED) & (before != OCCUPIED)).sum())


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    source, destination = (os.path.expanduser(p) for p in sys.argv[1:3])
    cells = write_solid_world(source, destination)
    print(f"{destination}.yaml: {cells} unmapped cells made wall")


if __name__ == "__main__":
    main()
