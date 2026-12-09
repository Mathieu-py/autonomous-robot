"""Copies a saved map with its unmapped space made wall, for the simulator to
explore: a saved map is open to unmapped space wherever the LiDAR saw past
something, and there the simulator's robot would drive off into nothing.
Unmapped specks in open floor, which SLAM's rays leave, stay floor, as the
planner takes them (frontiers.hpp). Maps are map_saver's .yaml and .pgm, named
without the extension.
Run: python3 tools/seal_map.py ~/maps/room ~/maps/room-sealed"""
import os
import sys

import numpy as np

from add_box import OCCUPIED, read_pgm, read_yaml_fields, write_pgm

FREE = 254  # map_saver's trinary image
UNMAPPED = 205
SPECK_FREE_NEIGHBOURS = 5  # as frontiers.hpp's kSpeckFreeNeighbours


def sealed(pixels):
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


def seal_map(source, destination):
    """Writes the sealed copy; how many cells became wall."""
    with open(source + ".yaml") as f:
        yaml_text = f.read()
    fields = read_yaml_fields(yaml_text)
    image = os.path.join(os.path.dirname(source + ".yaml"), fields["image"])
    with open(image, "rb") as f:
        width, height, maxval, pixels = read_pgm(f.read())
    before = np.frombuffer(bytes(pixels), dtype=np.uint8).reshape(height, width)
    after = sealed(before)
    with open(destination + ".pgm", "wb") as f:
        f.write(write_pgm(width, height, maxval, bytearray(after.tobytes())))
    new_image = os.path.basename(destination) + ".pgm"
    with open(destination + ".yaml", "w") as f:
        f.write("\n".join(f"image: {new_image}" if line.startswith("image:") else line
                          for line in yaml_text.splitlines()) + "\n")
    return int(((after == OCCUPIED) & (before != OCCUPIED)).sum())


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    source, destination = (os.path.expanduser(p) for p in sys.argv[1:3])
    cells = seal_map(source, destination)
    print(f"{destination}.yaml: {cells} unmapped cells made wall")


if __name__ == "__main__":
    main()
