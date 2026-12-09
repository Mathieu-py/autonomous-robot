"""Compares a map the robot explored with a reference map of the same place:
how much of the reference's floor the explored map knows (coverage), and how
far the explored map's walls lie from the reference's (accuracy). The explored
map is first fitted onto the reference by its walls, as the two needn't share
a frame. Maps are map_saver's .yaml and .pgm, named without the extension.
Run: python3 tools/map_compare.py ~/maps/explored ~/maps/room"""
import os
import sys

import numpy as np

from add_box import OCCUPIED, read_pgm, read_yaml_fields
from seal_map import FREE, UNMAPPED
from standing_drift import nearest, rigid_fit, rotation_by


def load_map(map_base):
    """The image's cells, bottom row first, the map's origin and its cell size."""
    fields = read_yaml_fields(open(map_base + ".yaml").read())
    image = os.path.join(os.path.dirname(map_base), fields["image"])
    width, height, _, pixels = read_pgm(open(image, "rb").read())
    origin = np.array([float(v) for v in fields["origin"].strip("[]").split(",")[:2]])
    cells = np.frombuffer(bytes(pixels), dtype=np.uint8).reshape(height, width)[::-1]
    return cells, origin, float(fields["resolution"])


def centres(mask, origin, resolution_m):
    """The centres of the cells mask picks, as (x, y) rows."""
    rows, cols = np.nonzero(mask)
    return origin + (np.column_stack([cols, rows]) + 0.5) * resolution_m


def known_at(cells, origin, resolution_m, points):
    """Whether the map knows each point, as floor or wall; off it, not."""
    cols, rows = np.floor((points - origin) / resolution_m).astype(int).T
    on_map = (cols >= 0) & (cols < cells.shape[1]) & (rows >= 0) & (rows < cells.shape[0])
    known = np.zeros(len(points), dtype=bool)
    known[on_map] = cells[rows[on_map], cols[on_map]] != UNMAPPED
    return known


def compare(explored, reference):
    """The fit (turn in rad, shift) of explored onto reference, the share of
    reference's floor explored knows, and each explored wall cell's distance
    to the nearest reference wall cell, once fitted."""
    explored_walls = centres(explored[0] == OCCUPIED, *explored[1:])
    reference_walls = centres(reference[0] == OCCUPIED, *reference[1:])
    turn_rad, shift = rigid_fit(explored_walls, reference_walls)
    rotation = rotation_by(turn_rad)
    # The reference's floor in the explored map's frame: the fit undone.
    floor = centres(reference[0] == FREE, *reference[1:])
    coverage = known_at(*explored, (floor - shift) @ rotation).mean()
    distances, _ = nearest(explored_walls @ rotation.T + shift, reference_walls)
    return turn_rad, shift, coverage, distances


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    explored, reference = (load_map(os.path.expanduser(p)) for p in sys.argv[1:3])
    turn_rad, shift, coverage, distances = compare(explored, reference)
    print(f"Fitted by {shift[0] * 100:+.1f}, {shift[1] * 100:+.1f} cm and "
          f"{np.degrees(turn_rad):+.2f} deg")
    print(f"Coverage: {coverage * 100:.1f}% of the reference's floor")
    print(f"Walls from the reference's: median {np.median(distances) * 100:.1f} cm, "
          f"95% within {np.percentile(distances, 95) * 100:.1f} cm")


if __name__ == "__main__":
    main()
