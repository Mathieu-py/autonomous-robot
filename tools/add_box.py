"""Copies a saved map with a square box drawn in, for the simulator's LiDAR to
see while the planners keep the clean map: sim.launch.py's sim_map. Maps are
map_saver's .yaml and .pgm, named without the extension.
Run: python3 tools/add_box.py ~/maps/room ~/maps/room-box X Y [SIZE]
with the box's centre X, Y in the map frame and its SIZE in metres (0.3)."""
import math
import os
import sys

from map_files import OCCUPIED, read_map, write_map_like


def box_cells(width, height, resolution, origin, x, y, size):
    """The image's columns and rows whose cell centres the box covers, rows
    counted from the top."""
    half = size / 2

    def cells_between(low, high, start, count):
        first = max(0, math.ceil((low - start) / resolution - 0.5 - 1e-9))
        last = min(count - 1, math.floor((high - start) / resolution - 0.5 + 1e-9))
        return first, last

    col0, col1 = cells_between(x - half, x + half, origin[0], width)
    row_bottom, row_top = cells_between(y - half, y + half, origin[1], height)
    if col0 > col1 or row_bottom > row_top:
        raise ValueError("the box is off the map")
    return range(col0, col1 + 1), range(height - 1 - row_top, height - row_bottom)


def add_box(source, destination, x, y, size):
    """Writes the copy; how many cells the box covers."""
    pixels, origin, resolution_m = read_map(source)
    height, width = pixels.shape
    cols, rows = box_cells(width, height, resolution_m, origin, x, y, size)
    pixels[rows.start:rows.stop, cols.start:cols.stop] = OCCUPIED
    write_map_like(source, destination, pixels)
    return len(cols) * len(rows)


def main():
    if len(sys.argv) not in (5, 6):
        sys.exit(__doc__)
    source, destination = (os.path.expanduser(p) for p in sys.argv[1:3])
    x, y = float(sys.argv[3]), float(sys.argv[4])
    size = float(sys.argv[5]) if len(sys.argv) == 6 else 0.3
    cells = add_box(source, destination, x, y, size)
    print(f"{destination}.yaml: a {size:.2f} m box at ({x:.2f}, {y:.2f}), {cells} cells")


if __name__ == "__main__":
    main()
