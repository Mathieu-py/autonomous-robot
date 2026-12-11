"""Copies a saved map as a world for the simulator to explore, with hollow
furniture and gaps in its walls as a real room's LiDAR sees them.
Run: python3 tools/hollow_world.py ~/maps/room ~/maps/room-hollow [SHARE]
with SHARE the share of the wall's cells that are gaps (0.06).
Maps are named without the extension."""
import os
import sys

import numpy as np

from map_files import FREE, OCCUPIED, read_map, write_map_like
from solid_world import solid_world

WALL_CELLS = 2
GAP_SHARE = 0.06
GAP_SEED = 7  # the same gaps each time
SIDE_STEPS = ((0, 1), (0, -1), (1, 0), (-1, 0))


def grown(mask, cells=1):
    """The mask and what's within this many cells of it, corners included."""
    height, width = mask.shape
    padded = np.pad(mask, cells)
    return np.any([padded[cells + dr:cells + dr + height, cells + dc:cells + dc + width]
                   for dr in range(-cells, cells + 1) for dc in range(-cells, cells + 1)], axis=0)


def joined_to(mask, row, col):
    """The part of the mask joined, side to side, to one of its cells."""
    part = np.zeros_like(mask)
    open_cells = [(row, col)] if mask[row, col] else []
    while open_cells:
        r, c = open_cells.pop()
        if part[r, c]:
            continue
        part[r, c] = True
        for dr, dc in SIDE_STEPS:
            on_map = 0 <= r + dr < mask.shape[0] and 0 <= c + dc < mask.shape[1]
            if on_map and mask[r + dr, c + dc] and not part[r + dr, c + dc]:
                open_cells.append((r + dr, c + dc))
    return part


def hollow_world(pixels, start_row, start_col, gap_share=GAP_SHARE):
    """The image, top row first, hollow round the start's room."""
    floor = solid_world(pixels) == FREE
    # Not what's seen through a gap narrower than five cells.
    core = ~grown(~floor, WALL_CELLS)
    if not core[start_row, start_col]:
        raise ValueError("the start, the map's origin, isn't in open floor")
    room = grown(joined_to(core, start_row, start_col), WALL_CELLS) & floor
    hollow = ~grown(room, WALL_CELLS)
    world = np.where(room | hollow, FREE, OCCUPIED).astype(np.uint8)
    inner = grown(room) & ~room
    outer = ~room & ~hollow & ~inner
    random = np.random.default_rng(GAP_SEED)
    for row, col in np.argwhere(inner):
        if random.random() >= gap_share:
            continue
        for dr, dc in SIDE_STEPS:  # right through the wall
            r, c = row + dr, col + dc
            if 0 <= r < pixels.shape[0] and 0 <= c < pixels.shape[1] and outer[r, c]:
                world[row, col] = world[r, c] = FREE
    world[[0, -1], :] = world[:, [0, -1]] = OCCUPIED
    return world


def write_hollow_world(source, destination, gap_share=GAP_SHARE):
    pixels, (origin_x, origin_y), resolution_m = read_map(source)
    start_row = pixels.shape[0] - 1 - int(-origin_y / resolution_m)
    start_col = int(-origin_x / resolution_m)
    write_map_like(source, destination,
                   hollow_world(pixels, start_row, start_col, gap_share))


def main():
    if len(sys.argv) not in (3, 4):
        sys.exit(__doc__)
    source, destination = (os.path.expanduser(p) for p in sys.argv[1:3])
    try:
        write_hollow_world(source, destination,
                           float(sys.argv[3]) if len(sys.argv) == 4 else GAP_SHARE)
    except ValueError as error:
        sys.exit(f"{source}: {error}")
    print(f"{destination}.yaml written")


if __name__ == "__main__":
    main()
