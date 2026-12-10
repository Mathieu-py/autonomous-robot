"""Copies a saved map as a world that leaks, for the simulator to explore. A real
room's LiDAR sees into furniture between its legs, and out through windows, and
seal_map.py's solid world hides what that does to exploring: until 10 December
2026 the explorer drove round and round furniture for the floor inside it. So
here what isn't the room (the floor joined to the map's origin, the start) is
hollow behind a wall two cells thick, with gaps a cell wide. Maps are
map_saver's .yaml and .pgm, named without the extension.
Run: python3 tools/leaky_map.py ~/maps/room ~/maps/room-leaky [SHARE]
with SHARE the share of the wall's cells that are gaps (0.06)."""
import os
import sys

import numpy as np

from add_box import OCCUPIED, read_pgm, read_yaml_fields, write_pgm
from seal_map import FREE, sealed

WALL_CELLS = 2
GAP_SHARE = 0.06
SEED = 7  # the same gaps each time
SIDES = ((0, 1), (0, -1), (1, 0), (-1, 0))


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
        for dr, dc in SIDES:
            on_map = 0 <= r + dr < mask.shape[0] and 0 <= c + dc < mask.shape[1]
            if on_map and mask[r + dr, c + dc] and not part[r + dr, c + dc]:
                open_cells.append((r + dr, c + dc))
    return part


def leaky(pixels, start_row, start_col, gap_share=GAP_SHARE):
    """The image, top row first, as a world that leaks round the start's room."""
    floor = sealed(pixels) == FREE
    # Not what's seen through a gap narrower than five cells.
    core = ~grown(~floor, WALL_CELLS)
    if not core[start_row, start_col]:
        raise ValueError("the start, the map's origin, isn't in open floor")
    room = grown(joined_to(core, start_row, start_col), WALL_CELLS) & floor
    hollow = ~grown(room, WALL_CELLS)
    world = np.where(room | hollow, FREE, OCCUPIED).astype(np.uint8)
    inner = grown(room) & ~room
    outer = ~room & ~hollow & ~inner
    random = np.random.default_rng(SEED)
    for row, col in np.argwhere(inner):
        if random.random() >= gap_share:
            continue
        for dr, dc in SIDES:  # right through the wall
            r, c = row + dr, col + dc
            if 0 <= r < pixels.shape[0] and 0 <= c < pixels.shape[1] and outer[r, c]:
                world[row, col] = world[r, c] = FREE
    world[[0, -1], :] = world[:, [0, -1]] = OCCUPIED
    return world


def leak_map(source, destination, gap_share=GAP_SHARE):
    """Writes the leaky copy."""
    with open(source + ".yaml") as f:
        yaml_text = f.read()
    fields = read_yaml_fields(yaml_text)
    with open(os.path.join(os.path.dirname(source), fields["image"]), "rb") as f:
        width, height, maxval, pixels = read_pgm(f.read())
    origin_x, origin_y = (float(v) for v in fields["origin"].strip("[]").split(",")[:2])
    resolution_m = float(fields["resolution"])
    start_row = height - 1 - int(-origin_y / resolution_m)
    world = leaky(np.frombuffer(bytes(pixels), dtype=np.uint8).reshape(height, width),
                  start_row, int(-origin_x / resolution_m), gap_share)
    with open(destination + ".pgm", "wb") as f:
        f.write(write_pgm(width, height, maxval, bytearray(world.tobytes())))
    new_image = os.path.basename(destination) + ".pgm"
    with open(destination + ".yaml", "w") as f:
        f.write("\n".join(f"image: {new_image}" if line.startswith("image:") else line
                          for line in yaml_text.splitlines()) + "\n")


def main():
    if len(sys.argv) not in (3, 4):
        sys.exit(__doc__)
    source, destination = (os.path.expanduser(p) for p in sys.argv[1:3])
    try:
        leak_map(source, destination, float(sys.argv[3]) if len(sys.argv) == 4 else GAP_SHARE)
    except ValueError as error:
        sys.exit(f"{source}: {error}")
    print(f"{destination}.yaml written")


if __name__ == "__main__":
    main()
