"""Draws an explored map fitted onto a reference map of the same place, as
map_compare.py fits it: the reference's floor and walls, the explored walls
by how far they lie from the reference's, the goals the robot dropped (from
the run's bag, if given) and where it started.
Run: python3 tools/plot_explored.py ~/maps/explored ~/maps/room out.png [bag]"""
import os
import sys

import numpy as np

from add_box import OCCUPIED
from chart_style import BLUE, GRID, INK, INK_2, ORANGE, plt
from map_compare import centres, compare, load_map
from seal_map import FREE
from standing_drift import rotation_by

# Further than this from the reference's walls, an explored wall isn't one of them.
FAR_M = 0.15


def dropped_goals(bag):
    """Where each goal on /goal_dropped was, in the explored map's frame."""
    from bag_reader import bag_messages
    return np.array([(m.pose.position.x, m.pose.position.y)
                     for _, m in bag_messages(bag, ["/goal_dropped"])]).reshape(-1, 2)


def main():
    if len(sys.argv) not in (4, 5):
        sys.exit(__doc__)
    explored, reference = (load_map(os.path.expanduser(p)) for p in sys.argv[1:3])
    turn_rad, shift, coverage, distances = compare(explored, reference)
    fitted = lambda points: points @ rotation_by(turn_rad).T + shift
    cells, origin, resolution_m = reference
    height, width = cells.shape
    extent = [origin[0], origin[0] + width * resolution_m,
              origin[1], origin[1] + height * resolution_m]

    fig, ax = plt.subplots(figsize=(9, 5.8))
    ax.grid(False)
    ax.imshow(np.where(cells == FREE, 1.0, np.nan), origin="lower", extent=extent,
              cmap="Greys", vmin=0, vmax=8, interpolation="nearest")
    walls = centres(cells == OCCUPIED, origin, resolution_m)
    ax.scatter(*walls.T, s=6, marker="s", color=GRID, edgecolors=INK_2, linewidths=0.3,
               label="The room's map, 29 November: walls (floor shaded)")
    explored_walls = fitted(centres(explored[0] == OCCUPIED, *explored[1:]))
    near = distances <= FAR_M
    ax.scatter(*explored_walls[near].T, s=5, color=BLUE,
               label=f"Explored walls within {FAR_M * 100:.0f} cm of the room's")
    ax.scatter(*explored_walls[~near].T, s=5, color=ORANGE,
               label="Explored walls further off")
    if len(sys.argv) == 5:
        goals = fitted(dropped_goals(os.path.expanduser(sys.argv[4])))
        ax.scatter(*goals.T, s=50, marker="x", color=INK, linewidths=1.5,
                   label="Goals dropped")
    ax.scatter(*shift, s=80, facecolors="none", edgecolors=INK, linewidths=1.5, label="Start")
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title(f"{os.path.basename(sys.argv[1])} on {os.path.basename(sys.argv[2])}: "
                 f"{coverage * 100:.1f}% of its floor mapped", loc="left", color=INK)
    ax.legend(loc="upper left", bbox_to_anchor=(0.0, -0.12), ncol=2, fontsize=9)
    fig.savefig(sys.argv[3], dpi=150, bbox_inches="tight")


if __name__ == "__main__":
    main()
