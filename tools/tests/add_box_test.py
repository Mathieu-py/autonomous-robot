import numpy as np
import pytest

from add_box import add_box, box_cells
from map_files import FREE, OCCUPIED, read_pgm, write_pgm


def test_box_cells_counts_rows_from_the_top():
    # 10 x 10 cells of 0.1 m from (0, 0): a 0.2 m box at (0.3, 0.8) covers the
    # centres of columns 2-3 and map rows 7-8, which are image rows 1-2.
    cols, rows = box_cells(10, 10, 0.1, [0.0, 0.0], 0.3, 0.8, 0.2)
    assert list(cols) == [2, 3]
    assert list(rows) == [1, 2]


def test_box_cells_clips_to_the_map():
    cols, rows = box_cells(10, 10, 0.1, [0.0, 0.0], 0.0, 0.0, 0.2)
    assert list(cols) == [0]
    assert list(rows) == [9]


def test_box_off_the_map_is_refused():
    with pytest.raises(ValueError):
        box_cells(10, 10, 0.1, [0.0, 0.0], 5.0, 5.0, 0.2)


def test_add_box_draws_it_in_a_copy(tmp_path):
    source, destination = str(tmp_path / "room"), str(tmp_path / "room-box")
    floor = np.full((10, 10), FREE, dtype=np.uint8)
    (tmp_path / "room.pgm").write_bytes(write_pgm(floor))
    (tmp_path / "room.yaml").write_text(
        "image: room.pgm\nresolution: 0.100\norigin: [0.0, 0.0, 0]\nnegate: 0\n")
    assert add_box(source, destination, 0.3, 0.8, 0.2) == 4
    with_box = read_pgm((tmp_path / "room-box.pgm").read_bytes())
    assert (with_box[1:3, 2:4] == OCCUPIED).all()
    assert (with_box == OCCUPIED).sum() == 4
    assert (tmp_path / "room-box.yaml").read_text().startswith("image: room-box.pgm\n")
    assert (read_pgm((tmp_path / "room.pgm").read_bytes()) == FREE).all()
