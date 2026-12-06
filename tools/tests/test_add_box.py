import pytest

from add_box import OCCUPIED, add_box, box_cells, read_pgm, write_pgm

FREE = 254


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


def test_pgm_round_trip_skips_comments():
    pixels = bytearray(range(6))
    width, height, maxval, read_back = read_pgm(write_pgm(3, 2, 255, pixels))
    assert (width, height, maxval) == (3, 2, 255)
    assert read_back == pixels


def test_add_box_draws_it_in_a_copy(tmp_path):
    source, destination = str(tmp_path / "room"), str(tmp_path / "room-box")
    (tmp_path / "room.pgm").write_bytes(write_pgm(10, 10, 255, bytearray([FREE] * 100)))
    (tmp_path / "room.yaml").write_text(
        "image: room.pgm\nresolution: 0.100\norigin: [0.0, 0.0, 0]\nnegate: 0\n")
    assert add_box(source, destination, 0.3, 0.8, 0.2) == 4
    *_, pixels = read_pgm((tmp_path / "room-box.pgm").read_bytes())
    assert [pixels[r * 10 + c] for r in (1, 2) for c in (2, 3)] == [OCCUPIED] * 4
    assert pixels.count(OCCUPIED) == 4
    assert (tmp_path / "room-box.yaml").read_text().startswith("image: room-box.pgm\n")
    *_, original = read_pgm((tmp_path / "room.pgm").read_bytes())
    assert OCCUPIED not in original
