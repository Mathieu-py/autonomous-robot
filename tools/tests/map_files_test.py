import numpy as np

from map_files import read_map, read_pgm, write_map_like, write_pgm

PIXELS = np.arange(6, dtype=np.uint8).reshape(2, 3)


def test_pgm_round_trip_skips_comments():
    assert (read_pgm(write_pgm(PIXELS)) == PIXELS).all()


def test_a_map_written_like_another_is_placed_as_it_is(tmp_path):
    (tmp_path / "room.yaml").write_text(
        "image: room.pgm\nresolution: 0.050\norigin: [-1.5, -2.0, 0]\n")
    write_map_like(str(tmp_path / "room"), str(tmp_path / "copy"), PIXELS)
    pixels, origin, resolution_m = read_map(str(tmp_path / "copy"))
    assert (pixels == PIXELS).all()
    assert list(origin) == [-1.5, -2.0]
    assert resolution_m == 0.05
