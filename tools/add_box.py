"""Copies a saved map with a square box drawn in, for the simulator's LiDAR to
see while the planners keep the clean map: sim.launch.py's sim_map. Maps are
map_saver's .yaml and .pgm, named without the extension.
Run: python3 tools/add_box.py ~/maps/room ~/maps/room-box X Y [SIZE]
with the box's centre X, Y in the map frame and its SIZE in metres (0.3)."""
import math
import os
import sys

OCCUPIED = 0  # black, in map_saver's trinary image


def read_yaml_fields(text):
    """The map's settings as text, which is all map_server's .yaml holds."""
    fields = {}
    for line in text.splitlines():
        if ":" in line:
            key, value = line.split(":", 1)
            fields[key.strip()] = value.strip()
    return fields


def read_pgm(data):
    """Width, height, maxval and the pixels, top row first, of a binary PGM."""
    tokens, i = [], 0
    while len(tokens) < 4:
        if data[i:i + 1] == b"#":
            i = data.index(b"\n", i) + 1
        elif data[i:i + 1].isspace():
            i += 1
        else:
            start = i
            while not data[i:i + 1].isspace():
                i += 1
            tokens.append(data[start:i])
    if tokens[0] != b"P5":
        raise ValueError("not a binary PGM")
    width, height, maxval = (int(t) for t in tokens[1:])
    return width, height, maxval, bytearray(data[i + 1:i + 1 + width * height])


def write_pgm(width, height, maxval, pixels):
    return b"P5\n# CREATOR: add_box.py\n%d %d\n%d\n" % (width, height, maxval) + bytes(pixels)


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
    with open(source + ".yaml") as f:
        yaml_text = f.read()
    fields = read_yaml_fields(yaml_text)
    image = os.path.join(os.path.dirname(source + ".yaml"), fields["image"])
    with open(image, "rb") as f:
        width, height, maxval, pixels = read_pgm(f.read())
    origin = [float(v) for v in fields["origin"].strip("[]").split(",")]
    cols, rows = box_cells(width, height, float(fields["resolution"]), origin, x, y, size)
    for row in rows:
        for col in cols:
            pixels[row * width + col] = OCCUPIED
    with open(destination + ".pgm", "wb") as f:
        f.write(write_pgm(width, height, maxval, pixels))
    new_image = os.path.basename(destination) + ".pgm"
    with open(destination + ".yaml", "w") as f:
        f.write("\n".join(f"image: {new_image}" if line.startswith("image:") else line
                          for line in yaml_text.splitlines()) + "\n")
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
