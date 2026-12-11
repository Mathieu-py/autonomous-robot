"""Saved maps: map_saver's .yaml and .pgm, named without the extension."""
import os

import numpy as np

# map_saver's trinary image.
OCCUPIED = 0
UNMAPPED = 205
FREE = 254


def read_yaml_fields(text):
    """The map's settings as text, which is all map_server's .yaml holds."""
    fields = {}
    for line in text.splitlines():
        if ":" in line:
            key, value = line.split(":", 1)
            fields[key.strip()] = value.strip()
    return fields


def read_pgm(data):
    """The pixels of a binary PGM, top row first."""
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
    width, height = int(tokens[1]), int(tokens[2])
    pixels = np.frombuffer(data[i + 1:i + 1 + width * height], dtype=np.uint8)
    return pixels.reshape(height, width).copy()


def write_pgm(pixels):
    height, width = pixels.shape
    return b"P5\n# CREATOR: map_files.py\n%d %d\n255\n" % (width, height) + pixels.tobytes()


def read_map(map_base):
    """The image's pixels, top row first, the map's origin (x, y) and its cell size."""
    with open(map_base + ".yaml") as f:
        fields = read_yaml_fields(f.read())
    with open(os.path.join(os.path.dirname(map_base), fields["image"]), "rb") as f:
        pixels = read_pgm(f.read())
    origin = np.array([float(v) for v in fields["origin"].strip("[]").split(",")[:2]])
    return pixels, origin, float(fields["resolution"])


def write_map_like(source, destination, pixels):
    """Writes pixels as a map placed as source is."""
    with open(source + ".yaml") as f:
        source_lines = f.read().splitlines()
    with open(destination + ".pgm", "wb") as f:
        f.write(write_pgm(pixels))
    image_line = f"image: {os.path.basename(destination)}.pgm"
    with open(destination + ".yaml", "w") as f:
        f.write("\n".join(image_line if line.startswith("image:") else line
                          for line in source_lines) + "\n")
