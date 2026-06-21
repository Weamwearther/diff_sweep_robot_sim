#!/usr/bin/env python3
"""Generate the static occupancy map matching home.world.

The map intentionally contains only static collision geometry. The movable red
cylinder is left out so the lidar/DWA layer handles it as a dynamic obstacle.
"""
from pathlib import Path


RESOLUTION = 0.05
ORIGIN_X = -5.0
ORIGIN_Y = -4.0
WIDTH = 200
HEIGHT = 160

# Axis-aligned static footprints: center_x, center_y, size_x, size_y.
RECTANGLES = [
    (0.0, 4.0, 10.0, 0.12),
    (0.0, -4.0, 10.0, 0.12),
    (5.0, 0.0, 0.12, 8.0),
    (-5.0, 0.0, 0.12, 8.0),
    (-1.6, 1.1, 0.12, 4.8),
    (1.6, -1.2, 0.12, 4.6),
    (3.25, 2.35, 1.10, 0.80),
    (-3.55, -2.65, 1.30, 0.65),
    # Charging dock is rotated by -90 degrees in the SDF.
    (-4.50, 3.40, 0.14, 0.36),
]


def occupied(world_x, world_y):
    for center_x, center_y, size_x, size_y in RECTANGLES:
        if (
            abs(world_x - center_x) <= size_x * 0.5
            and abs(world_y - center_y) <= size_y * 0.5
        ):
            return True
    return False


def generate(output_path):
    # PGM rows are top-to-bottom while ROS map coordinates grow bottom-to-top.
    pixels = bytearray()
    for image_row in range(HEIGHT):
        map_y = HEIGHT - 1 - image_row
        world_y = ORIGIN_Y + (map_y + 0.5) * RESOLUTION
        for map_x in range(WIDTH):
            world_x = ORIGIN_X + (map_x + 0.5) * RESOLUTION
            pixels.append(0 if occupied(world_x, world_y) else 254)

    output_path.parent.mkdir(parents=True, exist_ok=True)
    with output_path.open("wb") as stream:
        stream.write(f"P5\n{WIDTH} {HEIGHT}\n255\n".encode("ascii"))
        stream.write(pixels)


if __name__ == "__main__":
    repository = Path(__file__).resolve().parents[1]
    target = repository / "src" / "sweepbot_localization" / "maps" / "home.pgm"
    generate(target)
    print(f"Generated {target} ({WIDTH}x{HEIGHT} at {RESOLUTION:.2f} m/cell)")
