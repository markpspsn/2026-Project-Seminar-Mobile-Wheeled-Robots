"""Rasterize the horizontal lidar section of worlds/digits_10.wbt."""

from pathlib import Path

import numpy as np


MAPS = Path(__file__).resolve().parents[1] / 'maps'
RESOLUTION = 0.05
ORIGIN = -3.025
SIZE = 121

# Outer wall faces are at +/-3.03 m and inner faces at +/-3.00 m.
WALLS = [
    (-3.03, -3.0, -3.0, 3.0),
    (3.0, -3.0, 3.03, 3.0),
    (-3.03, -3.03, 3.03, -3.0),
    (-3.03, 3.0, 3.03, 3.03),
]
# Centers and sizes of the boxes in the local digit PROTOs, in world coordinates.
BLOCKS = [
    (-0.9, 0.0, 0.25, 1.6),
    (-1.05, 0.7, 0.55, 0.25),
    (-0.9, -0.8, 0.8, 0.25),
    (0.475, 0.0, 0.25, 1.35),
    (1.325, 0.0, 0.25, 1.35),
    (0.9, 0.8, 1.1, 0.25),
    (0.9, -0.8, 1.1, 0.25),
]


def main():
    centers = ORIGIN + (np.arange(SIZE) + 0.5) * RESOLUTION
    x, y = np.meshgrid(centers, centers)
    occupied = np.zeros_like(x, dtype=bool)
    rectangles = WALLS + [
        (cx - width / 2, cy - height / 2, cx + width / 2, cy + height / 2)
        for cx, cy, width, height in BLOCKS
    ]
    for x0, y0, x1, y1 in rectangles:
        occupied |= (x >= x0 - 1e-9) & (x <= x1 + 1e-9) & (y >= y0 - 1e-9) & (y <= y1 + 1e-9)

    image = np.where(occupied, 0, 254).astype(np.uint8)
    (MAPS / 'digits_10.pgm').write_bytes(
        f'P5\n{SIZE} {SIZE}\n255\n'.encode() + np.flipud(image).tobytes()
    )
    (MAPS / 'digits_10.yaml').write_text(
        'image: digits_10.pgm\nmode: trinary\n'
        f'resolution: {RESOLUTION}\norigin: [{ORIGIN}, {ORIGIN}, 0.0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n',
        encoding='utf-8',
    )


if __name__ == '__main__':
    main()
