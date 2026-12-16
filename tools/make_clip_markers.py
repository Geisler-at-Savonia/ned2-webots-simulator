"""Draws the two round markers of the conveyor's clips into ../worlds/textures (needs opencv, which comes with PyNiryo).

Ring widths read off a photo of the clips in our lab: three have a white centre, the first one a black centre.
"""
from pathlib import Path

import cv2
import numpy as np

SIZE, FINE = 256, 8                         # pixels of the picture; drawn larger and scaled down, for smooth edges
RINGS = {"clip_marker.png": [(0.81, 235), (0.61, 15), (0.45, 235), (0.31, 15), (0.17, 235), (0.02, 15)],
         "clip_marker_first.png": [(0.81, 235), (0.60, 15), (0.42, 235), (0.22, 15), (0.02, 235)]}
for name, rings in RINGS.items():
    picture = np.full((SIZE * FINE, SIZE * FINE, 3), 15, np.uint8)
    for radius, grey in rings:
        cv2.circle(picture, (SIZE * FINE // 2,) * 2, int(radius * SIZE * FINE / 2), (grey,) * 3, -1)
    cv2.imwrite(str(Path(__file__).parent.parent / "worlds" / "textures" / name),
                cv2.resize(picture, (SIZE, SIZE), interpolation=cv2.INTER_AREA))
