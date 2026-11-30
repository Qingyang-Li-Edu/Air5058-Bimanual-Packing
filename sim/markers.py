"""ArUco marker texture generation (DICT_4X4_50) with a white quiet zone."""
import os

import cv2
import numpy as np

ASSET_DIR = os.path.join(os.path.dirname(__file__), "..", "assets", "markers")
DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)


def marker_png(marker_id: int, cells: int = 6, quiet: int = 1, px: int = 80) -> str:
    """Write a PNG of marker `marker_id`; image = marker + `quiet` white cells per side."""
    os.makedirs(ASSET_DIR, exist_ok=True)
    path = os.path.abspath(os.path.join(ASSET_DIR, f"m{marker_id}.png"))
    if not os.path.exists(path):
        m = cv2.aruco.generateImageMarker(DICT, marker_id, cells * px)
        img = np.full(((cells + 2 * quiet) * px,) * 2, 255, np.uint8)
        img[quiet * px:-quiet * px, quiet * px:-quiet * px] = m
        cv2.imwrite(path, img)
    return path
