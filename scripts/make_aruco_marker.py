#!/usr/bin/env python3
"""
Generate the ArUco marker texture for the wall tags.

Writes  models/ar_tag/materials/textures/aruco_0.png  : a DICT_4X4_50 id-0
marker surrounded by a white quiet-zone border. The black marker fills 80% of
the image, so on a 0.30 m plaque the detectable marker side is 0.24 m -- that is
why the detector's ~marker_length default is 0.24.

All 8 wall tags reuse this single file, so they all share marker ID 0.

Run once on the machine that has OpenCV (your ROS box):
    rosrun particle_filter_localization make_aruco_marker.py
or plain:
    python3 scripts/make_aruco_marker.py
"""

import os

import cv2
import numpy as np

DICTIONARY = "DICT_4X4_50"
MARKER_ID = 0
MARKER_PX = 600
BORDER_FRAC = 0.125     # white margin each side -> marker = 0.8 of total image


def _dictionary():
    dict_id = getattr(cv2.aruco, DICTIONARY)
    if hasattr(cv2.aruco, "getPredefinedDictionary"):
        return cv2.aruco.getPredefinedDictionary(dict_id)
    return cv2.aruco.Dictionary_get(dict_id)


def _draw(dictionary, marker_id, px):
    if hasattr(cv2.aruco, "generateImageMarker"):           # OpenCV >= 4.7
        return cv2.aruco.generateImageMarker(dictionary, marker_id, px)
    return cv2.aruco.drawMarker(dictionary, marker_id, px)  # OpenCV 4.2 (Noetic)


def main():
    marker = _draw(_dictionary(), MARKER_ID, MARKER_PX)

    border = int(MARKER_PX * BORDER_FRAC)
    total = MARKER_PX + 2 * border
    canvas = np.full((total, total), 255, dtype=np.uint8)
    canvas[border:border + MARKER_PX, border:border + MARKER_PX] = marker

    out_dir = os.path.abspath(os.path.join(
        os.path.dirname(__file__), "..",
        "models", "ar_tag", "materials", "textures"))
    out_path = os.path.join(out_dir, "aruco_0.png")
    cv2.imwrite(out_path, canvas)

    print("Wrote %s  (%dx%d, marker = %.0f%% of image)"
          % (out_path, total, total, 100.0 * MARKER_PX / total))


if __name__ == "__main__":
    main()
