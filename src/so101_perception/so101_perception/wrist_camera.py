"""
Wrist camera blob measurements and projection onto a target plane.
"""
import cv2
import numpy as np

from so101_perception.detection import COLOR_RANGES, color_candidates


def measure_blobs(frame):
    """
    Return each color's pixel centers, contour areas, and rotated side lengths.
    """
    blobs = {}
    for color in COLOR_RANGES:
        blobs[color] = []
        for pixel, contour in color_candidates(frame, color, min_area=0):
            short, long = sorted(cv2.minAreaRect(contour)[1])
            blobs[color].append([pixel, cv2.contourArea(contour), short, long])
    return blobs


def project_targets(blobs, k, camera, plane_z, expected_xy, block_size=None):
    """
    Project blob centers into base frame XY
    """
    pixels = [pixel for pixel, _, _, _ in blobs]
    if block_size is not None:
        expected = camera[:3, :3].T @ (np.array([*expected_xy, plane_z]) - camera[:3, 3])
        if expected[2] <= 0:
            return None
        center = (k @ expected)[:2] / expected[2]
        scale = min(k[0, 0], k[1, 1]) / expected[2]
        cube_pixels = block_size * scale
        pixels = [
            pixel for pixel, _, short, long in blobs
            if np.linalg.norm(np.array(pixel[:2]) - center) <= 0.05 * scale
            and short >= 0.4 * cube_pixels and long <= 2.0 * cube_pixels
        ]
    if not pixels:
        return None

    rays = camera[:3, :3] @ np.linalg.solve(k, np.array(pixels).T)
    rays = rays[:, np.abs(rays[2]) >= 1e-6]
    distances = (plane_z - camera[2, 3]) / rays[2]
    visible = distances > 0
    return camera[:2, 3] + (rays[:2, visible] * distances[visible]).T
