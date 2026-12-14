"""
Wrist camera blob measurements and projection onto a target plane.
"""
import cv2
import numpy as np

from so101_perception.detection import COLOR_RANGES, color_candidates


def measure_blobs(frame):
    """
    Return each color's pixel centers, contour areas, and rotated side lengths as a dict of lists of [pixel, area, short, long].

    This effectively measures the size of each blob in the image, which can be used to filter out blobs that are too small or too large to be the target object.
    """
    blobs = {}
    for color in COLOR_RANGES:
        # Index each identified blob by its pixel center, area, and rotated side lengths (short, long)
        blobs[color] = []
        for pixel, contour in color_candidates(frame, color, min_area=0):
            # Get the rotated side lengths of the contour's minimum area rectangle
            short, long = sorted(cv2.minAreaRect(contour)[1])
            # Append the pixel center, contour area, and rotated side lengths to the list for this color
            blobs[color].append([pixel, cv2.contourArea(contour), short, long])
    return blobs


def project_targets(blobs, k, camera, plane_z, expected_xy, block_size=None):
    """
    Project blob centers into base frame XY

    This effectively projects the pixel centers of the detected blobs into the base frame,
    using the camera's intrinsic matrix (k), extrinsic matrix (camera), and the Z-coordinate
    of the target plane (plane_z). If block_size is provided, it filters out blobs that are
    too small or too large to be the target object.
    """
    pixels = [pixel for pixel, _, _, _ in blobs]
    if block_size is not None:
        # Calculate the expected 3D position of the target object in the camera frame, based
        # on the expected XY position and the Z-coordinate of the target plane
        expected = camera[:3,
                          :3].T @ (np.array([*expected_xy, plane_z]) - camera[:3, 3])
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
