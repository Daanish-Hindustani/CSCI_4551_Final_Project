"""Color blob detection shared by vision_node and pick_block."""
import cv2
import numpy as np

# HSV ranges. Red needs two because its hue wraps around at 180.
COLOR_RANGES = {
    'red': [((0, 100, 50), (10, 255, 255)), ((170, 100, 50), (179, 255, 255))],
    'green': [((35, 80, 40), (85, 255, 255))],
    'blue': [((95, 100, 40), (135, 255, 255))],
}


def color_candidates(image, color, min_area=100.0):
    """Return ([u, v, 1.0], contour) for each blob of `color` in a BGR image."""
    if color not in COLOR_RANGES:
        raise ValueError('color must be red, green, or blue')

    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
    for lower, upper in COLOR_RANGES[color]:
        mask |= cv2.inRange(hsv, np.array(lower), np.array(upper))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))

    contours, _ = cv2.findContours(
        mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    centers = []
    for contour in contours:
        if cv2.contourArea(contour) < min_area:
            continue
        moments = cv2.moments(contour)
        if moments['m00']:
            centers.append((
                [moments['m10'] / moments['m00'],
                    moments['m01'] / moments['m00'], 1.0],
                contour
            ))

    return centers
