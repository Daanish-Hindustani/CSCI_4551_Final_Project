"""Color blob detection shared by vision_node and pick_block."""
import math
import xml.etree.ElementTree as ET

import cv2
import numpy as np

# HSV ranges. Red needs two because its hue wraps around at 180.
COLOR_RANGES = {
    'red': [((0, 100, 50), (10, 255, 255)), ((170, 100, 50), (179, 255, 255))],
    'green': [((35, 80, 40), (85, 255, 255))],
    'blue': [((95, 100, 40), (135, 255, 255))],
}


def transform(xyz, rpy):
    """4x4 pose from a position and URDF/SDF roll-pitch-yaw angles."""
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    result = np.eye(4)
    result[:3, :3] = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                      [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                      [-sp, cp * sr, cp * cr]]
    result[:3, 3] = xyz
    return result


def overhead_camera_pose(sdf_path):
    """4x4 pose of the overhead camera's optical frame in the world."""
    pose = ET.parse(sdf_path).find(".//model[@name='overhead_camera']/pose")
    x, y, z, roll, pitch, yaw = (float(v) for v in pose.text.split())
    link = transform([x, y, z], [roll, pitch, yaw])
    optical = transform([0, 0, 0], [-math.pi / 2, 0, -math.pi / 2])
    return link @ optical


def find_objects(image, k, camera_pose, plane_z=0.025, size_split=0.05):
    """Return [(color, 'block'|'bin', (x, y)), ...] in the robot base frame."""
    camera = camera_pose[:3, 3]
    depth = camera[2] - plane_z  # The camera looks straight down.
    objects = []
    for color in COLOR_RANGES:
        for pixel, contour in color_candidates(image, color):
            ray = camera_pose[:3, :3] @ np.linalg.solve(k, pixel)
            # Walk along the ray from the camera until it reaches plane_z.
            point = camera + ray * ((plane_z - camera[2]) / ray[2])
            # Longest side of the blob, converted from pixels to meters.
            size = max(cv2.minAreaRect(contour)[1]) * depth / k[0, 0]
            kind = 'block' if size < size_split else 'bin'
            objects.append((color, kind, (point[0], point[1])))
    return objects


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
