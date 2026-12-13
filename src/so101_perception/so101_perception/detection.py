"""Color blob detection and overhead camera geometry."""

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


def object_geometry(sdf_path):
    """
    Read bench object dimensions.
    """
    world = ET.parse(sdf_path)
    geometry = {}
    for color in COLOR_RANGES:
        for kind in ('block', 'bin'):
            model = world.find(f".//model[@name='{color}_{kind}']")
            if model is None:
                continue
            origin_z = float(model.findtext('pose', '0 0 0').split()[2])
            boxes = []
            for visual in model.findall('./link/visual'):
                size = visual.findtext('geometry/box/size')
                if size is None:
                    continue
                x, y, height = map(float, size.split())
                z = float(visual.findtext('pose', '0 0 0').split()[2])
                boxes.append((max(x, y), origin_z + z + height / 2))
            if boxes:
                geometry[color, kind] = (max(size for size, _ in boxes),
                                         max(top for _, top in boxes))
    return geometry


def find_objects(image, k, camera_pose, geometry):
    """
    Return color, kind, base frame surface XYZ, and nominal width.
    """
    camera = camera_pose[:3, 3]
    objects = []
    for color in COLOR_RANGES:
        models = [(kind, *geometry[color, kind]) for kind in ('block', 'bin')
                  if (color, kind) in geometry]
        if not models:
            continue
        for pixel, contour in color_candidates(image, color):
            width_px = max(cv2.minAreaRect(contour)[1])
            kind, width, top = min(
                models, key=lambda model: abs(
                    width_px - model[1] * k[0, 0] / (camera[2] - model[2])))
            ray = camera_pose[:3, :3] @ np.linalg.solve(k, pixel)
            point = camera + ray * ((top - camera[2]) / ray[2])
            objects.append((color, kind, point.tolist(), width))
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
