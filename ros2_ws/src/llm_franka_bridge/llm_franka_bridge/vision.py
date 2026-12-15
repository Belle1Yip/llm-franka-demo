"""HSV-based object detection backed by a world-frame point cloud."""

import cv2
import numpy as np


RED_LOWER_1 = (0, 120, 80)
RED_UPPER_1 = (10, 255, 255)
RED_LOWER_2 = (170, 120, 80)
RED_UPPER_2 = (180, 255, 255)
BLUE_LOWER = (100, 100, 60)
BLUE_UPPER = (130, 255, 255)

MIN_PIXELS = 30


def unproject_depth_to_world(
    depth: np.ndarray,
    focal: float,
    cx: float,
    cy: float,
    transform,
) -> np.ndarray:
    """Back-project a depth image to world coordinates."""
    depth = np.asarray(depth, dtype=float)
    height, width = depth.shape
    v, u = np.meshgrid(np.arange(height), np.arange(width), indexing="ij")
    cam_x = depth * (u + 0.5 - cx) / focal
    cam_y = depth * (v + 0.5 - cy) / focal
    cam_z = -depth
    ones = np.ones_like(cam_z)
    cam_hom = np.stack([cam_x, -cam_y, cam_z, ones], axis=-1)
    world = cam_hom @ np.asarray(transform, dtype=float).T
    return world[..., :3]


def rgb_to_hsv_mask(rgb: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    red = cv2.inRange(hsv, RED_LOWER_1, RED_UPPER_1) | cv2.inRange(
        hsv, RED_LOWER_2, RED_UPPER_2
    )
    blue = cv2.inRange(hsv, BLUE_LOWER, BLUE_UPPER)
    return red, blue


def detect_objects(
    rgb: np.ndarray, pointcloud: np.ndarray
) -> dict[str, np.ndarray]:
    if pointcloud.ndim == 4:
        pointcloud = pointcloud[0]
    if rgb.ndim == 4:
        rgb = rgb[0]

    red, blue = rgb_to_hsv_mask(rgb)
    detections: dict[str, np.ndarray] = {}

    for name, mask in (("red_ball", red), ("blue_box", blue)):
        ys, xs = np.where(mask > 0)
        if len(xs) < MIN_PIXELS:
            continue
        points = pointcloud[ys, xs]
        valid = np.isfinite(points).all(axis=1)
        if int(valid.sum()) < MIN_PIXELS:
            continue
        detections[name] = np.median(points[valid], axis=0)

    return detections


def detect_by_segmentation(
    rgb: np.ndarray,
    segmentation: np.ndarray,
    pointcloud: np.ndarray,
    index_by_name: dict[str, int],
) -> dict[str, np.ndarray]:
    """Locate objects using segmentation labels and a world-frame point cloud."""
    if pointcloud.ndim == 4:
        pointcloud = pointcloud[0]
    if segmentation.ndim == 4:
        segmentation = segmentation[0]
    if rgb.ndim == 4:
        rgb = rgb[0]

    detections: dict[str, np.ndarray] = {}
    for name, link_idx in index_by_name.items():
        ys, xs = np.where(segmentation == link_idx)
        if len(xs) < MIN_PIXELS:
            continue
        points = pointcloud[ys, xs]
        valid = np.isfinite(points).all(axis=1)
        if int(valid.sum()) < MIN_PIXELS:
            continue
        detections[name] = np.median(points[valid], axis=0)
    return detections
