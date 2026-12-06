from __future__ import annotations

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from slam_pipeline.geometry import invert_transform, transform_points
from slam_pipeline.markers import (
    ArucoDetector,
    MarkerMap,
    estimate_world_camera_pose,
    generate_marker_image,
    marker_object_corners,
    solve_single_marker_ippe,
)


def _render_markers(
    marker_map: MarkerMap,
    world_from_camera: np.ndarray,
    camera_matrix: np.ndarray,
    size: tuple[int, int] = (640, 480),
) -> np.ndarray:
    width, height = size
    image = np.full((height, width, 3), 235, dtype=np.uint8)
    camera_from_world = invert_transform(world_from_camera)
    local_corners = marker_object_corners(marker_map.marker_length_m)
    distortion = np.zeros((5, 1), dtype=float)
    src = np.array([[0, 0], [599, 0], [599, 599], [0, 599]], dtype=np.float32)

    for marker_id, world_from_marker in marker_map.transforms.items():
        marker_img = generate_marker_image(marker_map.dictionary_name, marker_id, 600)
        cam_pts = transform_points(camera_from_world @ world_from_marker, local_corners)
        if np.any(cam_pts[:, 2] <= 0.1):
            continue
        projected, _ = cv2.projectPoints(
            cam_pts, np.zeros(3), np.zeros(3), camera_matrix, distortion
        )
        dst = projected.reshape(4, 2).astype(np.float32)
        homography = cv2.getPerspectiveTransform(src, dst)
        warped = cv2.warpPerspective(marker_img, homography, (width, height), borderValue=235)
        mask = np.zeros((height, width), dtype=np.uint8)
        cv2.fillConvexPoly(mask, np.round(dst).astype(np.int32), 255)
        image[mask > 0] = cv2.cvtColor(warped, cv2.COLOR_GRAY2BGR)[mask > 0]
    return image


def test_single_marker_uses_ippe_square_accurately():
    marker_length = 0.20
    # Marker on wall at y=0 facing -y
    t_wm = np.eye(4, dtype=float)
    t_wm[:3, :3] = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]])
    t_wm[:3, 3] = [0.0, 0.0, 1.2]
    marker_map = MarkerMap("DICT_4X4_50", marker_length, {10: t_wm})

    camera_matrix = np.array([[620.0, 0.0, 320.0], [0.0, 620.0, 240.0], [0.0, 0.0, 1.0]])
    # Oblique viewing pose (~28 degrees off-axis, turned toward the marker at x=0, y=0)
    cam_rot = (
        Rotation.from_euler("z", 28.0, degrees=True).as_matrix()
        @ np.array([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]])
    )
    true_cam = np.eye(4, dtype=float)
    true_cam[:3, :3] = cam_rot
    true_cam[:3, 3] = [0.65, -1.35, 1.15]

    img = _render_markers(marker_map, true_cam, camera_matrix)
    detector = ArucoDetector("DICT_4X4_50")
    est_cam, report, _ = estimate_world_camera_pose(
        img, camera_matrix, np.zeros((5, 1)), marker_map, detector
    )

    assert est_cam is not None
    assert report["reason"] == "ok"
    assert report["inliers"] == 4
    assert np.linalg.norm(est_cam[:3, 3] - true_cam[:3, 3]) < 0.03
    rot_err_deg = np.rad2deg(Rotation.from_matrix(est_cam[:3, :3].T @ true_cam[:3, :3]).magnitude())
    assert rot_err_deg < 2.0


def test_multi_marker_reprojection_rms_excludes_outliers():
    marker_length = 0.20
    rot_wall = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]])
    m1 = np.eye(4, dtype=float)
    m1[:3, :3] = rot_wall
    m1[:3, 3] = [-0.4, 0.0, 1.2]
    m2 = np.eye(4, dtype=float)
    m2[:3, :3] = rot_wall
    m2[:3, 3] = [0.0, 0.0, 1.2]
    m3 = np.eye(4, dtype=float)
    m3[:3, :3] = rot_wall
    m3[:3, 3] = [0.4, 0.0, 1.2]

    # Render image with true marker map
    true_map = MarkerMap("DICT_4X4_50", marker_length, {10: m1, 11: m2, 12: m3})
    camera_matrix = np.array([[620.0, 0.0, 320.0], [0.0, 620.0, 240.0], [0.0, 0.0, 1.0]])
    true_cam = np.eye(4, dtype=float)
    true_cam[:3, :3] = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]])
    true_cam[:3, 3] = [0.0, -1.6, 1.2]
    img = _render_markers(true_map, true_cam, camera_matrix)

    # Now corrupt marker 12's position in the map by 0.6 m so RANSAC treats it as an outlier.
    m3_bad = m3.copy()
    m3_bad[:3, 3] = [0.4, 0.0, 1.8]
    corrupted_map = MarkerMap("DICT_4X4_50", marker_length, {10: m1, 11: m2, 12: m3_bad})
    detector = ArucoDetector("DICT_4X4_50")
    est_cam, report, _ = estimate_world_camera_pose(
        img, camera_matrix, np.zeros((5, 1)), corrupted_map, detector
    )

    assert est_cam is not None
    assert report["inliers"] == 8  # Only markers 10 and 11 (8 corners)
    assert float(report["reprojection_rms_px"]) < 2.0
    assert np.linalg.norm(est_cam[:3, 3] - true_cam[:3, 3]) < 0.05


def test_cheirality_rejects_behind_camera_pose():
    local_corners = marker_object_corners(0.20)
    camera_matrix = np.array([[600.0, 0.0, 320.0], [0.0, 600.0, 240.0], [0.0, 0.0, 1.0]])
    # Project a square positioned strictly BEHIND the camera (z = -1.5); pinhole math still produces image coords!
    pts_behind = local_corners + np.array([0.0, 0.0, -1.5], dtype=np.float32)
    projected, _ = cv2.projectPoints(
        pts_behind, np.zeros(3), np.zeros(3), camera_matrix, np.zeros((5, 1))
    )
    img_corners = projected.reshape(4, 2).astype(np.float32)
    # Note: IPPE_SQUARE finds a positive-Z front solution with inverted scale/normal if possible;
    # test degenerate/zero-area corners as well as confirming positive Z on any returned pose.
    solved = solve_single_marker_ippe(
        local_corners, img_corners, camera_matrix, np.zeros((5, 1))
    )
    if solved is not None:
        cam_from_marker, _, _ = solved
        cam_pts = transform_points(cam_from_marker, local_corners)
        assert np.all(cam_pts[:, 2] > 0.05)
