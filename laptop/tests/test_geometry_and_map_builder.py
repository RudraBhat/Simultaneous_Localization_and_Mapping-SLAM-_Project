from __future__ import annotations

import csv
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from slam_pipeline.geometry import (
    ARCORE_FROM_OPENCV_CAMERA,
    gravity_aligned_world_from_arcore,
    invert_transform,
    transform_points,
)
from slam_pipeline.map_builder import build_map_from_first_run
from slam_pipeline.markers import generate_marker_image, marker_object_corners


def test_gravity_aligned_world_from_arcore_keeps_xy_horizontal():
    # ARCore world: +y up, +x right, -z forward.
    # Pitch camera down 30 deg and roll 15 deg at position (1.2, 1.4, -0.8) in ARCore world.
    upright_arcore_cam = np.eye(4, dtype=float)
    pitch_roll = Rotation.from_euler("xz", [-30.0, 15.0], degrees=True).as_matrix()
    yaw = Rotation.from_euler("y", 40.0, degrees=True).as_matrix()
    arcore_pose_gl = np.eye(4, dtype=float)
    arcore_pose_gl[:3, :3] = yaw @ pitch_roll
    arcore_pose_gl[:3, 3] = [1.2, 1.4, -0.8]
    first_camera_pose_cv = arcore_pose_gl @ ARCORE_FROM_OPENCV_CAMERA

    world_from_arcore = gravity_aligned_world_from_arcore(first_camera_pose_cv)
    cam0_world = world_from_arcore @ first_camera_pose_cv

    assert np.allclose(cam0_world[:3, 3], [0.0, 0.0, 0.0], atol=1e-9)

    # Purely horizontal ARCore displacement (dy_arcore = 0) must stay in the world x-y floor plane (dz_world = 0).
    moved_gl = arcore_pose_gl.copy()
    moved_gl[:3, 3] += np.array([0.75, 0.0, -1.1])
    moved_cv = moved_gl @ ARCORE_FROM_OPENCV_CAMERA
    moved_world = world_from_arcore @ moved_cv
    assert np.isclose(moved_world[2, 3], 0.0, atol=1e-9)

    # Purely vertical ARCore displacement (+y_arcore = +0.5) must map to +z_world = +0.5.
    raised_gl = arcore_pose_gl.copy()
    raised_gl[:3, 3] += np.array([0.0, 0.5, 0.0])
    raised_world = world_from_arcore @ (raised_gl @ ARCORE_FROM_OPENCV_CAMERA)
    assert np.allclose(raised_world[:3, 3], [0.0, 0.0, 0.5], atol=1e-9)


def test_build_map_uses_calibration_distortion_and_gravity_alignment(tmp_path: Path):
    session_dir = tmp_path / "session"
    images_dir = session_dir / "images"
    images_dir.mkdir(parents=True)

    camera_matrix = np.array([[600.0, 0.0, 320.0], [0.0, 600.0, 240.0], [0.0, 0.0, 1.0]], dtype=float)
    distortion = np.array([-0.22, 0.08, 0.0, 0.0, 0.0], dtype=float)
    calib_path = tmp_path / "calibration.json"
    calib_path.write_text(
        json.dumps(
            {
                "camera_matrix": camera_matrix.tolist(),
                "distortion": distortion.tolist(),
                "image_size": [640, 480],
            }
        ),
        encoding="utf-8",
    )

    marker_length = 0.20
    local_corners = marker_object_corners(marker_length)
    marker_img = generate_marker_image("DICT_4X4_50", 7, 600)

    # Place marker 7 on a vertical wall at z_arcore = -1.5, y_arcore = 1.2 (same height as camera).
    # In ARCore world (+x right, +y up, -z forward), marker +z faces +z_arcore (toward camera at origin).
    arcore_from_marker = np.eye(4, dtype=float)
    arcore_from_marker[:3, 3] = [0.0, 1.2, -1.5]

    # Tilted initial camera at (0, 1.2, 0) pitched 15 deg down.
    cam_gl = np.eye(4, dtype=float)
    cam_gl[:3, :3] = Rotation.from_euler("x", -15.0, degrees=True).as_matrix()
    cam_gl[:3, 3] = [0.0, 1.2, 0.0]
    cam_cv = cam_gl @ ARCORE_FROM_OPENCV_CAMERA
    cv_from_arcore = invert_transform(cam_cv)

    marker_pts_cam = transform_points(cv_from_arcore @ arcore_from_marker, local_corners)
    projected, _ = cv2.projectPoints(
        marker_pts_cam, np.zeros(3), np.zeros(3), camera_matrix, distortion.reshape(-1, 1)
    )
    dst = projected.reshape(4, 2).astype(np.float32)

    # Render synthetic distorted marker image by per-pixel inverse distortion or direct homography approximation?
    # Note: homography is exact on planar targets only without distortion; to test exact distorted corners,
    # render using a dense remapping of undistorted homography through distortion!
    undistorted_proj, _ = cv2.projectPoints(
        marker_pts_cam, np.zeros(3), np.zeros(3), camera_matrix, np.zeros((5, 1))
    )
    src = np.array([[0, 0], [599, 0], [599, 599], [0, 599]], dtype=np.float32)
    homography = cv2.getPerspectiveTransform(src, undistorted_proj.reshape(4, 2).astype(np.float32))
    undistorted_img = cv2.warpPerspective(marker_img, homography, (640, 480), borderValue=235)
    # Warp undistorted image to distorted image: for each output pixel (u, v), undistort to find source pixel.
    grid_x, grid_y = np.meshgrid(np.arange(640, dtype=np.float32), np.arange(480, dtype=np.float32))
    pts = np.stack([grid_x.ravel(), grid_y.ravel()], axis=1).reshape(-1, 1, 2)
    undist_pts = cv2.undistortPoints(pts, camera_matrix, distortion.reshape(-1, 1), P=camera_matrix)
    map_xy = undist_pts.reshape(480, 640, 2).astype(np.float32)
    distorted_img = cv2.remap(undistorted_img, map_xy[:, :, 0], map_xy[:, :, 1], cv2.INTER_LINEAR, borderValue=235)
    cv2.imwrite(str(images_dir / "frame_000001.jpg"), cv2.cvtColor(distorted_img, cv2.COLOR_GRAY2BGR))

    q = Rotation.from_matrix(cam_gl[:3, :3]).as_quat()
    with (session_dir / "frames.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            ["timestamp_ns", "image_file", "tx", "ty", "tz", "qx", "qy", "qz", "qw", "tracking_state", "fx", "fy", "cx", "cy", "width", "height"]
        )
        writer.writerow(
            [1_000_000_000, "images/frame_000001.jpg", 0.0, 1.2, 0.0, q[0], q[1], q[2], q[3], "TRACKING", 600.0, 600.0, 320.0, 240.0, 640, 480]
        )

    out_map = tmp_path / "map.json"
    marker_map = build_map_from_first_run(
        session_dir, out_map, marker_length_m=marker_length, calibration_path=calib_path
    )
    assert marker_map.world_frame == "gravity_aligned_z_up"
    assert 7 in marker_map.transforms
    marker_pose = marker_map.transforms[7]
    # Because marker is at same height (y_arcore = 1.2) as camera, z_world must be ~0 despite 15 deg camera pitch!
    assert abs(marker_pose[2, 3]) < 0.03
    assert np.isclose(marker_pose[1, 3], 1.5, atol=0.05)
