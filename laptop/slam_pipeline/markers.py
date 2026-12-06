from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

from .geometry import invert_transform, transform_points


@dataclass
class MarkerMap:
    dictionary_name: str
    marker_length_m: float
    transforms: dict[int, np.ndarray]
    world_frame: str = "surveyed_room"

    @classmethod
    def load(cls, path: Path) -> "MarkerMap":
        raw = json.loads(path.read_text(encoding="utf-8"))
        marker_length_m = float(raw["marker_length_m"])
        if not np.isfinite(marker_length_m) or marker_length_m <= 0:
            raise ValueError("marker_length_m must be a positive finite value in metres.")
        transforms: dict[int, np.ndarray] = {}
        for marker in raw.get("markers", []):
            marker_id = int(marker["id"])
            if marker_id in transforms:
                raise ValueError(f"Marker ID {marker_id} appears more than once in the map.")
            transform = np.asarray(marker["T_world_marker"], dtype=float)
            if transform.shape != (4, 4):
                raise ValueError(f"Marker {marker['id']} must have a 4x4 T_world_marker.")
            if not np.all(np.isfinite(transform)):
                raise ValueError(f"Marker {marker_id} has non-finite transform values.")
            if not np.allclose(transform[3], [0.0, 0.0, 0.0, 1.0], atol=1e-6):
                raise ValueError(f"Marker {marker_id} has an invalid homogeneous-transform last row.")
            rotation = transform[:3, :3]
            if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-3) or not np.isclose(
                np.linalg.det(rotation), 1.0, atol=1e-3
            ):
                raise ValueError(f"Marker {marker_id} rotation must be a proper orthonormal matrix.")
            transforms[marker_id] = transform
        if not transforms:
            raise ValueError("The marker map has no known markers.")
        return cls(
            dictionary_name=raw.get("dictionary", "DICT_4X4_50"),
            marker_length_m=marker_length_m,
            transforms=transforms,
            world_frame=raw.get("world_frame", "surveyed_room"),
        )

    def write(self, path: Path) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        markers = [
            {"id": marker_id, "T_world_marker": transform.tolist()}
            for marker_id, transform in sorted(self.transforms.items())
        ]
        path.write_text(
            json.dumps(
                {
                    "format_version": 1,
                    "dictionary": self.dictionary_name,
                    "marker_length_m": self.marker_length_m,
                    "world_frame": self.world_frame,
                    "markers": markers,
                },
                indent=2,
            )
            + "\n",
            encoding="utf-8",
        )


class ArucoDetector:
    def __init__(self, dictionary_name: str):
        if not hasattr(cv2, "aruco"):
            raise RuntimeError(
                "OpenCV ArUco is unavailable. Install opencv-contrib-python-headless."
            )
        dictionary_id = getattr(cv2.aruco, dictionary_name, None)
        if dictionary_id is None:
            raise ValueError(f"Unknown OpenCV ArUco dictionary: {dictionary_name}")
        self.dictionary = cv2.aruco.getPredefinedDictionary(dictionary_id)
        self.parameters = cv2.aruco.DetectorParameters()
        if hasattr(cv2.aruco, "ArucoDetector"):
            self.detector = cv2.aruco.ArucoDetector(self.dictionary, self.parameters)
        else:
            self.detector = None

    def detect(self, image: np.ndarray):
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        if self.detector is not None:
            corners, ids, rejected = self.detector.detectMarkers(gray)
        else:
            corners, ids, rejected = cv2.aruco.detectMarkers(
                gray, self.dictionary, parameters=self.parameters
            )
        return corners, ids, rejected


def marker_object_corners(size_m: float) -> np.ndarray:
    half = size_m / 2.0
    # Marker-local +x points right, +y points to the printed top edge,
    # and +z points out of the printed face toward the observer.
    return np.array(
        [
            [-half, half, 0.0],
            [half, half, 0.0],
            [half, -half, 0.0],
            [-half, -half, 0.0],
        ],
        dtype=np.float32,
    )


def solve_single_marker_ippe(
    local_corners: np.ndarray,
    image_corners: np.ndarray,
    camera_matrix: np.ndarray,
    distortion: np.ndarray,
    min_depth_m: float = 0.05,
) -> tuple[np.ndarray, np.ndarray, np.ndarray] | None:
    """Solve a single square marker pose with IPPE_SQUARE and cheirality validation."""
    try:
        retval, rvecs, tvecs, _ = cv2.solvePnPGeneric(
            local_corners,
            image_corners,
            camera_matrix,
            distortion,
            flags=cv2.SOLVEPNP_IPPE_SQUARE,
        )
    except cv2.error:
        return None
    if not retval or not rvecs:
        return None

    for rvec, tvec in zip(rvecs, tvecs):
        rvec_arr = np.asarray(rvec, dtype=float).reshape(3, 1)
        tvec_arr = np.asarray(tvec, dtype=float).reshape(3, 1)
        if not (np.all(np.isfinite(rvec_arr)) and np.all(np.isfinite(tvec_arr))):
            continue
        rotation_cm, _ = cv2.Rodrigues(rvec_arr)
        camera_from_marker = np.eye(4, dtype=float)
        camera_from_marker[:3, :3] = rotation_cm
        camera_from_marker[:3, 3] = tvec_arr.reshape(3)
        cam_corners = transform_points(camera_from_marker, local_corners)
        if np.all(cam_corners[:, 2] > min_depth_m):
            return camera_from_marker, rvec_arr, tvec_arr
    return None


def estimate_world_camera_pose(
    image: np.ndarray,
    camera_matrix: np.ndarray,
    distortion: np.ndarray,
    marker_map: MarkerMap,
    detector: ArucoDetector,
) -> tuple[np.ndarray | None, dict[str, object], np.ndarray]:
    corners, ids, _ = detector.detect(image)
    annotated = image.copy()
    ids_list = [] if ids is None else [int(value) for value in ids.flatten()]
    if ids is not None and len(ids):
        cv2.aruco.drawDetectedMarkers(annotated, corners, ids)

    object_points: list[np.ndarray] = []
    image_points: list[np.ndarray] = []
    used_ids: list[int] = []
    relative_poses: list[dict[str, object]] = []
    single_solutions: list[tuple[int, np.ndarray, np.ndarray, np.ndarray]] = []
    local_corners = marker_object_corners(marker_map.marker_length_m)
    for index, marker_id in enumerate(ids_list):
        transform_world_marker = marker_map.transforms.get(marker_id)
        if transform_world_marker is None:
            continue
        world_corners = transform_points(transform_world_marker, local_corners)
        image_corner_set = np.asarray(corners[index], dtype=np.float32).reshape(4, 2)
        object_points.extend(world_corners)
        image_points.extend(image_corner_set)
        used_ids.append(marker_id)
        solved_single = solve_single_marker_ippe(
            local_corners,
            image_corner_set,
            camera_matrix,
            distortion,
        )
        if solved_single is not None:
            camera_from_marker, marker_rvec, marker_tvec = solved_single
            relative_poses.append(
                {"id": marker_id, "T_camera_marker": camera_from_marker.tolist()}
            )
            single_solutions.append((marker_id, camera_from_marker, marker_rvec, marker_tvec))
            cv2.drawFrameAxes(
                annotated,
                camera_matrix,
                distortion,
                marker_rvec,
                marker_tvec,
                min(0.06, marker_map.marker_length_m * 0.3),
            )

    if len(used_ids) == 0:
        return None, {
            "marker_ids": ids_list,
            "used_ids": [],
            "relative_marker_poses": [],
            "reprojection_rms_px": "",
            "inliers": 0,
            "reason": "no mapped marker",
        }, annotated

    obj = np.asarray(object_points, dtype=np.float32)
    img = np.asarray(image_points, dtype=np.float32)

    if len(used_ids) == 1:
        if not single_solutions:
            return None, {
                "marker_ids": ids_list,
                "used_ids": used_ids,
                "relative_marker_poses": relative_poses,
                "reprojection_rms_px": "",
                "inliers": 0,
                "reason": "solvePnP failed or cheirality check failed",
            }, annotated
        marker_id, camera_from_marker, marker_rvec, marker_tvec = single_solutions[0]
        transform_world_marker = marker_map.transforms[marker_id]
        transform_world_camera = transform_world_marker @ invert_transform(camera_from_marker)
        projected, _ = cv2.projectPoints(
            local_corners, marker_rvec, marker_tvec, camera_matrix, distortion
        )
        error = projected.reshape(-1, 2) - img
        reprojection_rms = float(np.sqrt(np.mean(np.sum(error * error, axis=1))))
        inlier_count = 4
        marker_distance = float(
            np.linalg.norm(transform_world_marker[:3, 3] - transform_world_camera[:3, 3])
        )
        report = {
            "marker_ids": ids_list,
            "used_ids": used_ids,
            "relative_marker_poses": relative_poses,
            "reprojection_rms_px": reprojection_rms,
            "inliers": inlier_count,
            "mean_marker_distance_m": marker_distance,
            "reason": "ok",
        }
        return transform_world_camera, report, annotated

    try:
        success, rvec, tvec, inliers = cv2.solvePnPRansac(
            obj,
            img,
            camera_matrix,
            distortion,
            iterationsCount=150,
            reprojectionError=4.0,
            confidence=0.995,
            flags=cv2.SOLVEPNP_ITERATIVE,
        )
    except cv2.error:
        success, rvec, tvec = cv2.solvePnP(
            obj, img, camera_matrix, distortion, flags=cv2.SOLVEPNP_EPNP
        )
        inliers = np.arange(len(obj), dtype=np.int32).reshape(-1, 1) if success else None

    if not success or inliers is None or len(inliers) < 4:
        return None, {
            "marker_ids": ids_list,
            "used_ids": used_ids,
            "relative_marker_poses": relative_poses,
            "reprojection_rms_px": "",
            "inliers": 0,
            "reason": "solvePnP failed",
        }, annotated

    inlier_idx = inliers.reshape(-1)
    try:
        refined_ok, refined_rvec, refined_tvec = cv2.solvePnP(
            obj[inlier_idx],
            img[inlier_idx],
            camera_matrix,
            distortion,
            rvec=rvec.copy(),
            tvec=tvec.copy(),
            useExtrinsicGuess=True,
            flags=cv2.SOLVEPNP_ITERATIVE,
        )
        if refined_ok:
            rvec, tvec = refined_rvec, refined_tvec
    except cv2.error:
        pass

    rotation_camera_world, _ = cv2.Rodrigues(rvec)
    transform_camera_world = np.eye(4, dtype=float)
    transform_camera_world[:3, :3] = rotation_camera_world
    transform_camera_world[:3, 3] = np.asarray(tvec).reshape(3)
    cam_inliers = transform_points(transform_camera_world, obj[inlier_idx])
    if not np.all(np.isfinite(transform_camera_world)) or np.any(cam_inliers[:, 2] <= 0.05):
        return None, {
            "marker_ids": ids_list,
            "used_ids": used_ids,
            "relative_marker_poses": relative_poses,
            "reprojection_rms_px": "",
            "inliers": 0,
            "reason": "cheirality check failed",
        }, annotated

    transform_world_camera = invert_transform(transform_camera_world)
    projected, _ = cv2.projectPoints(obj[inlier_idx], rvec, tvec, camera_matrix, distortion)
    error = projected.reshape(-1, 2) - img[inlier_idx]
    reprojection_rms = float(np.sqrt(np.mean(np.sum(error * error, axis=1))))
    inlier_count = int(len(inlier_idx))
    inlier_marker_ids = sorted({used_ids[int(idx // 4)] for idx in inlier_idx})
    marker_distances = [
        float(np.linalg.norm(transform[:3, 3] - transform_world_camera[:3, 3]))
        for marker_id in (inlier_marker_ids or used_ids)
        if (transform := marker_map.transforms.get(marker_id)) is not None
    ]
    report = {
        "marker_ids": ids_list,
        "used_ids": used_ids,
        "relative_marker_poses": relative_poses,
        "reprojection_rms_px": reprojection_rms,
        "inliers": inlier_count,
        "mean_marker_distance_m": float(np.mean(marker_distances)) if marker_distances else 0.0,
        "reason": "ok",
    }

    return transform_world_camera, report, annotated


def generate_marker_image(dictionary_name: str, marker_id: int, pixels: int = 700) -> np.ndarray:
    dictionary_id = getattr(cv2.aruco, dictionary_name)
    dictionary = cv2.aruco.getPredefinedDictionary(dictionary_id)
    if hasattr(cv2.aruco, "generateImageMarker"):
        return cv2.aruco.generateImageMarker(dictionary, int(marker_id), pixels)
    result = np.zeros((pixels, pixels), dtype=np.uint8)
    cv2.aruco.drawMarker(dictionary, int(marker_id), pixels, result, 1)
    return result
