from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from .geometry import apply_pose_error, invert_transform, pose_residual


def _skew(vector: np.ndarray) -> np.ndarray:
    x, y, z = float(vector[0]), float(vector[1]), float(vector[2])
    return np.array(
        [
            [0.0, -z, y],
            [z, 0.0, -x],
            [-y, x, 0.0],
        ],
        dtype=float,
    )


@dataclass
class FilterUpdate:
    accepted: bool
    mahalanobis: float
    position_correction_m: float
    angle_correction_deg: float


class PoseCorrectionFilter:
    """Six-degree-of-freedom error-state EKF around a continuous VIO pose stream."""

    def __init__(
        self,
        initial_pose: np.ndarray,
        initial_covariance: np.ndarray | None = None,
    ):
        self.pose = initial_pose.copy()
        if initial_covariance is not None:
            cov = np.asarray(initial_covariance, dtype=float).copy()
            if cov.shape != (6, 6):
                raise ValueError("initial_covariance must have shape (6, 6).")
            self.covariance = 0.5 * (cov + cov.T)
        else:
            self.covariance = np.diag(
                [0.08**2, 0.08**2, 0.10**2, np.deg2rad(8) ** 2, np.deg2rad(8) ** 2, np.deg2rad(10) ** 2]
            )

    def predict(self, relative_vio_pose: np.ndarray, dt_s: float) -> None:
        rotation_world = self.pose[:3, :3]
        delta_translation = relative_vio_pose[:3, 3]
        delta_rotation = relative_vio_pose[:3, :3]

        jacobian = np.eye(6, dtype=float)
        jacobian[:3, 3:] = -rotation_world @ _skew(delta_translation)
        jacobian[3:, 3:] = delta_rotation.T

        distance = float(np.linalg.norm(delta_translation))
        angle = float(np.linalg.norm(Rotation.from_matrix(delta_rotation).as_rotvec()))
        self.pose = self.pose @ relative_vio_pose
        position_sigma = 0.008 + 0.025 * distance + 0.004 * max(dt_s, 0.0)
        rotation_sigma = np.deg2rad(0.15 + 0.7 * np.rad2deg(angle))
        process_noise = np.diag(
            [position_sigma**2] * 3 + [rotation_sigma**2] * 3
        )
        self.covariance = jacobian @ self.covariance @ jacobian.T + process_noise
        self.covariance = 0.5 * (self.covariance + self.covariance.T)

    def inflate_covariance(self, position_sigma_m: float, angle_sigma_deg: float) -> None:
        """Increase state uncertainty after unmodeled tracking gaps or skipped VIO jumps."""
        pos_var = max(0.0, float(position_sigma_m)) ** 2
        rot_var = np.deg2rad(max(0.0, float(angle_sigma_deg))) ** 2
        inflation = np.diag([pos_var] * 3 + [rot_var] * 3)
        self.covariance = self.covariance + inflation
        # Cap diagonal variance so the filter stays numerically well-conditioned.
        max_diag = np.array([100.0] * 3 + [np.pi**2] * 3, dtype=float)
        for i in range(6):
            if self.covariance[i, i] > max_diag[i]:
                self.covariance[i, i] = max_diag[i]
        self.covariance = 0.5 * (self.covariance + self.covariance.T)

    def update(
        self,
        measurement_pose: np.ndarray,
        measurement_covariance: np.ndarray,
        gate_threshold: float = 16.81,
    ) -> FilterUpdate:
        residual = pose_residual(self.pose, measurement_pose)
        innovation_covariance = self.covariance + measurement_covariance
        solved = np.linalg.solve(innovation_covariance, residual)
        mahalanobis = float(residual @ solved)
        if not np.isfinite(mahalanobis) or mahalanobis > gate_threshold:
            return FilterUpdate(False, mahalanobis, 0.0, 0.0)

        gain = np.linalg.solve(innovation_covariance.T, self.covariance.T).T
        correction = gain @ residual
        self.pose = apply_pose_error(self.pose, correction)
        identity = np.eye(6)
        left = identity - gain
        self.covariance = left @ self.covariance @ left.T + gain @ measurement_covariance @ gain.T
        self.covariance = 0.5 * (self.covariance + self.covariance.T)
        return FilterUpdate(
            True,
            mahalanobis,
            float(np.linalg.norm(correction[:3])),
            float(np.rad2deg(np.linalg.norm(correction[3:]))),
        )


def marker_measurement_covariance(
    world_camera_pose: np.ndarray,
    marker_count: int,
    reprojection_rms_px: float,
    distance_m: float | None = None,
) -> np.ndarray:
    distance = float(distance_m) if distance_m is not None else float(np.linalg.norm(world_camera_pose[:3, 3]))
    pixel_error = max(0.0, float(reprojection_rms_px))
    independent_tags = max(1, marker_count)
    position_sigma = (0.015 + 0.004 * distance**2 + 0.002 * pixel_error) / np.sqrt(independent_tags)
    angle_sigma_deg = (1.0 + 0.45 * distance + 0.3 * pixel_error) / np.sqrt(independent_tags)
    return np.diag(
        [position_sigma**2] * 3 + [np.deg2rad(angle_sigma_deg) ** 2] * 3
    )


def aligned_baseline(
    arcore_poses: list[np.ndarray],
    anchor_index: int,
    anchor_world_camera_pose: np.ndarray,
    anchor_observations: list[tuple[int, np.ndarray]] | None = None,
) -> tuple[np.ndarray, list[np.ndarray]]:
    observations = anchor_observations or [(anchor_index, anchor_world_camera_pose)]
    if len(observations) == 1:
        idx, world_cam = observations[0]
        world_from_arcore = world_cam @ invert_transform(arcore_poses[idx])
    else:
        candidates = [
            world_cam @ invert_transform(arcore_poses[idx])
            for idx, world_cam in observations
        ]
        mean_rotation = Rotation.from_matrix(
            np.asarray([candidate[:3, :3] for candidate in candidates])
        ).mean().as_matrix()
        translations = np.asarray(
            [
                world_cam[:3, 3] - mean_rotation @ arcore_poses[idx][:3, 3]
                for idx, world_cam in observations
            ]
        )
        world_from_arcore = np.eye(4, dtype=float)
        world_from_arcore[:3, :3] = mean_rotation
        world_from_arcore[:3, 3] = np.median(translations, axis=0)
    return world_from_arcore, [world_from_arcore @ pose for pose in arcore_poses]


def trajectory_errors(
    timestamps_ns: np.ndarray,
    estimated_positions: np.ndarray,
    ground_truth_rows: list[dict[str, float]],
    estimated_rotations: np.ndarray | None = None,
    relocalization_events: list[dict[str, float]] | None = None,
) -> dict[str, float]:
    if len(ground_truth_rows) < 2:
        return {}
    gt_time = np.asarray([row["timestamp_ns"] for row in ground_truth_rows], dtype=np.int64)
    gt_xyz = np.asarray([[row["x"], row["y"], row["z"]] for row in ground_truth_rows], dtype=float)
    order = np.argsort(gt_time)
    gt_time = gt_time[order]
    gt_xyz = gt_xyz[order]
    valid = (timestamps_ns >= gt_time[0]) & (timestamps_ns <= gt_time[-1])
    if not np.any(valid):
        return {}
    query = timestamps_ns[valid]
    est_valid = estimated_positions[valid]
    aligned_gt = np.column_stack(
        [np.interp(query, gt_time, gt_xyz[:, axis]) for axis in range(3)]
    )
    errors = np.linalg.norm(est_valid - aligned_gt, axis=1)
    travelled = float(np.sum(np.linalg.norm(np.diff(est_valid, axis=0), axis=1)))
    metrics: dict[str, float] = {
        "samples": int(len(errors)),
        "ate_rmse_m": float(np.sqrt(np.mean(errors**2))),
        "mean_position_error_m": float(np.mean(errors)),
        "endpoint_error_m": float(errors[-1]),
        "drift_per_m": float(errors[-1] / max(travelled, 1e-6)),
    }

    has_gt_orientation = all(
        all(k in row for k in ("qx", "qy", "qz", "qw")) for row in ground_truth_rows
    )
    gt_rot_valid: np.ndarray | None = None
    est_rot_valid: np.ndarray | None = None
    if has_gt_orientation and estimated_rotations is not None:
        gt_quats = np.asarray(
            [[row["qx"], row["qy"], row["qz"], row["qw"]] for row in ground_truth_rows],
            dtype=float,
        )[order]
        unique_mask = np.concatenate([[True], np.diff(gt_time) > 0])
        if int(np.sum(unique_mask)) >= 2:
            slerp = Slerp(gt_time[unique_mask], Rotation.from_quat(gt_quats[unique_mask]))
            clamped_query = np.clip(query, gt_time[unique_mask][0], gt_time[unique_mask][-1])
            gt_rot_valid = slerp(clamped_query).as_matrix()
            est_rot_valid = np.asarray(estimated_rotations, dtype=float)[valid]
            angle_errors_deg = np.array(
                [
                    np.rad2deg(Rotation.from_matrix(r_est.T @ r_gt).magnitude())
                    for r_est, r_gt in zip(est_rot_valid, gt_rot_valid)
                ],
                dtype=float,
            )
            metrics["orientation_rmse_deg"] = float(np.sqrt(np.mean(angle_errors_deg**2)))
            metrics["mean_orientation_error_deg"] = float(np.mean(angle_errors_deg))
            metrics["endpoint_orientation_error_deg"] = float(angle_errors_deg[-1])

    if len(aligned_gt) >= 4 and float(np.linalg.norm(aligned_gt[-1] - aligned_gt[0])) <= 0.5:
        metrics["loop_closure_position_error_m"] = float(
            np.linalg.norm((est_valid[-1] - est_valid[0]) - (aligned_gt[-1] - aligned_gt[0]))
        )
        if gt_rot_valid is not None and est_rot_valid is not None:
            rel_est = est_rot_valid[0].T @ est_rot_valid[-1]
            rel_gt = gt_rot_valid[0].T @ gt_rot_valid[-1]
            metrics["loop_closure_orientation_error_deg"] = float(
                np.rad2deg(Rotation.from_matrix(rel_est.T @ rel_gt).magnitude())
            )

    if relocalization_events:
        times = [float(event["relocalization_time_s"]) for event in relocalization_events]
        metrics["relocalization_count"] = int(len(relocalization_events))
        metrics["mean_relocalization_time_s"] = float(np.mean(times))
        metrics["max_relocalization_time_s"] = float(np.max(times))
        reloc_errors: list[float] = []
        for event in relocalization_events:
            ts = int(event["relocalized_timestamp_ns"])
            if gt_time[0] <= ts <= gt_time[-1]:
                gt_pos = np.array([np.interp(ts, gt_time, gt_xyz[:, a]) for a in range(3)], dtype=float)
                est_pos = np.array([event["x"], event["y"], event["z"]], dtype=float)
                reloc_errors.append(float(np.linalg.norm(est_pos - gt_pos)))
        if reloc_errors:
            metrics["mean_relocalization_error_m"] = float(np.mean(reloc_errors))

    return metrics
