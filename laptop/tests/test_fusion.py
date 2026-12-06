from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation

from slam_pipeline.fusion import (
    PoseCorrectionFilter,
    aligned_baseline,
    trajectory_errors,
)
from slam_pipeline.geometry import apply_pose_error, pose_residual


def test_ekf_predict_jacobian_matches_numerical_perturbation():
    # Arbitrary non-trivial pose and relative VIO increment
    pose = np.eye(4, dtype=float)
    pose[:3, :3] = Rotation.from_euler("xyz", [12.0, -25.0, 48.0], degrees=True).as_matrix()
    pose[:3, 3] = [1.5, -0.7, 1.2]

    rel = np.eye(4, dtype=float)
    rel[:3, :3] = Rotation.from_euler("xyz", [3.0, -4.0, 18.0], degrees=True).as_matrix()
    rel[:3, 3] = [0.35, -0.15, 0.08]

    # Run filter predict with known initial covariance (zero process noise isolated via difference)
    p0 = np.diag([0.04, 0.09, 0.02, 0.01, 0.03, 0.05])
    filt_with_p0 = PoseCorrectionFilter(pose, initial_covariance=p0)
    filt_with_p0.predict(rel, dt_s=0.1)

    filt_zero_p0 = PoseCorrectionFilter(pose, initial_covariance=np.zeros((6, 6)))
    filt_zero_p0.predict(rel, dt_s=0.1)
    propagated_cov = filt_with_p0.covariance - filt_zero_p0.covariance

    # Compute numerical Jacobian F_num by perturbing each of 6 error-state components
    eps = 1e-6
    nom_next = pose @ rel
    f_num = np.zeros((6, 6), dtype=float)
    for j in range(6):
        e_plus = np.zeros(6)
        e_plus[j] = eps
        e_minus = np.zeros(6)
        e_minus[j] = -eps
        res_plus = pose_residual(nom_next, apply_pose_error(pose, e_plus) @ rel)
        res_minus = pose_residual(nom_next, apply_pose_error(pose, e_minus) @ rel)
        f_num[:, j] = (res_plus - res_minus) / (2.0 * eps)

    expected_cov = f_num @ p0 @ f_num.T
    assert np.allclose(propagated_cov, expected_cov, atol=1e-9)


def test_ekf_default_gate_threshold_rejects_moderate_6dof_outlier():
    pose = np.eye(4, dtype=float)
    tight_cov = np.diag([0.02**2] * 3 + [np.deg2rad(1.5) ** 2] * 3)
    filt = PoseCorrectionFilter(pose, initial_covariance=tight_cov)

    meas = np.eye(4, dtype=float)
    meas[:3, 3] = [0.15, 0.0, 0.0]  # ~5.3 sigma jump -> chi2 ~ 28 (would pass 60, must fail 16.81!)
    meas_cov = np.diag([0.02**2] * 3 + [np.deg2rad(1.5) ** 2] * 3)

    update = filt.update(meas, meas_cov)
    assert not update.accepted
    assert 16.81 < update.mahalanobis < 60.0
    assert np.allclose(filt.pose, pose)


def test_aligned_baseline_averages_multiple_anchor_observations():
    true_world_from_arcore = np.eye(4, dtype=float)
    true_world_from_arcore[:3, :3] = Rotation.from_euler("z", 35.0, degrees=True).as_matrix()
    true_world_from_arcore[:3, 3] = [1.0, -2.0, 0.5]

    rng = np.random.default_rng(42)
    arcore_poses = []
    observations = []
    for i in range(10):
        world_cam = np.eye(4, dtype=float)
        world_cam[:3, 3] = [0.1 * i, 0.0, 1.2]
        arcore_poses.append(np.linalg.inv(true_world_from_arcore) @ world_cam)
        noisy_world = world_cam.copy()
        noisy_world[:3, 3] += rng.normal(0.0, 0.03, size=3)
        observations.append((i, noisy_world))

    # Compare single-frame anchor vs multi-frame anchor
    single_wfa, _ = aligned_baseline(arcore_poses, 0, observations[0][1])
    multi_wfa, _ = aligned_baseline(arcore_poses, 0, observations[0][1], anchor_observations=observations)
    single_err = np.linalg.norm(single_wfa[:3, 3] - true_world_from_arcore[:3, 3])
    multi_err = np.linalg.norm(multi_wfa[:3, 3] - true_world_from_arcore[:3, 3])
    assert multi_err < single_err


def test_trajectory_errors_reports_orientation_loop_and_relocalization():
    ts = np.array([1_000_000_000, 2_000_000_000, 3_000_000_000, 4_000_000_000], dtype=np.int64)
    gt_rots = [
        Rotation.from_euler("z", deg, degrees=True).as_matrix()
        for deg in (0.0, 90.0, 180.0, 0.0)
    ]
    gt_xyz = np.array([[0.0, 0.0, 1.0], [1.0, 0.0, 1.0], [1.0, 1.0, 1.0], [0.0, 0.0, 1.0]])
    gt_rows = [
        {
            "timestamp_ns": int(t),
            "x": float(p[0]),
            "y": float(p[1]),
            "z": float(p[2]),
            "qx": float(q[0]),
            "qy": float(q[1]),
            "qz": float(q[2]),
            "qw": float(q[3]),
        }
        for t, p, q in zip(ts, gt_xyz, [Rotation.from_matrix(r).as_quat() for r in gt_rots])
    ]

    est_xyz = gt_xyz + np.array([[0.0, 0.0, 0.0], [0.02, 0.0, 0.0], [0.04, 0.0, 0.0], [0.06, 0.0, 0.0]])
    est_rots = np.asarray(
        [
            r @ Rotation.from_euler("z", 2.0, degrees=True).as_matrix()
            for r in gt_rots
        ]
    )
    reloc_events = [
        {"relocalized_timestamp_ns": 3_000_000_000, "relocalization_time_s": 1.25, "x": 1.04, "y": 1.0, "z": 1.0}
    ]
    metrics = trajectory_errors(
        ts,
        est_xyz,
        gt_rows,
        estimated_rotations=est_rots,
        relocalization_events=reloc_events,
    )

    assert np.isclose(metrics["mean_orientation_error_deg"], 2.0, atol=1e-4)
    assert np.isclose(metrics["loop_closure_position_error_m"], 0.06, atol=1e-6)
    assert np.isclose(metrics["loop_closure_orientation_error_deg"], 0.0, atol=1e-4)
    assert metrics["relocalization_count"] == 1
    assert np.isclose(metrics["mean_relocalization_time_s"], 1.25, atol=1e-6)
    assert np.isclose(metrics["mean_relocalization_error_m"], 0.04, atol=1e-6)
