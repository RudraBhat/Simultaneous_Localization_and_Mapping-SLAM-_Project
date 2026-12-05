from __future__ import annotations

import csv
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from slam_pipeline.session import Frame
from slam_pipeline.time_sync import estimate_time_offset


def test_estimate_time_offset_recovers_nonzero_offset(tmp_path: Path):
    # Create synthetic gyro & camera trajectories with a true +0.180 s offset:
    # gyro(t + 0.180) matches camera angular speed at t.
    true_offset = 0.180
    gyro_t = np.arange(0.0, 6.0, 0.005)
    # Non-uniform asymmetric angular rate profile so correlation peak is sharp and unique
    def rate_fn(t: np.ndarray) -> np.ndarray:
        return 0.8 * np.exp(-((t - 2.1) / 0.35) ** 2) + 1.3 * np.exp(-((t - 4.0) / 0.25) ** 2) + 0.1

    gyro_rates = rate_fn(gyro_t)
    imu_path = tmp_path / "imu.csv"
    with imu_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["timestamp_ns", "sensor", "x", "y", "z", "accuracy"])
        for t, w in zip(gyro_t, gyro_rates):
            writer.writerow([int(round(t * 1e9)), "gyroscope", 0.0, 0.0, float(w), 3])

    # Camera frames spanning [0.0, 5.8] at 20 Hz; integrate camera angular speed around z
    cam_t = np.arange(0.0, 5.8, 0.05)
    frames: list[Frame] = []
    yaw = 0.0
    for idx, t in enumerate(cam_t):
        if idx > 0:
            dt = cam_t[idx] - cam_t[idx - 1]
            mid_t = 0.5 * (cam_t[idx] + cam_t[idx - 1])
            yaw += float(rate_fn(np.array([mid_t + true_offset]))[0]) * dt
        pose = np.eye(4, dtype=float)
        pose[:3, :3] = Rotation.from_euler("z", yaw).as_matrix()
        frames.append(
            Frame(
                index=idx,
                timestamp_ns=int(round(t * 1e9)),
                image_path=tmp_path / f"frame_{idx}.jpg",
                tracking_state="TRACKING",
                pose_arcore_cv=pose,
                camera_matrix=np.eye(3),
                width=640,
                height=480,
            )
        )

    result = estimate_time_offset(tmp_path, frames)
    assert result["status"] == "estimated"
    assert abs(float(result["imu_timestamp_offset_s"]) - true_offset) <= 0.01
    assert float(result["correlation"]) > 0.99
