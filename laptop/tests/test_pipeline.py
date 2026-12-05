from __future__ import annotations

import csv
from pathlib import Path

from slam_pipeline.demo import create_synthetic_session
from slam_pipeline.pipeline import process_session


def test_demo_pipeline_end_to_end(tmp_path: Path):
    session_dir, map_path = create_synthetic_session(tmp_path / "demo", frame_count=31)
    out_dir = tmp_path / "report"
    summary = process_session(session_dir, map_path, out_dir, annotate_every=10)

    baseline_metrics = summary["trajectory_metrics"]["baseline"]
    corrected_metrics = summary["trajectory_metrics"]["corrected"]
    assert corrected_metrics["ate_rmse_m"] < baseline_metrics["ate_rmse_m"]
    assert "orientation_rmse_deg" in corrected_metrics
    assert "loop_closure_position_error_m" in corrected_metrics

    with (out_dir / "marker_observations.csv").open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    assert rows[0]["reason"] == "initialized from anchor marker"
    assert rows[0]["filter_update"] == ""


def test_pipeline_tracking_gap_and_mahalanobis_rejection_reasons(tmp_path: Path):
    session_dir, map_path = create_synthetic_session(tmp_path / "demo", frame_count=25)
    frames_csv = session_dir / "frames.csv"
    with frames_csv.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))

    # Case 1: Tracking pause on frames 8..9, then frame 10 recovers WITHOUT a marker (blank image),
    # then frame 11 recovers with visible markers, and frame 15 has a huge VIO jump.
    import cv2
    import numpy as np

    blank = np.full((480, 640, 3), 235, dtype=np.uint8)
    cv2.imwrite(str(session_dir / rows[10]["image_file"]), blank)
    cv2.imwrite(str(session_dir / rows[15]["image_file"]), blank)
    rows[8]["tracking_state"] = "PAUSED"
    rows[9]["tracking_state"] = "PAUSED"
    # Huge VIO jump between frame 14 and 15 (with no marker on frame 15)
    rows[15]["tx"] = str(float(rows[15]["tx"]) + 5.0)

    with frames_csv.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    out_dir = tmp_path / "report_gap"
    summary = process_session(session_dir, map_path, out_dir, annotate_every=0)
    with (out_dir / "marker_observations.csv").open(newline="", encoding="utf-8") as stream:
        obs = list(csv.DictReader(stream))

    assert obs[8]["reason"] == "ARCore tracking inactive"
    assert obs[10]["reason"] == "tracking resumed without marker; covariance inflated"
    assert obs[11]["filter_update"] == "True"
    assert obs[11]["reason"] == "ok"
    assert obs[15]["reason"] == "skipped large VIO jump; covariance inflated"
    assert summary["relocalization"]["events"] == 1
    assert summary["relocalization"]["mean_relocalization_time_s"] > 0.2


def test_pipeline_relocalizes_with_marker_and_labels_rejection(tmp_path: Path):
    session_dir, map_path = create_synthetic_session(tmp_path / "demo", frame_count=21)
    frames_csv = session_dir / "frames.csv"
    with frames_csv.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))

    # Pause on frame 6, recover WITH marker on frame 7 -> relocalized from marker
    rows[6]["tracking_state"] = "PAUSED"
    # Corrupt marker_map slightly? No, for Mahalanobis rejection test we can shift tx by +1.2m on frame 12 ONLY if jump < 1.5m:
    # Actually shift frame 12 tx by +0.8m (< 1.5m jump threshold so predict() runs!) while frame 12 image still sees marker at true pose!
    # That makes predict() move +0.8m away from marker while covariance is tight -> Mahalanobis gate MUST reject!
    rows[12]["tx"] = str(float(rows[12]["tx"]) + 0.8)

    with frames_csv.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    out_dir = tmp_path / "report_reloc"
    summary = process_session(session_dir, map_path, out_dir, annotate_every=0)
    with (out_dir / "marker_observations.csv").open(newline="", encoding="utf-8") as stream:
        obs = list(csv.DictReader(stream))

    assert obs[7]["reason"] == "relocalized from marker"
    assert obs[12]["filter_update"] == "False"
    assert obs[12]["reason"] == "rejected by Mahalanobis gate"
    assert summary["marker_updates_rejected"] >= 1
