from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np

from .fusion import FilterUpdate, PoseCorrectionFilter, marker_measurement_covariance
from .geometry import invert_transform, pose_residual


def covariance_from_report(measurement: np.ndarray, report: dict[str, object]) -> np.ndarray:
    """Build a 6-DoF measurement covariance matrix from a marker PnP report."""
    used_count = max(1, len(report.get("used_ids", [])))
    rms = float(report.get("reprojection_rms_px") or 0.0)
    mean_distance = float(report.get("mean_marker_distance_m") or 0.0)
    return marker_measurement_covariance(measurement, used_count, rms, mean_distance)


@dataclass
class TrackerStep:
    pose: np.ndarray | None
    baseline_pose: np.ndarray | None
    update: FilterUpdate | None
    reason: str
    initialized_now: bool = False
    relocalized: bool = False


class OnlineSlamTracker:
    """Stateful 6-DoF EKF tracker shared by offline replay and live streaming."""

    def __init__(self, world_from_arcore: np.ndarray | None = None):
        self.world_from_arcore = None if world_from_arcore is None else world_from_arcore.copy()
        self.filter_state: PoseCorrectionFilter | None = None
        self.previous_pose_arcore: np.ndarray | None = None
        self.previous_timestamp_ns: int | None = None
        self.frame_index: int = 0
        self.tracking_gap: bool = False
        self.gap_started_ns: int | None = None
        self.marker_updates_accepted: int = 0
        self.marker_updates_rejected: int = 0
        self.relocalization_events: list[dict[str, float]] = []
        self.last_seen_marker_frame: dict[int, int] = {}
        self.marker_loop_closures: list[dict[str, float]] = []

    @property
    def is_initialized(self) -> bool:
        return self.filter_state is not None

    def initialize_from_pose(
        self,
        initial_world_pose: np.ndarray,
        pose_arcore_cv: np.ndarray,
        timestamp_ns: int,
        world_from_arcore: np.ndarray | None = None,
        initial_covariance: np.ndarray | None = None,
    ) -> None:
        if world_from_arcore is not None:
            self.world_from_arcore = world_from_arcore.copy()
        self.filter_state = PoseCorrectionFilter(
            initial_world_pose, initial_covariance=initial_covariance
        )
        self.previous_pose_arcore = pose_arcore_cv.copy()
        self.previous_timestamp_ns = int(timestamp_ns)

    def step(
        self,
        timestamp_ns: int,
        tracking_state: str,
        pose_arcore_cv: np.ndarray,
        measurement: np.ndarray | None,
        report: dict[str, object],
        *,
        is_anchor_frame: bool = False,
    ) -> TrackerStep:
        index = self.frame_index
        self.frame_index += 1
        is_tracking = tracking_state.upper() == "TRACKING"

        if self.filter_state is None:
            if not is_tracking or measurement is None:
                baseline_pose = (
                    self.world_from_arcore @ pose_arcore_cv
                    if self.world_from_arcore is not None
                    else None
                )
                return TrackerStep(
                    pose=baseline_pose.copy() if baseline_pose is not None else None,
                    baseline_pose=baseline_pose,
                    update=None,
                    reason="not initialized" if not is_tracking else "waiting for anchor marker",
                )
            if self.world_from_arcore is None:
                self.world_from_arcore = measurement @ invert_transform(pose_arcore_cv)
            anchor_cov = covariance_from_report(measurement, report)
            self.initialize_from_pose(
                measurement,
                pose_arcore_cv,
                timestamp_ns,
                initial_covariance=anchor_cov,
            )
            for mid in report.get("used_ids", []):
                self.last_seen_marker_frame[int(mid)] = index
            return TrackerStep(
                pose=self.filter_state.pose.copy(),
                baseline_pose=self.world_from_arcore @ pose_arcore_cv,
                update=None,
                reason="initialized from anchor marker",
                initialized_now=True,
            )

        baseline_pose = (
            self.world_from_arcore @ pose_arcore_cv
            if self.world_from_arcore is not None
            else None
        )

        if not is_tracking:
            if self.gap_started_ns is None:
                self.gap_started_ns = int(timestamp_ns)
            self.tracking_gap = True
            return TrackerStep(
                pose=self.filter_state.pose.copy(),
                baseline_pose=baseline_pose,
                update=None,
                reason="ARCore tracking inactive",
            )

        relocalized = False
        large_jump_skipped = False
        gap_recovered_without_marker = False
        initialized_from_anchor = is_anchor_frame and index == 0

        if not is_anchor_frame and self.previous_pose_arcore is not None and self.previous_timestamp_ns is not None:
            if self.tracking_gap:
                dt_gap = max(0.0, (int(timestamp_ns) - self.previous_timestamp_ns) / 1e9)
                if measurement is not None:
                    reloc_cov = covariance_from_report(measurement, report)
                    self.filter_state = PoseCorrectionFilter(
                        measurement, initial_covariance=reloc_cov
                    )
                    self.marker_updates_accepted += 1
                    relocalized = True
                    reloc_start = (
                        self.gap_started_ns
                        if self.gap_started_ns is not None
                        else self.previous_timestamp_ns
                    )
                    self.relocalization_events.append(
                        {
                            "relocalized_timestamp_ns": int(timestamp_ns),
                            "relocalization_time_s": max(0.0, (int(timestamp_ns) - reloc_start) / 1e9),
                            "x": float(measurement[0, 3]),
                            "y": float(measurement[1, 3]),
                            "z": float(measurement[2, 3]),
                        }
                    )
                    self.gap_started_ns = None
                else:
                    self.filter_state.inflate_covariance(
                        position_sigma_m=min(5.0, 0.25 + 0.25 * dt_gap),
                        angle_sigma_deg=min(60.0, 10.0 + 8.0 * dt_gap),
                    )
                    gap_recovered_without_marker = True
                self.tracking_gap = False
            else:
                relative = invert_transform(self.previous_pose_arcore) @ pose_arcore_cv
                dt_s = max(0.0, (int(timestamp_ns) - self.previous_timestamp_ns) / 1e9)
                delta_distance = float(np.linalg.norm(relative[:3, 3]))
                delta_angle = float(np.linalg.norm(cv2.Rodrigues(relative[:3, :3])[0]))
                if delta_distance < 1.5 and delta_angle < math.radians(100):
                    self.filter_state.predict(relative, dt_s)
                else:
                    self.filter_state.inflate_covariance(
                        position_sigma_m=min(5.0, max(0.5, delta_distance)),
                        angle_sigma_deg=min(60.0, max(15.0, math.degrees(delta_angle))),
                    )
                    large_jump_skipped = True

        self.previous_pose_arcore = pose_arcore_cv.copy()
        self.previous_timestamp_ns = int(timestamp_ns)

        update: FilterUpdate | None = None
        if measurement is not None and not relocalized and not is_anchor_frame:
            used_ids = [int(mid) for mid in report.get("used_ids", [])]
            reobserved_ids = [
                mid
                for mid in used_ids
                if mid in self.last_seen_marker_frame
                and (index - self.last_seen_marker_frame[mid]) >= 5
            ]
            if reobserved_ids:
                pre_residual = pose_residual(self.filter_state.pose, measurement)
                self.marker_loop_closures.append(
                    {
                        "frame_index": index,
                        "marker_ids": reobserved_ids,
                        "position_residual_m": float(np.linalg.norm(pre_residual[:3])),
                        "angle_residual_deg": float(np.rad2deg(np.linalg.norm(pre_residual[3:]))),
                    }
                )
            covariance = covariance_from_report(measurement, report)
            update = self.filter_state.update(measurement, covariance)
            if update.accepted:
                self.marker_updates_accepted += 1
                if self.gap_started_ns is not None:
                    self.relocalization_events.append(
                        {
                            "relocalized_timestamp_ns": int(timestamp_ns),
                            "relocalization_time_s": max(
                                0.0, (int(timestamp_ns) - self.gap_started_ns) / 1e9
                            ),
                            "x": float(self.filter_state.pose[0, 3]),
                            "y": float(self.filter_state.pose[1, 3]),
                            "z": float(self.filter_state.pose[2, 3]),
                        }
                    )
                    self.gap_started_ns = None
            else:
                self.marker_updates_rejected += 1

        for mid in report.get("used_ids", []):
            self.last_seen_marker_frame[int(mid)] = index

        if is_anchor_frame:
            reason = "initialized from anchor marker"
        elif relocalized:
            reason = "relocalized from marker"
        elif update is not None and not update.accepted:
            reason = "rejected by Mahalanobis gate"
        elif gap_recovered_without_marker:
            reason = "tracking resumed without marker; covariance inflated"
        elif large_jump_skipped:
            reason = "skipped large VIO jump; covariance inflated"
        elif update is not None and update.accepted:
            reason = "ok"
        else:
            reason = str(report.get("reason") or "no mapped marker")

        return TrackerStep(
            pose=self.filter_state.pose.copy(),
            baseline_pose=baseline_pose,
            update=update,
            reason=reason,
            initialized_now=initialized_from_anchor,
            relocalized=relocalized,
        )
