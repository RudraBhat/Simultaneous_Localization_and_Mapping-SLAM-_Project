# IE415 Phone–Laptop SLAM Project Plan

## Project decisions and source authority

- **User-selected system:** Android phone for sensing and live status; laptop for real-time estimation, mapping, evaluation, and visualization, with offline replay of exported or archived sessions. Python is the main laptop implementation language.
- **Course requirements:** the eight-page IE415 project handout is the authoritative specification. Its minimum functions, experiments, deliverables, and rubric are requirements for the submission.
- **Supplementary guidance:** the attached 26-page email research report interprets the handout and suggests design options, experiments, metrics, and extensions. It is useful guidance, but its extra recommendations are not additional instructor requirements.
- **Implementation choice:** ARCore supplies the phone's continuous visual–inertial camera pose. Our Python code detects mapped ArUco landmarks and feeds their pose constraints into a six-degree-of-freedom EKF. This keeps the system understandable and makes the marker correction measurable without pretending to reimplement a complete production VIO stack.

## Architecture

```text
Android phone
  rear camera + ARCore camera pose + camera intrinsics
  accelerometer + gyroscope + native timestamps
  start / stop / live status / ZIP export
           ├── WebSocket stream (live frames, poses, IMU) ──┐
           └── ZIP export / archived session ────────────────┤
                                                            ▼
Laptop Python server and pipeline
  live processing or offline replay → synchronization diagnostics
  → ArUco ID/corner detection → camera-to-marker pose
  → persistent marker-map pose → VIO propagation + EKF updates
  → baseline comparison → metrics, plots, annotated frames, HTML report
           └── corrected-pose acknowledgement → phone mini-map
```

Capture and estimation are separate so a phone session can be processed live and replayed offline after changes to the map, calibration, or estimator. The current build supports both WebSocket streaming and offline processing.

## Coordinate frames and estimation

- `W`: room/world frame. Use x and y on the floor, z upward; units are metres.
- `C`: OpenCV camera frame. +x points to image right, +y down, and +z forward.
- `M_i`: marker frame. +x follows the printed right edge, +y follows the printed top edge, and +z points out from the printed face.
- `A`: ARCore session frame. The session origin may change between runs, so a mapped marker anchors each run into W.

For each image, OpenCV estimates a direct `T_camera_marker` from the tag corners. With a surveyed marker pose `T_world_marker`, it yields a world camera-pose observation:

```text
T_world_camera = T_world_marker · inverse(T_camera_marker)
```

ARCore relative camera motion propagates the current estimate between images. The marker pose is an EKF measurement update. Large inconsistent observations are rejected; after an ARCore tracking gap, a valid mapped marker can initialize the state again. When no mapped tag is visible, the trajectory continues from ARCore motion.

The estimator state here is the camera pose and a 6×6 pose covariance. ARCore internally estimates visual–inertial motion using its own richer state, including inertial quantities. We log raw accelerometer and gyroscope data for timing, rates, and sensor-quality analysis, but do not claim that this project independently estimates IMU biases or camera–IMU extrinsics.

## Requirement traceability

| IE415 minimum function | Project implementation | Verified project evidence |
|---|---|---|
| Moving camera sequence | Android app records ARCore CPU camera images | `frames.csv` and `640×480` JPEGs are committed for the three desk runs (`R1–R3`); five-run records show about 7.7–7.9 frames/s. Raw JPEGs for the room runs (`D1`, `T1`) are retained outside Git. |
| IMU measurements | Android accelerometer and gyroscope events | `imu.csv` (~94 Hz hardware accel + gyro across all 5 sessions; 65,874 total samples) |
| Timestamping and synchronization | Nanosecond timestamps stored for both streams; laptop estimates gyro/camera rotation offset with observability guard | `time_sync.json` verified across all 5 real runs ($r = 0.826\text{–}0.980$, $\Delta t \in [-16, +8]\text{ ms}$) |
| Camera calibration | Laptop chessboard calibration tool (`calibrate`); ARCore CPU-image intrinsics fallback | Per-frame `fx, fy, cx, cy` are logged. The five reported sessions used ARCore intrinsics with zero distortion; no measured checkerboard calibration result is included. |
| Marker detection and unique IDs | OpenCV `DICT_4X4_50` ArUco detection | Annotated frames (`report/annotated/`) and detected IDs (`10–17`) in `marker_observations.csv` |
| Marker pose relative to camera | Per-tag `T_camera_marker` from `IPPE_SQUARE` / multi-marker RANSAC + cheirality | `relative_marker_poses_json` in `marker_observations.csv` |
| Continuous trajectory | ARCore camera motion, including marker-free intervals | `trajectory_baseline.csv` and `trajectory_corrected.csv` across all 5 real runs |
| Construct or load a marker map | Persistent JSON map loader & gravity-aligned discovery map builder | The 8-marker room map [room_map_8markers.json](../dataset/room_map_8markers.json) (`IDs 10–17`, declared edge `0.207 m`) is discovery-derived, not an independent physical survey; per-run `discovered_marker_map.json` files are also recorded. |
| Trajectory relative to map | Mapped marker poses anchor the ARCore session into room frame $W$ | Top-down XY/3D PNG plots, HTML reports, and live HTML5 Canvas dashboard |
| Repeated marker constraint | 6-DoF error-state EKF update; $\chi^2$ Mahalanobis gating; mapped-marker relocalization | Accepted/rejected updates (`147/543` in `D1`, `18/220` in `T1`) and loop-closure residuals in `summary.json` |
| Baseline comparison | Anchor-aligned ARCore trajectory vs. marker-corrected EKF trajectory | Real-device comparison in `D1`, `T1`, and `R1–R3` (`0.308 m` vs. `0.516 m` loop closure in `D1`; max `1.283 m` separation in `T1`) |
| Quantitative evaluation | Loop-closure residual, baseline-vs-corrected separation, marker observation rate, tracking coverage, time-sync correlation, processing FPS | Reported across all 5 real runs in [TECHNICAL_REPORT.md](TECHNICAL_REPORT.md); external surveyed `ground_truth.csv` ATE is supported whenever floor-tape/motion-capture truth is provided |

## Experimental protocol

Place about 6–10 printed tags across multiple walls and heights. Record each tag's ID, measured black-square edge length, position, orientation, and measurement uncertainty. Keep a small measured route or reference point independent from the map for evaluation.

1. **Simple path:** straight, L-shaped, or rectangular walk with stable lighting.
2. **Marker loss:** include a known segment where no map tag is visible; compare drift during the gap.
3. **Closed loop:** return to the start area and re-observe earlier IDs; inspect the EKF update and endpoint error.
4. **Repeat run:** start a new phone session and reuse the saved marker map; measure alignment and recovery time.
5. **Difficult condition:** choose and document blur, oblique angle, partial occlusion, dim lighting, or sparse visibility.

The repository contains telemetry, maps, metadata, and generated reports for all five runs. Raw camera JPEGs are included for `R1–R3`; the `D1` and `T1` raw image sequences are stored outside Git, while their telemetry CSVs, IMU logs, maps, sampled annotated frames, plots, and HTML reports are included. The run inventory is recorded in [dataset/experiment_log.csv](../dataset/experiment_log.csv).

## Build milestones and submission package

| Milestone | Work | Current status |
|---|---|---|
| M1 | Problem framing, hybrid architecture, frames, software choices | Completed |
| M2 | Android camera/IMU acquisition, timestamped dataset, camera calibration workflow, live WebSocket streaming | Capture, streaming, and calibration tooling are implemented and exercised on `samsung SM-S928B` (Android 17); physical checkerboard calibration was not completed for the reported runs. |
| M3 | ArUco detection (`DICT_4X4_50`) and camera-relative pose (`IPPE_SQUARE` / RANSAC) | Completed and verified |
| M4 | Continuous VIO baseline (ARCore pose stream integrated and explicitly attributed) | Completed and verified (100% tracking across 5 runs) |
| M5 | Persistent map (`room_map_8markers.json`), repeated IDs, map-relative live & offline visualization | Completed and verified |
| M6 | Drift correction (6-DoF EKF), $\chi^2$ gating, relocalization, baseline comparison | Completed and verified across 8-marker room & desk runs |
| M7 | Real room experiments (`Discovery_run`, `Test1`, `R1–R3`), technical report, presentation, and 3 YouTube demo videos | The package and five-run evidence are assembled. Independent room ground truth and measured camera calibration are absent, so physical accuracy has not been validated. |

The repository includes the Android capture app (source + prebuilt APK), Python estimation server and CLI pipeline, automated `pytest` tests, five real-device run records with pre-generated HTML/PNG reports, the 8-marker room map (`IDs 10–17`), technical report, presentation deck, and links to all demonstration videos. Raw JPEG sequences for `D1` and `T1` are not included in the Git repository.

## Scope and limitations

- The Android app is the sensing and live operator client (`CaptureWriter.kt`, `LiveStreamClient.kt`). The laptop runs the FastAPI/EKF estimation server and generates the evaluation reports.
- The EKF corrects the current pose; it does not retroactively optimize every past keyframe as a full factor graph would.
- ARCore's VIO, camera–IMU calibration, and sensor fusion are reused. Project-owned contributions include data capture/export, live WebSocket streaming, map handling, marker pose measurements, robust pose filtering, evaluation, and reporting.
- Maps built from a discovery session (`gravity_aligned_z_up`) anchor sessions consistently into a shared room frame for repeat runs (`Test1`), though external tape/laser measurements (`ground_truth.csv`) are not included in the current dataset for absolute millimeter-level ATE against a CAD floor plan.
