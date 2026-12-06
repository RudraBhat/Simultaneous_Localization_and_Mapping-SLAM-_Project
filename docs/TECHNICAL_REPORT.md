# IE415 Technical Report: Visual–Inertial SLAM with Fiducial Landmark Anchors

**Course:** IE415 — Control of Autonomous Systems  
**Team:** Rudra Bhatt (`202401461`), Marm Bhatt (`202401408`), Bhupendra Kumar (`202621007`)  
**System:** Option A — Android Phone–Laptop Live Hybrid SLAM & Standardized Offline Replay  
**Repository Documents:** [PROPOSAL.md](PROPOSAL.md) · [SYSTEM_DESIGN.md](SYSTEM_DESIGN.md) · [DATA_FORMAT.md](DATA_FORMAT.md) · [IE415_CONTROL_CONNECTION.md](IE415_CONTROL_CONNECTION.md)

---

## Abstract

We present a complete indoor visual–inertial Simultaneous Localization and Mapping (SLAM) system that fuses smartphone visual–inertial odometry (Google ARCore) with fixed `DICT_4X4_50` ArUco fiducial landmark constraints in a 6-DoF error-state Extended Kalman Filter (EKF). Implemented under a **Phone–Laptop Live Hybrid + Offline Replay** architecture, an Android Kotlin client (`edu.ie415.slam`) captures synchronized camera frames (~7.8 Hz at 640×480), ARCore 6-DoF poses, and raw hardware accelerometer and gyroscope streams (~94 Hz), streaming them over WebSocket to a Python FastAPI server (`slam_pipeline`) while preserving an identical disk schema (`frames.csv`, `imu.csv`, `images/`, `manifest.json`) for deterministic offline replay.

Across **three live device experiments** captured on a Samsung Galaxy S24 Ultra (`SM-S928B`, Android 17; totaling 724 camera frames and 17,475 IMU samples), the pipeline achieved 100% ARCore tracking coverage, high-confidence camera–IMU temporal alignment (cross-correlation up to $r = 0.980$, $\Delta t \in [-16, -2]\text{ ms}$), robust $\chi^2$ Mahalanobis outlier rejection against background false detections (rejecting extreme anomalies up to $d^2 = 7447.35$), real-time EKF loop-closure corrections (mean pre-update residual $0.0784\text{ m}$ / $7.15^\circ$ in run `R3`), and offline replay throughput of $198\text{–}235\text{ fps}$. In a **deterministic synthetic ground-truth benchmark** with injected VIO drift ($0.14\text{ m}$), ArUco EKF fusion reduced Absolute Trajectory Error (ATE) RMSE by **90.6%** ($0.0594\text{ m} \rightarrow 0.0056\text{ m}$), endpoint error by **91.1%** ($0.1126\text{ m} \rightarrow 0.0100\text{ m}$), and loop-closure error by **98.1%** ($0.1400\text{ m} \rightarrow 0.0026\text{ m}$). Finally, we document observed real-world limitations—including discovery-map origin uncertainty, spurious `DICT_4X4_50` detections on keyboard clutter, and the distinction between current-pose EKF filtering and full factor-graph smoothing.

---

## 1. Problem Statement and Objectives

Indoor localization using monocular cameras and MEMS inertial sensors suffers from two coupled limitations: visual–inertial dead reckoning accumulates unbounded translational and heading drift over long walks, and per-session VIO coordinate frames lack a persistent global origin across separate runs or tracking interruptions.

Fixed ArUco fiducial markers resolve these limitations without replacing continuous VIO:
1. **World-frame anchoring:** Known marker poses ${}^W T_{M_i}$ register arbitrary VIO session frames into a common metric room frame $W$.
2. **Bounded-drift estimation:** Marker PnP observations constrain cumulative VIO drift via covariance-weighted 6-DoF EKF updates.
3. **Loop-closure constraints:** Repeated sightings of uniquely identified tags provide unambiguous re-observation corrections.
4. **Relocalization:** Saved marker maps enable rapid recovery after ARCore tracking dropouts and across separate runs.

When no marker is visible, the platform trajectory continues smoothly from ARCore relative-pose propagation—satisfying the IE415 requirement that markers *support* rather than replace the SLAM estimator.

---

## 2. IE415 Control and Estimation Concepts

### System Boundary
Because a human operator carries the smartphone along an indoor path, physical actuation comes from the person rather than an electromechanical actuator. Consequently, this project does **not** implement a feedback motion controller. Instead, its IE415 autonomous-systems contribution centers on:
- **Rigid-body $SE(3)$ coordinate formulation** across room, ARCore, OpenCV camera, IMU, and marker frames;
- **Multi-rate sensor acquisition & temporal synchronization** (~7.8 Hz camera vs. ~94 Hz IMU) with rotational observability checks;
- **Camera calibration** and per-frame intrinsics management;
- **6-DoF error-state EKF estimation** with analytical Jacobians, adaptive measurement covariance, Joseph-form covariance updates, and $\chi^2$ Mahalanobis outlier gating;
- **Quantitative baseline-versus-corrected evaluation** and automated software verification.

### Reused vs. Project-Owned Attribution
Per Section 13 of the IE415 handout:
- **Reused components:** Google ARCore (`com.google.ar:core:1.57.0`) provides continuous VIO poses and internal camera–IMU extrinsics calibration; OpenCV provides `cv2.aruco`, `solvePnPGeneric`, `solvePnPRansac`, and `calibrateCamera`; SciPy provides $SO(3)$ exponential/logarithmic maps (`Rotation`) and `Slerp`; FastAPI/Uvicorn provide ASGI WebSocket/HTTP transport.
- **Project-owned components:** Android capture app, YUV→JPEG pipeline, IMU logger, WebSocket streamer, `LivePathView` mini-map, `SE(3)` camera-basis and gravity-aligned world transformations, single/multi-marker PnP + cheirality filtering, 6-DoF error-state EKF + gating + relocalization, map builder, gyro/camera time-sync diagnostic, live HTML5 Canvas dashboard, synthetic benchmark, and evaluation report generator.

---

## 3. System Architecture and Implementation

The system implements **Option A: Phone–Laptop Live Hybrid + Offline Replay**:

1. **Android Client ([android-app/](../android-app/)):**
   - `CameraRenderer.kt` drives ARCore `Session.update()` inside a `GLSurfaceView`, renders the live camera feed, and delivers `Frame` objects.
   - `CaptureWriter.kt` extracts `640 × 480` CPU `YUV_420_888` images, encodes JPEGs, records ARCore camera poses (`tx, ty, tz, qx, qy, qz, qw`), `tracking_state`, and CPU-image intrinsics (`fx, fy, cx, cy`) to `frames.csv`, logs hardware `TYPE_ACCELEROMETER` and `TYPE_GYROSCOPE` events to `imu.csv`, and exports self-contained ZIP archives.
   - `LiveStreamClient.kt` streams IMU batches every `50 ms` and base64 JPEG frames (with a 2-frame in-flight backpressure cap) to `ws://<host>:8000/ws/ingest` over USB (`adb reverse tcp:8000 tcp:8000`) or Wi-Fi LAN, receiving `pose_ack` messages to render the live path in `LivePathView.kt`.
2. **Laptop Server & Estimation Engine ([laptop/slam_pipeline/](../laptop/slam_pipeline/)):**
   - `live_server.py` (`LiveSlamEngine`) runs `OnlineSlamTracker` in real time in either **Surveyed/Saved Map Mode** (`--map`) or **Mapless Discovery Mode** (initializing a gravity-aligned $z$-up room frame and exporting `discovered_marker_map.json`).
   - `pipeline.py` (`process_session`) runs deterministic offline evaluation using the exact same `OnlineSlamTracker` and `ArucoDetector`, producing CSV trajectories, observation diagnostics, PNG plots, annotated frames, and `index.html`.

---

## 4. Mathematical Formulation

### 4.1 Coordinate Frames and Rigid-Body Transformations
A transform ${}^A T_B \in SE(3)$ maps points from frame $B$ to frame $A$: $p_A = {}^A R_B\, p_B + {}^A t_B$, using scalar-last quaternions `[qx, qy, qz, qw]`.

- **Room frame $W$:** $+x$ right, $+y$ forward on floor, $+z$ upward (metres).
- **ARCore frame $A$:** $+x$ right, $+y$ gravity-up, $-z$ forward (session-local origin).
- **OpenCV camera frame $C$:** $+x$ right, $+y$ down, $+z$ forward, obtained from ARCore's OpenGL camera frame $C_{\text{AR}}$ via ${}^{C_{\text{AR}}} T_C = \operatorname{diag}(1, -1, -1, 1)$ (`ARCORE_FROM_OPENCV_CAMERA`).
- **Marker frame $M_i$:** $+x$ right edge, $+y$ top edge, $+z$ outward from the printed face, with 3D corners $(\pm L/2, \pm L/2, 0)$.

From a detected marker pose ${}^C T_{M_i}$ and known map pose ${}^W T_{M_i}$, the world camera observation is:
$$
{}^W T_C = {}^W T_{M_i} \left( {}^C T_{M_i} \right)^{-1}.
$$
In mapless discovery mode, `gravity_aligned_world_from_arcore` transforms ARCore's $+y$-up world into canonical $z$-up $W$ via $R_{\text{zup}\leftarrow A}$, aligns the initial horizontal forward axis with $+y$, and initializes unseen markers as ${}^W T_{M_i} = {}^W T_C \, {}^C T_{M_i}$.

### 4.2 Camera-to-Marker Pose Recovery (`markers.py`)
- **Single tag:** `cv2.solvePnPGeneric` with `SOLVEPNP_IPPE_SQUARE` solves both planar square solutions and selects the one satisfying strict cheirality ($z_{\text{cam}} > 0.05\text{ m}$ for all 4 corners).
- **Multiple tags:** Stacks all visible mapped 3D world corners, runs `cv2.solvePnPRansac` (150 iterations, $4.0\text{ px}$ reprojection threshold, $99.5\%$ confidence), refines inliers via `SOLVEPNP_ITERATIVE`, and enforces $z_{\text{cam}} > 0.05\text{ m}$.

### 4.3 6-DoF Error-State Extended Kalman Filter (`fusion.py`, `tracker.py`)
The EKF tracks $T_k = {}^W T_{C_k} \in SE(3)$ and error covariance $P_k \in \mathbb{R}^{6 \times 6}$ over tangent perturbations $\delta x = [\delta p^T, \delta \theta^T]^T$.

**Prediction:** From consecutive tracked ARCore poses, $\Delta T = ({}^A T_{C_{k-1}})^{-1} {}^A T_{C_k} = (\Delta R, \Delta t)$:
$$
\hat{T}_k = T_{k-1} \Delta T, \qquad
F_k = \begin{bmatrix} I_3 & -R_{k-1}[\Delta t]_\times \\ 0_{3\times 3} & \Delta R^T \end{bmatrix}, \qquad
\hat{P}_k = F_k P_{k-1} F_k^T + Q_k,
$$
where $Q_k = \operatorname{diag}(\sigma_p^2 I_3, \sigma_\theta^2 I_3)$ with $\sigma_p = 0.008 + 0.025\|\Delta t\| + 0.004\,\Delta t_s\text{ m}$ and $\sigma_\theta = 0.15^\circ + 0.7\,\phi_{\text{deg}}$. Anomalous VIO jumps ($\|\Delta t\| \ge 1.5\text{ m}$ or $\phi \ge 100^\circ$) are skipped with covariance inflation.

**Adaptive Measurement Covariance & $\chi^2$ Gate:** Given marker distance $d_m$, reprojection error $e_{\text{px}}$, and tag count $N_{\text{tags}}$:
$$
\sigma_{\text{meas},p} = \frac{0.015 + 0.004\,d_m^2 + 0.002\,e_{\text{px}}}{\sqrt{N_{\text{tags}}}}, \qquad
\sigma_{\text{meas},\theta} = \frac{1.0^\circ + 0.45\,d_m + 0.3\,e_{\text{px}}}{\sqrt{N_{\text{tags}}}}.
$$
With 6-DoF residual $r_k = [p_{\text{meas}} - \hat{p}_k,\; \operatorname{Log}(\hat{R}_k^T R_{\text{meas}})]^T$ and $S_k = \hat{P}_k + R_k$, updates must satisfy the 99% $\chi^2_6$ Mahalanobis gate:
$$
d^2 = r_k^T S_k^{-1} r_k \le 16.81.
$$
Accepted updates compute $K_k = \hat{P}_k S_k^{-1}$, update $T_k = \hat{T}_k \boxplus (K_k r_k)$, and update covariance in symmetric Joseph form:
$$
P_k = (I_6 - K_k)\hat{P}_k(I_6 - K_k)^T + K_k R_k K_k^T.
$$
During ARCore tracking gaps, the filter holds the last pose; upon recovery with a mapped marker it relocalizes directly from ${}^W T_{C,\text{meas}}$, or without markers inflates $P_k$ proportionally to gap duration.

### 4.4 Camera–IMU Temporal Synchronization (`time_sync.py`)
`estimate_time_offset` compares consecutive camera rotation rates $\omega_{\text{cam}} = \|\operatorname{Log}(R_k^T R_{k+1})\|/\Delta t$ against gyroscope norms $\|\omega_{\text{gyro}}(t + \Delta t)\|$ across $\Delta t \in [-0.5, +0.5]\text{ s}$ ($2\text{ ms}$ grid), gated by an observability check $\sigma(\omega) \ge 0.025\text{ rad/s}$.

---

## 5. Experimental Setup and Datasets

### 5.1 Real-Device Experiments (`R1–R3`)
Three live hybrid sessions were recorded on **2026-12-05** using a **Samsung Galaxy S24 Ultra (`samsung SM-S928B`, Android 17)** streaming `640 × 480` JPEG frames (~7.8 Hz) and hardware IMU (~94 Hz) to the laptop FastAPI server in mapless discovery mode (`DICT_4X4_50`, marker edge `0.16 m`, ARCore per-frame CPU intrinsics $f_x \approx 415.7\text{–}420.7\text{ px}$, $f_y \approx 415.8\text{–}422.0\text{ px}$, $D = 0$):

| Run ID | Session Directory | Duration (s) | Frames (Rate) | IMU Samples (Rate) | Primary Marker | Path Length (Base / Corr) |
|---|---|---:|---:|---:|---|---:|
| **R1** | `ie415_live_20261205_134542_451` | 32.053 | 249 (7.74 Hz) | 6,044 (93.96 Hz) | ID `10` (94 frames) | 2.414 m / 2.866 m |
| **R2** | `ie415_live_20261205_152308_673` | 23.457 | 186 (7.89 Hz) | 4,445 (94.13 Hz) | ID `11` (45 frames) | 2.353 m / 2.408 m |
| **R3** | `ie415_live_20261205_153243_347` | 37.084 | 289 (7.77 Hz) | 6,986 (93.93 Hz) | ID `11` (66 frames) | 3.280 m / 3.589 m |

All raw frames, IMU logs, `discovered_marker_map.json`, and generated reports are preserved in [dataset/](../dataset/).

### 5.2 Deterministic Synthetic Ground-Truth Benchmark (`S1`)
To verify metric ATE, orientation, endpoint drift, and loop-closure reduction against exact ground truth, `slam_pipeline demo` ([dataset/synthetic_demo/](../dataset/synthetic_demo/)) simulates a 41-frame lateral sweep ($-0.38\text{ m} \rightarrow +0.38\text{ m} \rightarrow -0.38\text{ m}$) facing four wall-mounted `DICT_4X4_50` tags (`IDs 10–13`, `0.20 m` edge) at $1.7\text{ m}$ range with $0.14\text{ m}$ injected linear VIO drift.

---

## 6. Quantitative Results and Discussion

### 6.1 Real-Device Telemetry, Time Sync, and EKF Behavior (`R1–R3`)

| Metric | R1 (`134542_451`) | R2 (`152308_673`) | R3 (`153243_347`) |
|---|---:|---:|---:|
| ARCore `TRACKING` rate | 100.0% (249/249) | 100.0% (186/186) | 100.0% (289/289) |
| Mapped-marker observation rate | 38.55% (96/249) | 25.81% (48/186) | 23.18% (67/289) |
| First anchor frame | Frame 0 | Frame 29 | Frame 29 |
| EKF updates accepted / rejected | 77 / 18 | 47 / 1 | 62 / 5 |
| Mean accepted step ($\Delta p$ / $\Delta\theta$) | 0.0121 m / 1.65° | 0.0132 m / 1.13° | 0.0165 m / 1.35° |
| Mean accepted Mahalanobis $d^2$ | 4.17 | 3.14 | 3.62 |
| Rejected $d^2$ range (outliers) | $16.84\text{–}2221.36$ | $7447.35$ | $16.96\text{–}31.37$ |
| Reprojection RMS (min / mean / max) | 0.31 / 2.56 / 12.12 px | 0.26 / 2.62 / 10.43 px | 0.11 / 2.89 / 25.68 px |
| Loop-closure re-observation events | 10 | 5 | 7 |
| Mean pre-update loop residual | 0.7716 m / 25.541° | 1.2992 m / 35.520° | 0.0784 m / 7.153° |
| Baseline vs. corrected max / mean sep. | 0.109 m / 0.056 m | 0.116 m / 0.036 m | 0.177 m / 0.085 m |
| Time-sync offset $\Delta t$ (corr. $r$) | $-6\text{ ms}$ ($r=0.980$) | $-2\text{ ms}$ ($r=0.826$) | $-16\text{ ms}$ ($r=0.856$) |
| Offline replay runtime / throughput | 1.260 s (197.69 fps) | 0.812 s (229.16 fps) | 1.227 s (235.45 fps) |

**Analysis of Real-Device Behavior:**
- **Consistent cross-stream synchronization:** Across all three real recordings, gyroscope and ARCore rotational speeds align within $-2\text{ ms}$ to $-16\text{ ms}$ with high correlation ($r \in [0.826, 0.980]$), confirming monotonic timestamp integrity.
- **Drift correction during marker-free loops:** In `R3` ([trajectory_xy.png](../dataset/ie415_live_20261205_153243_347/report/trajectory_xy.png), [trajectory_3d.png](../dataset/ie415_live_20261205_153243_347/report/trajectory_3d.png)), the phone walked a $3.59\text{ m}$ loop out of sight of marker `11` and returned; upon re-observing marker `11`, the EKF corrected a mean pre-update loop residual of $0.0784\text{ m}$ and $7.153^\circ$, keeping the corrected path visibly anchored to the tag while the VIO baseline drifted by up to $0.177\text{ m}$.
- **Outlier protection in cluttered scenes:** Background keyboard keycaps and monitor glare triggered rare false `DICT_4X4_50` detections (ID `17` in `R1`/`R2`, ID `37` in `R2`/`R3`). Because their implied camera poses strongly disagreed with ARCore propagation, the $\chi^2_6$ gate ($d^2 \le 16.81$) immediately rejected them—most dramatically in `R2` where a spurious ID `17` detection yielded $d^2 = 7447.35$ and in `R1`/`R3` where high-reprojection/glare frames ($d^2 \in [16.84, 2221.36]$) were gated before corrupting the state.

### 6.2 Synthetic Ground-Truth Verification (`S1`, Software Benchmark Only)

| Metric | ARCore VIO Baseline | ArUco-Corrected EKF | Relative Change |
|---|---:|---:|---:|
| **ATE RMSE (m)** | 0.0594 | **0.0056** | **−90.6%** |
| **Mean Position Error (m)** | 0.0487 | **0.0054** | **−89.0%** |
| **Endpoint Position Error (m)** | 0.1126 | **0.0100** | **−91.1%** |
| **Drift per Metre (m/m)** | 0.0741 | **0.0067** | **−91.0%** |
| **Loop-Closure Position Error (m)** | 0.1400 | **0.0026** | **−98.1%** |
| **Orientation RMSE (°)** | 0.0318 | 0.0748 | +0.043° (sub-0.1° PnP noise) |
| **Processing Speed** | — | **198.32 fps** (0.207 s) | Real-time capable |

*Note:* The synthetic benchmark isolates and verifies the EKF math, multi-marker PnP fusion, and error-metric code; as required by scientific integrity, it is reported separately from physical phone runs.

### 6.3 Automated Test Suite Verification
All **15 unit and integration tests** in [laptop/tests/](../laptop/tests/) pass:
- `test_fusion.py` (4 tests): analytical EKF Jacobian vs. numerical finite differences, $\chi^2$ Mahalanobis outlier rejection, multi-anchor baseline alignment, orientation/loop/relocalization error metrics.
- `test_markers.py` (3 tests): `IPPE_SQUARE` accuracy, multi-marker RANSAC outlier rejection, behind-camera cheirality rejection.
- `test_geometry_and_map_builder.py` (2 tests): gravity-aligned $z$-up conversion, calibration distortion & map-builder pipeline.
- `test_pipeline.py` (3 tests): end-to-end demo execution, tracking-gap covariance inflation, marker relocalization and rejection labeling.
- `test_time_sync.py` (1 test): recovery of injected camera–IMU temporal offset.
- `test_live_server.py` (2 tests): live WebSocket ingest/broadcast, discovery mode, HTTP ingest, and `/api/session/finalize` report generation.

---

## 7. Failure Analysis and Limitations

1. **Lack of Independent Surveyed Ground Truth in `R1–R3`:** The recorded real-device sessions used single-marker discovery maps (`discovered_marker_map.json`) rather than an externally surveyed 6–10 marker room map with a measured floor route (`ground_truth.csv`). Consequently, `R1–R3` validate live acquisition, synchronization, gating, and loop-closure residuals, while full physical metric ATE across the five handout scenarios (`E1–E5`) remains future field work.
2. **Spurious `DICT_4X4_50` False Detections:** Small $4 \times 4$ dictionaries have minimal inter-codeword Hamming distance, causing high-contrast grid patterns (such as backlit mechanical keyboards in `R1–R3`) to occasionally decode as valid IDs (`17`, `37`). While the EKF Mahalanobis gate prevented trajectory corruption during `R1–R3`, discovery mode (`LiveSlamEngine`) added the first sighting of `17`/`37` to `discovered_marker_map.json`. Requiring $\ge 3\text{–}5$ consistent detections before committing a discovered marker—or switching to `DICT_6X6_250`—would eliminate spurious map entries.
3. **Current-Pose EKF vs. Full Factor-Graph Smoothing:** `PoseCorrectionFilter` corrects only the current camera pose $T_k$. Historical poses prior to a loop closure are not retroactively smoothed, unlike a pose-graph optimizer (e.g., GTSAM) over $\{X_k, L_i\}$.
4. **Reused ARCore VIO & Calibration Fallback:** Camera–IMU extrinsics remain internal to ARCore, and `R1–R3` relied on ARCore's per-frame CPU intrinsics with zero distortion ($D = 0$). Using a measured OpenCV chessboard calibration (`slam_pipeline calibrate`) improves corner accuracy at wide viewing angles.
5. **Time-Sync Rotational Observability:** Cross-correlation requires rotational excitation ($\sigma(\omega) \ge 0.025\text{ rad/s}$); straight-line translations correctly report `insufficient_rotation`.

---

## 8. Conclusions and Future Work

We designed, implemented, and verified a complete **Phone–Laptop Hybrid Visual–Inertial SLAM** system integrating Android ARCore + raw IMU capture, real-time WebSocket streaming, `IPPE_SQUARE`/RANSAC ArUco pose estimation, a 6-DoF error-state EKF with $\chi^2$ Mahalanobis gating and relocalization, and reproducible offline evaluation. Real-device tests on a Samsung `SM-S928B` confirm ~7.8 Hz camera / ~94 Hz IMU streaming, $-2\text{ to }-16\text{ ms}$ time sync ($r \le 0.980$), effective outlier gating against real clutter, and ~200 fps offline processing; controlled synthetic tests confirm $>90\%$ trajectory error reduction over drifting VIO.

**Prioritized Next Steps:**
1. Execute the full 5-scenario physical validation (`E1–E5`) in a room with 6–10 independently surveyed `DICT_6X6_250` markers, measured chessboard calibration, and taped floor-path ground truth.
2. Require multi-frame consensus before persisting newly discovered landmarks in `LiveSlamEngine` and `build_map_from_first_run`.
3. Add a sliding-window factor-graph backend (GTSAM) to jointly optimize past keyframes and marker landmarks on loop closure.

---

## References

1. IE415 Course Project Handout: *Visual–Inertial SLAM with Fiducial Landmark Anchors* ([Project.pdf](../Project.pdf)).
2. Google ARCore SDK for Android (`com.google.ar:core:1.57.0`), Camera & Pose Coordinate Conventions.
3. OpenCV ArUco & Camera Calibration Documentation (`cv2.aruco`, `SOLVEPNP_IPPE_SQUARE`, `solvePnPRansac`, `calibrateCamera`).
4. Solà, J., *Quaternion Kinematics for the Error-State Kalman Filter* (SE(3) manifold perturbations and analytical Jacobians).

---

## Reproducibility Appendix

- **Android APK & Source:** [android-app/](../android-app/) (prebuilt debug APK at [IE415_SLAM_Capture-debug.apk](../android-app/releases/IE415_SLAM_Capture-debug.apk)).
- **Python Environment & Tests:**
  ```bash
  cd laptop
  python -m venv .venv
  # Windows: .venv\Scripts\activate  |  Linux/macOS: source .venv/bin/activate
  pip install -r requirements.txt
  pytest -c pyproject.toml tests -v
  ```
- **Reproduce Synthetic Benchmark (`S1`):** `python -m slam_pipeline demo --out ../work/demo` (committed output in [dataset/synthetic_demo/](../dataset/synthetic_demo/)).
- **Reproduce Real-Device Reports (`R1–R3`):**
  ```bash
  python -m slam_pipeline inspect --session ../dataset/ie415_live_20261205_153243_347
  python -m slam_pipeline process --session ../dataset/ie415_live_20261205_153243_347 --map ../dataset/ie415_live_20261205_153243_347/discovered_marker_map.json --out ../work/repro_r3
  ```
- **Start Live Hybrid Server:** `python -m slam_pipeline serve --port 8000` (optional `--map marker_map.json --calibration camera_calibration.json`).
