# IE415 Technical Report: Visual–Inertial SLAM with Fiducial Landmark Anchors

**Course:** IE415 — Control of Autonomous Systems  
**Team:** Rudra Bhatt (`202401461`), Marm Bhatt (`202401408`), Bhupendra Kumar (`202621007`)  
**System:** Option A — Android Phone–Laptop Live Hybrid SLAM & Standardized Offline Replay  
**Repository Documents:** [PROPOSAL.md](PROPOSAL.md) · [SYSTEM_DESIGN.md](SYSTEM_DESIGN.md) · [DATA_FORMAT.md](DATA_FORMAT.md) · [IE415_CONTROL_CONNECTION.md](IE415_CONTROL_CONNECTION.md)

---

## Abstract

We present a complete indoor visual–inertial Simultaneous Localization and Mapping (SLAM) system that fuses smartphone visual–inertial odometry (Google ARCore) with fixed `DICT_4X4_50` ArUco fiducial landmark constraints in a 6-DoF error-state Extended Kalman Filter (EKF). Implemented under a **Phone–Laptop Live Hybrid + Offline Replay** architecture, an Android Kotlin client (`edu.ie415.slam`) captures synchronized camera frames (~7.8 Hz at 640×480), ARCore 6-DoF poses, and raw hardware accelerometer and gyroscope streams (~94 Hz), streaming them over WebSocket to a Python FastAPI server (`slam_pipeline`) while preserving an identical disk schema (`frames.csv`, `imu.csv`, `images/`, `manifest.json`) for deterministic offline replay.

Across **five live device experiments** captured on a Samsung Galaxy S24 Ultra (`SM-S928B`, Android 17; totaling **2,706 camera frames** and **65,874 IMU samples**)—comprising a **full 8-marker indoor room campaign** (`Discovery_run` `D1` with `1,410` frames across `IDs 10–17` and mapped repeat run `Test1` `T1` with `572` frames) alongside three desk validation runs (`R1–R3`)—the pipeline achieved 100% ARCore tracking coverage, high-confidence camera–IMU temporal alignment ($r \in [0.826, 0.980]$, $\Delta t \in [-16, +8]\text{ ms}$), robust $\chi^2$ Mahalanobis outlier rejection against cluttered/oblique detections (rejecting extreme anomalies up to $d^2 = 7447.35$), loop-closure drift reduction (closing the `60.62 m` room walk in `D1` to `0.308 m` end-to-start vs. `0.516 m` baseline; `0.0784 m` / `7.15°` mean loop residual in `R3`), and real-time processing throughput (`84.4–235.5 fps`). Complete live demonstration recordings are linked on YouTube for both the 8-marker discovery walk and the mapped phone–laptop test run. Finally, we document observed real-world limitations—including discovery-map frame alignment without external tape-surveyed floor ground truth, spurious `DICT_4X4_50` detections on keyboard clutter, and current-pose EKF filtering versus full factor-graph smoothing.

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
- **Project-owned components:** Android capture app, YUV→JPEG pipeline, IMU logger, WebSocket streamer, `LivePathView` mini-map, `SE(3)` camera-basis and gravity-aligned world transformations, single/multi-marker PnP + cheirality filtering, 6-DoF error-state EKF + gating + relocalization, map builder, gyro/camera time-sync diagnostic, live HTML5 Canvas dashboard, and evaluation report generator.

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

### 5.1 Real-Device Experiments (`D1`, `T1`, and `R1–R3`)
Five live hybrid sessions were recorded across **2026-12-05** and **2026-12-06** using a **Samsung Galaxy S24 Ultra (`samsung SM-S928B`, Android 17)** streaming `640 × 480` JPEG frames (~7.7–7.9 Hz) and hardware IMU (~94 Hz) to the laptop FastAPI server (`DICT_4X4_50`, ARCore per-frame CPU intrinsics, $D = 0$):

1. **Full 8-Marker Indoor Room Campaign (`2026-12-06`, `0.207 m` markers `IDs 10–17`):**
   - **`D1` (`Discovery_run`, `ie415_live_20261206_211241_847`):** Full-room closed-loop discovery walk past all 8 printed `DICT_4X4_50` markers (`IDs 10–17`) placed across walls and cabinets (~8 m × 8 m lab room). Recorded demo video: [Discovery.mp4 (YouTube)](https://youtu.be/V0LR4ghbdsw).
   - **`T1` (`Test1`, `ie415_live_20261206_212751_719`):** Live mapped repeat walk reusing the saved 8-marker room map ([room_map_8markers.json](../dataset/room_map_8markers.json)), streaming corrected poses to both the laptop dashboard and on-device `LivePathView`. Recorded demo videos: [Test1_Laptop.mp4 (YouTube)](https://youtu.be/ru3CRkljmJs) and [Test1.mp4 (YouTube Shorts)](https://youtube.com/shorts/SkQhgvWc6S0).
2. **Desk Validation Campaign (`2026-12-05`, `0.16 m` markers `IDs 10–11`):**
   - **`R1–R3`:** Three controlled hand-carried walks testing anchor alignment, marker-free loop gaps, and clutter outlier gating (`IDs 17, 37`).

| Run ID | Session Directory | Mode & Marker Edge | Duration (s) | Frames (Rate) | IMU Samples (Rate) | Markers Observed | Path Length (Base / Corr) |
|---|---|---|---:|---:|---:|---|---:|
| **D1** | `ie415_live_20261206_211241_847` | Discovery (`0.207 m`) | 183.522 | 1,410 (7.68 Hz) | 34,633 (94.29 Hz) | `10–17` (695 frames) | 51.469 m / 60.622 m |
| **T1** | `ie415_live_20261206_212751_719` | Mapped `--map` (`0.207 m`) | 72.969 | 572 (7.83 Hz) | 13,766 (94.12 Hz) | `10–17` (238 frames) | 23.725 m / 23.578 m |
| **R1** | `ie415_live_20261205_134542_451` | Discovery (`0.160 m`) | 32.053 | 249 (7.74 Hz) | 6,044 (93.96 Hz) | `10` (94 frames) | 2.414 m / 2.866 m |
| **R2** | `ie415_live_20261205_152308_673` | Discovery (`0.160 m`) | 23.457 | 186 (7.89 Hz) | 4,445 (94.13 Hz) | `11` (45 frames) | 2.353 m / 2.408 m |
| **R3** | `ie415_live_20261205_153243_347` | Discovery (`0.160 m`) | 37.084 | 289 (7.77 Hz) | 6,986 (93.93 Hz) | `11` (66 frames) | 3.280 m / 3.589 m |

### 5.2 8-Marker Room Map Coordinates (`room_map_8markers.json`)
The eight `DICT_4X4_50` tags (`0.207 m` square edge) used in the room experiments span approximately $11.8\text{ m} \times 8.0\text{ m}$ in `gravity_aligned_z_up` coordinates ([dataset/marker_survey.csv](../dataset/marker_survey.csv)):

| Marker ID | Center $x$ (m) | Center $y$ (m) | Center $z$ (m) | `Test1` Frames Observed |
|---:|---:|---:|---:|---:|
| **10** | −0.3835 | 0.7202 | 0.1007 | 22 |
| **11** | −5.0513 | 0.7181 | 0.0942 | 29 |
| **12** | −7.8084 | −0.9471 | 0.0052 | 38 |
| **13** | −7.8138 | −4.4736 | 0.0183 | 35 |
| **14** | −5.9287 | −7.3129 | 0.2632 | 31 |
| **15** | −2.0890 | −6.6712 | 0.1280 | 26 |
| **16** | 0.8071 | −6.5496 | 0.1211 | 23 |
| **17** | 3.9842 | −6.5030 | 0.1081 | 34 |

All telemetry CSVs, IMU logs, marker maps, and generated reports (including sampled annotated frames, plots, and `index.html`) are preserved in [dataset/](../dataset/); raw `640×480` image sequences are retained for `R1–R3` while omitted from `D1`/`T1` in Git to keep repository size lightweight alongside the YouTube demo videos.

---

## 6. Quantitative Results and Discussion

### 6.1 8-Marker Room Campaign (`D1` Discovery & `T1` Mapped Repeat Run)

| Metric | D1 (`Discovery_run`, `211241_847`) | T1 (`Test1`, `212751_719`) |
|---|---:|---:|
| ARCore `TRACKING` rate | 100.0% (1,410/1,410) | 100.0% (572/572) |
| Mapped-marker observation rate | 49.29% (695/1,410) | 41.61% (238/572) |
| First anchor frame | Frame 9 | Frame 13 |
| EKF updates accepted / rejected | 147 / 543 | 18 / 220 |
| Mean / max accepted step ($\Delta p$) | 0.0850 m / 2.4464 m | 0.0165 m / 0.0539 m |
| Mean / max accepted rotation ($\Delta\theta$) | 1.93° / 44.09° | 0.98° / 4.54° |
| Mean accepted Mahalanobis $d^2$ (max) | 5.39 (16.67) | 3.69 (10.92) |
| Rejected $d^2$ range (outliers) | $16.86\text{–}7197.00$ (mean 1208.96) | $25.37\text{–}1094.07$ (mean 116.99) |
| Reprojection RMS (min / mean / max) | 0.04 / 1.71 / 96.22 px | 0.13 / 1.22 / 3.18 px |
| Loop-closure re-observation events | 22 | 1 |
| Mean pre-update loop residual | 3.422 m / 52.897° | 0.5653 m / 39.049° |
| Start-to-end loop closure (Base / Corr) | 0.516 m / **0.308 m** | — (open route) |
| Baseline vs. corrected max / mean sep. | 2.517 m / 0.695 m | 1.283 m / 0.898 m |
| Time-sync offset $\Delta t$ (corr. $r$) | $+8\text{ ms}$ ($r=0.949$) | $-6\text{ ms}$ ($r=0.973$) |
| Replay runtime / throughput | 13.408 s (105.16 fps) | 6.778 s (84.39 fps) |

**Analysis of 8-Marker Room Runs (`D1` & `T1`):**
- **Full-room loop closure (`D1`):** Walking a 60.62 m closed trajectory around all 8 wall/cabinet tags ([trajectory_xy.png](../dataset/ie415_live_20261206_211241_847/report/trajectory_xy.png), [trajectory_3d.png](../dataset/ie415_live_20261206_211241_847/report/trajectory_3d.png)), ARCore VIO drifted between passes while marker re-observations triggered 22 loop-closure updates, reducing final start-to-end closure error from `0.516 m` (baseline) to `0.308 m` (EKF corrected, **−40.3%**).
- **Cross-run map reuse (`T1`):** Reusing `room_map_8markers.json` ([trajectory_xy.png](../dataset/ie415_live_20261206_212751_719/report/trajectory_xy.png), [trajectory_3d.png](../dataset/ie415_live_20261206_212751_719/report/trajectory_3d.png)) anchored the new ARCore session at frame 13, achieved tight sub-2 px PnP reprojection accuracy (`1.22 px` mean, `3.18 px` max), accepted 18 high-consistency updates (mean `0.0165 m` / `0.98°`), and maintained `0.898 m` mean / `1.283 m` max drift correction relative to the unanchored VIO baseline while streaming live to both the phone and laptop UI.

### 6.2 Desk Validation Runs (`R1–R3`)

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
- **Consistent cross-stream synchronization:** Across all five real recordings (`D1`, `T1`, `R1–R3`), gyroscope and ARCore rotational speeds align within $-16\text{ ms}$ to $+8\text{ ms}$ with high correlation ($r \in [0.826, 0.980]$), confirming monotonic timestamp integrity.
- **Drift correction during marker-free loops:** In `R3` ([trajectory_xy.png](../dataset/ie415_live_20261205_153243_347/report/trajectory_xy.png), [trajectory_3d.png](../dataset/ie415_live_20261205_153243_347/report/trajectory_3d.png)), the phone walked a $3.59\text{ m}$ loop out of sight of marker `11` and returned; upon re-observing marker `11`, the EKF corrected a mean pre-update loop residual of $0.0784\text{ m}$ and $7.153^\circ$, keeping the corrected path visibly anchored to the tag while the VIO baseline drifted by up to $0.177\text{ m}$.
- **Outlier protection in cluttered scenes:** Background keyboard keycaps and monitor glare triggered rare false `DICT_4X4_50` detections (ID `17` in `R1`/`R2`, ID `37` in `R2`/`R3`), and distant oblique angles in `D1`/`T1` produced occasional high-innovation PnP poses. Because their implied camera poses disagreed with ARCore propagation beyond the $\chi^2_6$ gate ($d^2 \le 16.81$), the filter immediately rejected them—most dramatically in `R2` ($d^2 = 7447.35$) and `D1` ($d^2$ up to $7197.00$)—before corrupting the state.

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

1. **Discovery-Map Frame vs. External Surveyed Floor Ground Truth:** The recorded real-device datasets (`D1`, `T1`, and `R1–R3`) evaluate localization via discovery-derived `gravity_aligned_z_up` marker maps (`room_map_8markers.json`), loop-closure residuals, start-to-end closure error, and baseline-vs.-corrected separation rather than an external laser/tape-measured `ground_truth.csv` floor trajectory. While `slam_pipeline` directly supports `ground_truth.csv` ATE RMSE computation, external physical floor-route survey coordinates were not captured alongside these sessions.
2. **Spurious `DICT_4X4_50` False Detections:** Small $4 \times 4$ dictionaries have minimal inter-codeword Hamming distance, causing high-contrast grid patterns (such as backlit mechanical keyboards in `R1–R3` or background clutter in `D1`) to occasionally decode as valid IDs (`17`, `37`). While the EKF Mahalanobis gate prevented trajectory corruption during live and offline runs, discovery mode (`LiveSlamEngine`) added the first sighting to `discovered_marker_map.json`. Requiring $\ge 3\text{–}5$ consistent detections before committing a discovered marker—or switching to `DICT_6X6_250`—eliminates spurious map entries.
3. **Current-Pose EKF vs. Full Factor-Graph Smoothing:** `PoseCorrectionFilter` corrects only the current camera pose $T_k$. Historical poses prior to a loop closure are not retroactively smoothed, unlike a pose-graph optimizer (e.g., GTSAM) over $\{X_k, L_i\}$.
4. **Reused ARCore VIO & Calibration Fallback:** Camera–IMU extrinsics remain internal to ARCore, and `D1`, `T1`, and `R1–R3` relied on ARCore's per-frame CPU intrinsics with zero distortion ($D = 0$). Using a measured OpenCV chessboard calibration (`slam_pipeline calibrate`) improves corner accuracy at wide viewing angles.
5. **Time-Sync Rotational Observability:** Cross-correlation requires rotational excitation ($\sigma(\omega) \ge 0.025\text{ rad/s}$); straight-line translations correctly report `insufficient_rotation`.

---

## 8. Conclusions and Future Work

We designed, implemented, and verified a complete **Phone–Laptop Hybrid Visual–Inertial SLAM** system integrating Android ARCore + raw IMU capture, real-time WebSocket streaming, `IPPE_SQUARE`/RANSAC ArUco pose estimation, a 6-DoF error-state EKF with $\chi^2$ Mahalanobis gating and relocalization, and reproducible offline evaluation. Across five live experiments on a Samsung `SM-S928B`—culminating in an 8-marker (`IDs 10–17`) indoor room discovery walk (`D1`, 1,410 frames, `0.308 m` corrected closure vs. `0.516 m` baseline) and mapped repeat run (`T1`, 572 frames, `1.22 px` mean PnP RMS)—the system demonstrates ~7.8 Hz camera / ~94 Hz IMU streaming, $-16\text{ to }+8\text{ ms}$ time sync ($r \in [0.826, 0.980]$), effective $\chi^2$ outlier gating, and real-time processing throughput (`84–235 fps`), backed by 15 automated tests and three YouTube demonstration videos.

**Prioritized Future Extensions:**
1. Add an external tape/laser-surveyed `ground_truth.csv` floor trajectory and measured chessboard calibration (`slam_pipeline calibrate`) for absolute millimeter-level room ATE benchmarking.
2. Require multi-frame consensus before persisting newly discovered landmarks in `LiveSlamEngine` and `build_map_from_first_run`, or use `DICT_6X6_250` tags.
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
- **Demonstration Videos:** [Discovery.mp4](https://youtu.be/V0LR4ghbdsw) · [Test1_Laptop.mp4](https://youtu.be/ru3CRkljmJs) · [Test1.mp4](https://youtube.com/shorts/SkQhgvWc6S0)
- **8-Marker Room Reports (`D1` & `T1`):** Pre-generated HTML reports, trajectory plots, CSVs, and sampled annotated frames are at [Discovery_run report](../dataset/ie415_live_20261206_211241_847/report/index.html) and [Test1 report](../dataset/ie415_live_20261206_212751_719/report/index.html) (using [room_map_8markers.json](../dataset/room_map_8markers.json)).
- **Reproduce Full Raw-Image Desk Run Reports (`R1–R3`):**
  ```bash
  python -m slam_pipeline inspect --session ../dataset/ie415_live_20261205_153243_347
  python -m slam_pipeline process --session ../dataset/ie415_live_20261205_153243_347 --map ../dataset/ie415_live_20261205_153243_347/discovered_marker_map.json --out ../work/repro_r3
  ```
- **Start Live Hybrid Server:** `python -m slam_pipeline serve --port 8000` (optional `--map ../dataset/room_map_8markers.json --calibration camera_calibration.json`).
