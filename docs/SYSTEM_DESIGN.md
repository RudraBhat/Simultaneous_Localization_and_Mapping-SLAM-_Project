# System Design Document: Visual–Inertial SLAM with Fiducial Landmark Anchors

**Course:** IE415 — Control of Autonomous Systems  
**Architecture:** Option A — Phone–Laptop Live Hybrid + Standardized Offline Replay  
**Related Documents:** [PROPOSAL.md](PROPOSAL.md), [TECHNICAL_REPORT.md](TECHNICAL_REPORT.md), [DATA_FORMAT.md](DATA_FORMAT.md), [IE415_CONTROL_CONNECTION.md](IE415_CONTROL_CONNECTION.md)

---

## 1. System Architecture

The system decouples **on-device sensing and operator interaction** (Android phone) from **fiducial perception, 6-DoF state estimation, mapping, and visualization** (laptop Python pipeline). Both live WebSocket streaming and offline ZIP export produce the exact same directory layout (`manifest.json`, `frames.csv`, `imu.csv`, `images/`), ensuring identical estimator behavior during live operation and reproducible post-hoc analysis.

```text
┌────────────────────────────────────────────────────────────────────────────┐
│                  ANDROID SENSING CLIENT (edu.ie415.slam)                   │
│                                                                            │
│  CameraRenderer.kt (GLSurfaceView + ARCore Session.update())               │
│    ├─► CPU YUV_420_888 ─► JPEG (~7.8–10 Hz, 640×480) + Intrinsics          │
│    └─► ARCore Pose (tx,ty,tz, qx,qy,qz,qw) + TrackingState + Timestamp(ns) │
│  SensorManager (TYPE_ACCELEROMETER & TYPE_GYROSCOPE, ~94 Hz, Timestamp ns) │
│                                                                            │
│  ┌──────────────────────────────┐     ┌──────────────────────────────────┐ │
│  │ CaptureWriter.kt             │     │ LiveStreamClient.kt (OkHttp WS)  │ │
│  │ • Local CSV + JPEG capture   │     │ • Batches IMU every 50 ms        │ │
│  │ • Self-contained ZIP export  │     │ • Streams frames to /ws/ingest   │ │
│  └──────────────────────────────┘     │ • Updates LivePathView mini-map  │ │
│                                       │ • Optional embedded WebView UI   │ │
│                                       └────────────────┬─────────────────┘ │
└────────────────────────────────────────────────────────┼───────────────────┘
                                                         │ WebSocket (USB adb reverse
                                                         │ or Wi-Fi LAN) / ZIP Transfer
                                                         ▼
┌────────────────────────────────────────────────────────────────────────────┐
│              LAPTOP SLAM SERVER & OFFLINE PIPELINE (slam_pipeline)         │
│                                                                            │
│  live_server.py (FastAPI + Uvicorn)     cli.py / pipeline.py (Offline)     │
│    ├─► /ws/ingest (session_start, frame, imu, session_stop)                │
│    ├─► /ws/dashboard + / (HTML5 Canvas 2D map, annotated video, telemetry) │
│    └─► /api/session/finalize ──────┐                                       │
│                                    ▼                                       │
│  ┌──────────────────────────────────────────────────────────────────────┐  │
│  │ Shared Estimation Core                                               │  │
│  │ 1. geometry.py: ARCore→OpenCV camera flip & z-up gravity alignment   │  │
│  │ 2. markers.py: DICT_4X4_50 detection, IPPE_SQUARE / RANSAC PnP       │  │
│  │ 3. tracker.py + fusion.py: OnlineSlamTracker + PoseCorrectionFilter  │  │
│  │    (ARCore ΔT predict, adaptive R_k, χ² Mahalanobis gate, reloc)     │  │
│  │ 4. map_builder.py: Gravity-aligned persistent MarkerMap builder      │  │
│  │ 5. time_sync.py + calibration.py + diagnostics.py: Sync & QC         │  │
│  └──────────────────────────────────────────────────────────────────────┘  │
│                                    │                                       │
│                                    ▼                                       │
│  Outputs: trajectory_baseline.csv, trajectory_corrected.csv,               │
│           marker_observations.csv, summary.json, time_sync.json,           │
│           trajectory_xy.png, trajectory_3d.png, annotated/*.jpg, index.html│
└────────────────────────────────────────────────────────────────────────────┘
```

### 1.1 Component Attribution (Reused vs. Project-Owned)

| Component | Source / Library | Role & Ownership |
|---|---|---|
| **Visual–Inertial Odometry & Camera–IMU Extrinsics** | Google ARCore (`com.google.ar:core:1.57.0`) | **Reused:** Internal camera–IMU calibration and continuous 6-DoF VIO pose stream |
| **ArUco Detection & PnP Solvers** | OpenCV (`cv2.aruco`, `solvePnPGeneric`, `solvePnPRansac`, `calibrateCamera`) | **Reused primitives** wrapped in project-owned cheirality validation, multi-marker outlier filtering, and calibration scaling |
| **SO(3) / Quaternion Utilities** | SciPy (`Rotation`, `Slerp`) | **Reused math primitives** for Lie-group exponentials/logarithms and SLERP ground-truth interpolation |
| **Android Capture & Live Streamer** | `android-app/app/src/main/java/edu/ie415/slam/*` | **Project-owned:** ARCore frame capture, YUV→JPEG conversion, IMU logging, ZIP export, WebSocket client, `LivePathView`, WebView toggle |
| **Frame Basis & World Alignment** | `laptop/slam_pipeline/geometry.py`, `map_builder.py` | **Project-owned:** `ARCORE_FROM_OPENCV_CAMERA`, `ZUP_FROM_ARCORE_WORLD`, `gravity_aligned_world_from_arcore`, persistent map builder |
| **6-DoF Error-State EKF & Tracker** | `laptop/slam_pipeline/fusion.py`, `tracker.py` | **Project-owned:** Relative VIO propagation, analytical Jacobian, distance/reprojection-adaptive $R_k$, $\chi^2$ Mahalanobis gating, Joseph-form covariance update, tracking-loss relocalization, loop-closure logging |
| **Live Server, Diagnostics & Report** | `laptop/slam_pipeline/live_server.py`, `time_sync.py`, `diagnostics.py`, `pipeline.py` | **Project-owned:** FastAPI/WebSocket ingestion, HTML5 dashboard, gyro/camera time-sync diagnostic, pre-flight session inspector, offline evaluation report |

---

## 2. Coordinate Frames and Rigid-Body Transformations

Throughout the codebase (`geometry.py`, `markers.py`, `fusion.py`), transforms follow the convention ${}^A T_B \in SE(3)$ mapping coordinates expressed in frame $B$ into frame $A$:

$$
p_A = {}^A R_B \, p_B + {}^A t_B, \qquad {}^A T_B = \begin{bmatrix} {}^A R_B & {}^A t_B \\ 0 & 1 \end{bmatrix}.
$$

Quaternions use scalar-last ordering `[qx, qy, qz, qw]`, matching both ARCore (`Pose.getRotationQuaternion`) and SciPy (`Rotation.from_quat` / `as_quat`).

### 2.1 Frame Definitions

| Frame | Symbol | Axes Convention | Notes |
|---|---|---|---|
| **Room / World Frame** | $W$ | $+x$ right, $+y$ forward on floor, $+z$ upward (metres) | Persistent global frame defined by `marker_map.json` or `gravity_aligned_world_from_arcore` |
| **ARCore Session Frame** | $A$ | $+x$ right, $+y$ gravity-up, $-z$ forward | Gravity-aligned, but horizontal origin and yaw reset per Android session |
| **ARCore Camera Frame** | $C_{\text{AR}}$ | OpenGL style: $+x$ right, $+y$ up, $-z$ forward | Raw camera pose reported by ARCore `Frame.getCamera().getPose()` |
| **OpenCV Camera Frame** | $C$ | $+x$ image-right, $+y$ image-down, $+z$ forward along optical axis | Used by `cv2.solvePnP` and all estimator matrices in `pipeline.py` / `tracker.py` |
| **ArUco Marker Frame** | $M_i$ | $+x$ right edge, $+y$ top edge, $+z$ outward normal from printed face | Origin at marker center; 3D corners at $(\pm \frac{L}{2}, \pm \frac{L}{2}, 0)$ |
| **IMU Sensor Frame** | $I$ | Android hardware device sensor axes | Accelerometer ($\text{m/s}^2$) and gyroscope ($\text{rad/s}$) logged in `imu.csv` |

### 2.2 Frame Conversions and Anchoring Equations

1. **ARCore Camera to OpenCV Camera Basis (`ARCORE_FROM_OPENCV_CAMERA`):**
   A proper $180^\circ$ rotation about the $+x$ axis converts between OpenGL camera axes and OpenCV camera axes without moving the optical center:
   $$
   {}^{C_{\text{AR}}} T_C = \operatorname{diag}(1, -1, -1, 1), \qquad {}^A T_C = {}^A T_{C_{\text{AR}}} \cdot {}^{C_{\text{AR}}} T_C.
   $$

2. **Marker Observation to World Camera Pose (`markers.py`):**
   Given a known marker pose ${}^W T_{M_i}$ and PnP solution ${}^C T_{M_i}$:
   $$
   {}^W T_C = {}^W T_{M_i} \left( {}^C T_{M_i} \right)^{-1}.
   $$

3. **Session-to-World Anchor Alignment (`aligned_baseline` in `fusion.py`):**
   From anchor observations $\{(k, {}^W T_{C_k})\}$ within the first 2 seconds (up to 15 tracked frames), each candidate alignment is ${}^W T_{A,k} = {}^W T_{C_k} ({}^A T_{C_k})^{-1}$. Rotation is averaged on $SO(3)$ via `Rotation.mean()`, and translation is combined via component-wise median of $p_{W,C_k} - \bar{R}_{WA} p_{A,C_k}$ to resist single-frame PnP outliers.

4. **Gravity-Aligned Discovery Frame (`gravity_aligned_world_from_arcore` in `geometry.py`):**
   When operating without a prior map (`--map` omitted), the fixed rotation
   $$
   R_{\text{zup}\leftarrow A} = \begin{bmatrix} 1 & 0 & 0 \\ 0 & 0 & -1 \\ 0 & 1 & 0 \end{bmatrix}
   $$
   maps ARCore's $+y$ gravity-up axis to room $+z$ up, aligns the initial horizontal camera forward direction with $+y$ (falling back to camera right if looking vertically), and sets the initial camera position to $[0, 0, 0]^T$. Discovered markers are initialized as:
   $$
   {}^W T_{M_i} = {}^W T_C \cdot {}^C T_{M_i}.
   $$

---

## 3. Data Flow and Interface Contracts

### 3.1 Live Hybrid Streaming Protocol (`live_server.py` & `LiveStreamClient.kt`)

| Channel | Endpoint / Type | Payload & Behavior |
|---|---|---|
| **Phone Ingest WebSocket** | `ws://<host>:8000/ws/ingest` | Client sends `session_start`, `imu` (batched every `50 ms`), `frame` (`timestamp_ns`, ARCore pose, `tracking_state`, `fx,fy,cx,cy,width,height`, `jpeg_b64`), and `session_stop`. Server replies with `session_ack`, `pose_ack` (corrected `(x, y, z, yaw_deg)`, visible marker IDs, reason), and `stop_ack`. Backpressure caps in-flight frames (`pendingFrames >= 2` drops older frames while never dropping IMU batches). |
| **Browser Dashboard WebSocket** | `ws://<host>:8000/ws/dashboard` | Server pushes initial `snapshot` (including full `path_corrected`, `path_baseline`, and `markers`) and live per-frame `update` messages (`annotated_jpeg_b64`, telemetry, filter decision). |
| **HTTP Control & Inspection API** | `GET /`, `GET /api/status`, `GET /api/latest_frame.jpg`, `POST /api/session/start`, `POST /api/session/stop`, `POST /api/session/finalize`, `POST /api/ingest/imu`, `POST /api/ingest/frame`, `GET /reports/{path}` | Serves the HTML5 Canvas dashboard, allows HTTP fallback ingestion, triggers offline `process_session` report generation on demand (`/api/session/finalize`), and serves generated HTML/PNG/CSV report files. |

### 3.2 Standardized Session Schema & Derived Outputs

Both `CaptureWriter.kt` (ZIP export) and `LiveSlamEngine` (`work/live_sessions/...`) write the identical directory layout documented in [DATA_FORMAT.md](DATA_FORMAT.md):
- **Inputs:** `manifest.json`, `frames.csv`, `imu.csv`, `images/frame_XXXXXX.jpg`, optional `ground_truth.csv`, optional `discovered_marker_map.json`.
- **Outputs (`process_session`):** `trajectory_baseline.csv`, `trajectory_corrected.csv`, `marker_observations.csv` (including per-marker `T_camera_marker` JSON, reprojection RMS, inliers, Mahalanobis $d^2$, correction magnitudes, and status reason), `summary.json`, `time_sync.json`, `trajectory_xy.png`, `trajectory_3d.png`, `annotated/frame_*.jpg`, and `index.html`.

---

## 4. Calibration and Time-Synchronization Procedures

### 4.1 Camera Intrinsic Calibration (`calibration.py`)
1. **Target Generation:** `slam_pipeline make-board` generates a $10 \times 7$ printable chessboard (`9 × 6` inner corners, default `24 mm` square width).
2. **Calibration Estimation:** `calibrate_chessboard` reads at least 8 varied, sharp views of identical resolution, locates corners with `cv2.findChessboardCorners` (`ADAPTIVE_THRESH | NORMALIZE_IMAGE`), refines corners to sub-pixel precision (`cv2.cornerSubPix`, $11 \times 11$ window), and runs `cv2.calibrateCamera` to output `camera_matrix` $K$, 5-parameter `distortion` $D$, and `reprojection_rms_px` in JSON.
3. **Resolution Scaling & Fallback:** When a calibration JSON is provided, `read_frames` and `_camera_matrix_for_frame` automatically scale row 0 and row 1 of $K$ by `width / calib_width` and `height / calib_height` if the capture stream resolution differs. When no calibration JSON is passed, per-frame ARCore CPU-image intrinsics (`fx, fy, cx, cy`) are used with $D = 0$.
4. **Camera–IMU Extrinsics:** Handled internally by ARCore's device profile; the pipeline does not claim to recalibrate camera–IMU extrinsics externally.

### 4.2 Camera–IMU Temporal Offset Diagnostic (`time_sync.py`)
Camera frames use `Frame.timestamp` (ns) and IMU events use `SensorEvent.timestamp` (ns). Although both originate from Android monotonic clocks, internal VIO buffering or sensor driver latency can introduce a small relative offset $\Delta t$. `estimate_time_offset`:
1. Computes instantaneous camera angular speed from consecutive `TRACKING` poses:
   $$
   \omega_{\text{cam}}(t_{k+1/2}) = \frac{\left\| \operatorname{Log}\!\left(R_k^T R_{k+1}\right) \right\|_2}{t_{k+1} - t_k}.
   $$
2. Computes gyroscope norm $\|\omega_{\text{gyro}}(t)\|_2$ from `imu.csv`.
3. Enforces an **observability guard**: if $\sigma(\omega_{\text{gyro}}) < 0.025\text{ rad/s}$ or $\sigma(\omega_{\text{cam}}) < 0.025\text{ rad/s}$, returns `insufficient_rotation` instead of guessing on straight walks.
4. Evaluates normalized Pearson cross-correlation between $\omega_{\text{cam}}(t)$ and linearly interpolated $\|\omega_{\text{gyro}}(t + \Delta t)\|$ over $\Delta t \in [-0.5, +0.5]\text{ s}$ at $2\text{ ms}$ resolution, reporting `imu_timestamp_offset_s` and correlation $r$.

---

## 5. Visual Perception and State-Estimation Methodology

### 5.1 ArUco Detection and PnP Pose Recovery (`markers.py`)
- **Single-Marker Case (`len(used_ids) == 1`):** Uses `cv2.solvePnPGeneric(..., flags=cv2.SOLVEPNP_IPPE_SQUARE)` to explicitly evaluate both planar-pose hypotheses, selecting the solution whose 4 transformed marker corners satisfy strict cheirality ($z_{\text{cam}} > 0.05\text{ m}$) and finite transform entries.
- **Multi-Marker Case (`len(used_ids) >= 2`):** Stacks all mapped marker world corners (`marker_object_corners`), runs `cv2.solvePnPRansac` (150 iterations, $4.0\text{ px}$ reprojection threshold, $99.5\%$ confidence, fallback to `SOLVEPNP_EPNP`), refines on inliers with `SOLVEPNP_ITERATIVE`, and enforces cheirality ($z_{\text{cam}} > 0.05\text{ m}$).

### 5.2 6-DoF Error-State EKF (`PoseCorrectionFilter` & `OnlineSlamTracker`)
The filter estimates the world camera pose $T_k = {}^W T_{C_k} \in SE(3)$ and its $6 \times 6$ error covariance $P_k = \mathbb{E}[\delta x_k \delta x_k^T]$ over local tangent perturbations $\delta x = [\delta p^T, \delta \theta^T]^T \in \mathbb{R}^6$, applied on the manifold via:
$$
T \boxplus \delta x = \begin{bmatrix} R \exp([\delta \theta]_\times) & p + \delta p \\ 0 & 1 \end{bmatrix}.
$$

1. **Prediction Step (Relative ARCore Propagation):**
   Given consecutive tracked ARCore poses ${}^A T_{C_{k-1}}$ and ${}^A T_{C_k}$, the relative increment is $\Delta T = ({}^A T_{C_{k-1}})^{-1} {}^A T_{C_k} = (\Delta R, \Delta t)$:
   $$
   \hat{T}_k = T_{k-1} \Delta T, \qquad F_k = \begin{bmatrix} I_3 & -R_{k-1} [\Delta t]_\times \\ 0_{3\times 3} & \Delta R^T \end{bmatrix}, \qquad \hat{P}_k = F_k P_{k-1} F_k^T + Q_k.
   $$
   Process noise scales with step distance $d = \|\Delta t\|_2$, rotation angle $\phi = \|\operatorname{Log}(\Delta R)\|_2$, and interval $\Delta t_s$:
   $$
   \sigma_{\text{pos}} = 0.008 + 0.025\,d + 0.004\,\Delta t_s\;\text{m}, \qquad \sigma_{\text{rot}} = 0.15^\circ + 0.7\,\phi_{\text{deg}}.
   $$
   **VIO Jump Guard:** If $d \ge 1.5\text{ m}$ or $\phi \ge 100^\circ$, propagation is skipped and $P_k$ is inflated (`inflate_covariance`) to prevent corrupting the estimate.

2. **Adaptive Measurement Noise & $\chi^2$ Mahalanobis Gate:**
   From mean marker range $d_m$, reprojection error $e_{\text{px}}$, and number of mapped markers $N_{\text{tags}}$:
   $$
   \sigma_{\text{meas,pos}} = \frac{0.015 + 0.004\,d_m^2 + 0.002\,e_{\text{px}}}{\sqrt{N_{\text{tags}}}}\;\text{m}, \qquad
   \sigma_{\text{meas,ang}} = \frac{1.0^\circ + 0.45\,d_m + 0.3\,e_{\text{px}}}{\sqrt{N_{\text{tags}}}}.
   $$
   With residual $r_k = \begin{bmatrix} p_{\text{meas}} - \hat{p}_k \\ \operatorname{Log}(\hat{R}_k^T R_{\text{meas}}) \end{bmatrix}$ and innovation covariance $S_k = \hat{P}_k + R_k$, the Mahalanobis statistic is tested against the $99\%$ $\chi^2_6$ threshold:
   $$
   d^2 = r_k^T S_k^{-1} r_k \le 16.81.
   $$
   Measurements exceeding $16.81$ are rejected before modifying the state and logged with their $d^2$ value.

3. **Kalman Update (Joseph Form):**
   For accepted observations:
   $$
   K_k = \hat{P}_k S_k^{-1}, \qquad T_k = \hat{T}_k \boxplus (K_k r_k), \qquad P_k = (I_6 - K_k)\hat{P}_k(I_6 - K_k)^T + K_k R_k K_k^T,
   $$
   followed by symmetrization $P_k \leftarrow \frac{1}{2}(P_k + P_k^T)$.

4. **Tracking-Loss Recovery and Loop-Closure Monitoring:**
   - **Tracking gap:** While ARCore is not `TRACKING`, the last valid pose is held (`tracking_gap = True`).
   - **Relocalization with marker:** On recovery with a valid mapped marker, `PoseCorrectionFilter` is re-initialized directly from ${}^W T_{C,\text{meas}}$ and `relocalization_time_s` is logged.
   - **Tag-free recovery:** If ARCore resumes without markers, covariance is inflated by $\sigma_p = \min(5.0, 0.25 + 0.25\,\Delta t_{\text{gap}})$ m and $\sigma_\theta = \min(60^\circ, 10^\circ + 8^\circ \Delta t_{\text{gap}})$ so subsequent marker sightings rapidly pull the trajectory back.
   - **Loop closure:** Re-observing any marker ID after $\ge 5$ frames unseen logs its pre-update position and orientation residuals in `marker_loop_closures`.
