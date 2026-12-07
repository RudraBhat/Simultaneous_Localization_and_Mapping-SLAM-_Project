# IE415 Project Proposal: Visual–Inertial SLAM with Fiducial Landmark Anchors

**Course:** IE415 — Control of Autonomous Systems  
**Team Members:**
- **Rudra Bhatt** (`202401461`)
- **Marm Bhatt** (`202401408`)
- **Bhupendra Kumar** (`202621007`)

**Selected Architecture:** Option A — Phone–Laptop Live Hybrid with Standardized Offline Replay (`Architecture C + E`)

---

## 1. Problem Statement and Control-System Interpretation

Autonomous navigation in indoor environments requires estimating the continuous 6-DoF pose $(p_k, R_k) \in SE(3)$ of a moving sensor platform relative to a consistent room coordinate frame. Standalone visual–inertial odometry (VIO), such as Google ARCore on a smartphone, provides smooth short-term motion estimates by fusing monocular camera tracking with high-rate inertial measurements, but exhibits four fundamental limitations:

1. **Arbitrary session-local origin:** Each ARCore run initializes at a new session origin $A$, so trajectories from separate runs do not share a common room frame $W$.
2. **Unbounded long-horizon drift:** Dead-reckoning errors in position and heading accumulate over extended walks or low-texture segments.
3. **Tracking interruptions:** Rapid motion, blur, or occlusion can pause VIO tracking without an external global reference for recovery.
4. **Lack of inspectable constraints:** Using a black-box VIO trajectory alone offers no controllable fiducial correction, outlier gating, or baseline-versus-corrected comparison.

To resolve these issues, fixed **ArUco fiducial markers** (`DICT_4X4_50`) placed in the environment serve four complementary roles:
- **Global Anchors:** Surveyed marker poses ${}^W T_{M_i}$ attach the local VIO session into a persistent, metric room coordinate frame $W$.
- **Drift-Correction Landmarks:** Camera-to-marker PnP pose observations ${}^{C_k} T_{M_i}$ constrain cumulative VIO drift via a 6-DoF error-state Extended Kalman Filter (EKF).
- **Loop-Closure Identifiers:** Unique marker IDs provide unambiguous re-observation constraints when revisiting previously mapped regions.
- **Relocalization References:** Saved marker maps enable recovery after VIO tracking dropouts and cross-session localization in repeat runs.

### Autonomous-Systems System Boundary
Because a human operator carries the smartphone through the room, the human supplies the physical actuation; accordingly, this project does **not** implement a feedback motion controller. The IE415 autonomous-systems contribution lies in **rigid-body coordinate formulation, multi-sensor acquisition and time synchronization, camera intrinsics calibration, fiducial pose estimation, 6-DoF state estimation with covariance propagation and $\chi^2$ outlier gating, persistent landmark mapping, and quantitative evaluation**. Crucially, markers *support* rather than replace SLAM: when no marker is visible, the trajectory continues smoothly from visual–inertial propagation.

---

## 2. Selected System Architecture

We implement **Option A: Phone–Laptop Live Hybrid + Offline Replay**, combining **Architecture C (Phone–Laptop Hybrid)** and **Architecture E (Offline / Post-hoc Processing)** from the IE415 handout:

1. **Mobile Sensing & Operator Client (`android-app/`, Kotlin + ARCore):**
   - Acquires 640×480 CPU camera frames (~7.8–10 Hz), per-frame ARCore camera poses, tracking state, and CPU-image intrinsics.
   - Records raw hardware `TYPE_ACCELEROMETER` ($\text{m/s}^2$) and `TYPE_GYROSCOPE` ($\text{rad/s}$) events (~94 Hz) with native Android nanosecond monotonic timestamps.
   - Supports both **live WebSocket streaming** (`/ws/ingest` over USB `adb reverse` or Wi-Fi LAN) with a real-time corrected mini-map (`LivePathView`) and **self-contained ZIP export** for offline replay.
2. **Laptop Estimation, Dashboard & Evaluation Engine (`laptop/slam_pipeline/`, Python):**
   - Runs a real-time FastAPI + WebSocket server (`slam_pipeline serve`) supporting both **Surveyed/Saved Map Mode** (`--map`) and **Mapless Discovery Mode** (auto-constructing a gravity-aligned $z$-up `discovered_marker_map.json`).
   - Executes OpenCV ArUco detection, IPPE/RANSAC PnP pose recovery with cheirality validation, and a 6-DoF error-state EKF (`OnlineSlamTracker` / `PoseCorrectionFilter`) with $\chi^2$ Mahalanobis gating and tracking-loss relocalization.
   - Displays live top-down trajectory comparisons (VIO baseline vs. ArUco-corrected EKF), annotated camera frames, and filter telemetry in an HTML5 Canvas web dashboard (`http://<host>:8000/`).
   - Writes every live session in the exact same directory schema (`frames.csv`, `imu.csv`, `images/`, `manifest.json`) as offline ZIP exports so any dataset can be audited, re-calibrated, and replayed deterministically (`slam_pipeline process`).

### Architectural Justification
- Offloading OpenCV ArUco PnP, EKF fusion, visualization, and HTML report generation to Python on a laptop keeps the estimation pipeline inspectable, modular, and testable (`pytest`), while leveraging calibrated mobile camera + IMU hardware on the phone.
- Unifying live streaming and offline ZIP replay behind a single dataset schema guarantees full experimental reproducibility without sacrificing interactive live demonstration.

---

## 3. Hardware and Software Stack

| Component | Selection | Purpose |
|---|---|---|
| **Mobile Platform** | Android smartphone (`samsung SM-S928B`, Android 17, ARCore-supported) | Camera + IMU acquisition, ARCore VIO baseline, live UI & ZIP capture |
| **Laptop Host** | Windows/Linux/macOS laptop with Python 3.11+ (verified on Python 3.13.6) | Real-time FastAPI server, ArUco PnP, 6-DoF EKF, plots, evaluation |
| **Android Stack** | Kotlin, Android SDK 34, JDK 17, Google ARCore SDK `1.57.0`, OkHttp `4.12.0`, OpenGL ES 2.0 | Camera rendering, YUV→JPEG encoding, SensorManager IMU, WebSocket client |
| **Python Stack** | `numpy`, `opencv-contrib-python-headless`, `scipy`, `matplotlib`, `fastapi`, `uvicorn`, `websockets`, `pytest` | ArUco detection, `solvePnP`, `Rotation`/`Slerp`, EKF, web server, plotting |
| **Fiducial Targets** | OpenCV `DICT_4X4_50` markers (IDs `10–17`, `0.16 m` edge length) + `10×7` chessboard (`9×6` inner corners, `24 mm` squares) | Room landmarks and camera intrinsic calibration |
| **Transport** | USB (`adb reverse tcp:8000 tcp:8000`) or Wi-Fi LAN WebSocket + ZIP export | Low-latency live hybrid streaming and archival dataset transfer |

### Component Attribution (Permitted Use of Existing Libraries)
- **Reused external libraries:** Google ARCore (internal camera–IMU calibration and continuous VIO pose stream), OpenCV (`cv2.aruco`, `solvePnPGeneric`/`solvePnPRansac`, `calibrateCamera`), SciPy (`Rotation`, `Slerp`), FastAPI/Uvicorn.
- **Project-owned implementation:** Android ARCore/IMU capture app, WebSocket streaming client and live mini-map, `SE(3)` basis conversions and gravity-aligned world initialization, single/multi-marker PnP + cheirality pipeline, 6-DoF error-state EKF with analytical Jacobian and Mahalanobis gating, tracking-loss relocalization and loop-closure tracking, camera–IMU time-offset diagnostic, live web dashboard, and evaluation report generator.

---

## 4. Team Responsibilities

| Team Member | Student ID | Primary Responsibilities |
|---|---|---|
| **Rudra Bhatt** | `202401461` | Android sensing app (`MainActivity.kt`, `CameraRenderer.kt`, `CaptureWriter.kt`), ARCore session lifecycle, IMU logging, ZIP export, APK packaging, and mobile UI/mini-map integration |
| **Marm Bhatt** | `202401408` | System architecture, coordinate-frame conversions (`geometry.py`), ArUco PnP & cheirality pipeline (`markers.py`), 6-DoF error-state EKF & gating (`fusion.py`, `tracker.py`), FastAPI live server (`live_server.py`), and `LiveStreamClient.kt` |
| **Bhupendra Kumar** | `202621007` | Camera calibration & time-sync diagnostics (`calibration.py`, `time_sync.py`, `diagnostics.py`), automated `pytest` verification, real-device experiment execution (`Discovery_run`, `Test1`, `R1–R3`), demonstration recording, technical documentation, and presentation |

---

## 5. Development Milestones

| Milestone | Scope & Expected Outcome | Status |
|---|---|---|
| **M1** | Problem formulation, Option A hybrid architecture, coordinate conventions, stack setup | Completed |
| **M2** | Android camera/IMU acquisition, nanosecond timestamps, session inspector, chessboard calibration tool | Completed |
| **M3** | ArUco `DICT_4X4_50` detection, `IPPE_SQUARE` & multi-marker RANSAC PnP, cheirality checks | Completed |
| **M4** | Continuous ARCore VIO stream integration, camera-basis transform, anchor-aligned baseline | Completed |
| **M5** | Map builder (`gravity_aligned_z_up`), repeated landmark tracking, live canvas UI & HTML report | Completed |
| **M6** | 6-DoF EKF drift correction, $\chi^2$ gating, relocalization, real-device 8-marker room & desk evaluation | Completed |
| **M7** | Final deliverables: proposal, system design doc, curated real-device datasets, technical report, demo videos, presentation | Completed |
