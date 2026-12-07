# IE415 Phone-Laptop Visual-Inertial SLAM

A course project prototype for Android phone capture and laptop-side ArUco mapping, 6-DoF EKF trajectory correction, and quantitative evaluation. The official IE415 handout is retained as [Project.pdf](Project.pdf).



**Team:** Rudra Bhatt (`202401461`), Marm Bhatt (`202401408`), Bhupendra Kumar (`202621007`)
## Problem statement

A person carries a smartphone through an indoor room containing approximately six to ten fixed ArUco markers. The sensing platform acquires camera images and inertial measurements while moving. The system must estimate a continuous trajectory, detect unique marker IDs, estimate marker poses relative to the camera, create or reuse a map of marker poses, and display the estimated trajectory in the same coordinate frame as that map.

ArUco markers may serve as:
1. Landmarks: their poses are initially unknown and estimated from observations.
2. Anchors: surveyed marker poses connect the estimate to a room coordinate frame.
3. Loop-closure identifiers: repeated detections of the same unique marker create re-observation constraints.
4. Relocalization references: a previously saved marker map is used during a later recording.

Markers support the continuous estimator; they do not replace it. During marker-free intervals, the trajectory must continue using the phone’s visual–inertial tracking

## System overview

## Deliverables (IE415 Section 11)

| # | Deliverable | Location |
|---|---|---|
| 1 | **Proposal** | [docs/PROPOSAL.md](docs/PROPOSAL.md) |
| 2 | **System design document** | [docs/SYSTEM_DESIGN.md](docs/SYSTEM_DESIGN.md) |
| 3 | **Working prototype** | [android-app/](android-app/) ([prebuilt APK](android-app/releases/IE415_SLAM_Capture-debug.apk)) & [laptop/slam_pipeline/](laptop/slam_pipeline/) |
| 4 | **Source code & build instructions** | This `README.md`, [android-app/](android-app/), and [laptop/](laptop/) |
| 5 | **Recorded datasets & metadata** | [dataset/](dataset/) (5 real `SM-S928B` runs including the 8-marker room discovery & mapped test runs, [room_map_8markers.json](dataset/room_map_8markers.json), [experiment_log.csv](dataset/experiment_log.csv), [marker_survey.csv](dataset/marker_survey.csv)) |
| 6 | **Technical report** | [docs/TECHNICAL_REPORT.md](docs/TECHNICAL_REPORT.md) |
| 7 | **Demonstration videos** | [Discovery.mp4 (YouTube)](https://youtu.be/V0LR4ghbdsw) · [Test1_Laptop.mp4 (YouTube)](https://youtu.be/ru3CRkljmJs) · [Test1.mp4 (YouTube Shorts)](https://youtube.com/shorts/SkQhgvWc6S0) |
| 8 | **Final presentation** | [IE415_SLAM_Presentation.pptx](IE415_SLAM_Presentation.pptx) |

## Demonstration Videos

Full live demonstration recordings (matched to the archived datasets and HTML reports in [dataset/](dataset/)):

1. **Discovery Run (`Discovery.mp4` -> `dataset/ie415_live_20261206_211241_847`)**: https://youtu.be/V0LR4ghbdsw  
   Full indoor room discovery walk (`1,410` frames, `183.52 s`, `34,633` IMU samples) mapping all 8 printed `DICT_4X4_50` ArUco markers (`IDs 10–17`, `0.207 m` edge) and closing the loop back to within `0.308 m`.
2. **Mapped Run — Laptop Dashboard (`Test1_Laptop.mp4` -> `dataset/ie415_live_20261206_212751_719`)**: https://youtu.be/ru3CRkljmJs  
   Live FastAPI/WebSocket dashboard showing real-time ARCore baseline vs. ArUco-corrected EKF trajectory, annotated camera frames, and Mahalanobis gating in mapped mode (`room_map_8markers.json`).
3. **Mapped Run — Phone Capture (`Test1.mp4` -> `dataset/ie415_live_20261206_212751_719`)**: https://youtube.com/shorts/SkQhgvWc6S0  
   On-device smartphone view during the live `Test1` walk (`572` frames, `72.97 s`, `13,766` IMU samples) with live mini-map (`LivePathView`) feedback.

## System overview (Option A — Phone–Laptop Live Hybrid + Offline Replay)

1. The Android app uses ARCore for camera frames, camera pose, and image intrinsics, and logs raw accelerometer and gyroscope events with their Android timestamps.
2. **Live Hybrid Mode**: The app streams JPEG frames, ARCore poses, and batched IMU samples over WebSocket (Wi-Fi or USB `adb reverse`) to the laptop FastAPI server, which runs real-time ArUco PnP + 6-DoF EKF fusion, updates a live HTML5 Canvas web dashboard (`http://<laptop>:8000/`), and streams corrected `(x, y, z)` poses back to the phone's live mini-map and `WebView`.
3. **Offline Replay**: Both live-streamed sessions and on-device recorded ZIP exports use the exact same dataset layout (`frames.csv`, `imu.csv`, `images/`, `manifest.json`) so any run can be inspected, re-processed, and rendered as a self-contained `index.html` evaluation report.

ARCore is the reused visual-inertial baseline. The project code owns the data workflow, marker-map constraints, correction filter, comparisons, and reporting. The markers therefore affect the estimated trajectory; the project does not just draw them over a finished phone path.

## Android app

Requirements:

- Android 7.0 or later.
- An ARCore-supported phone with camera, accelerometer, and gyroscope.
- Google Play Services for AR installed.
- Android SDK platform 34 and JDK 17 or later for building.

Build the debug APK from macOS, Linux, or Windows:

    cd android-app
    ./gradlew assembleDebug

The APK is written to android-app/app/build/outputs/apk/debug/app-debug.apk. Install with Android Studio or:

    adb install -r app/build/outputs/apk/debug/app-debug.apk

A prebuilt debug APK is also included at [android-app/releases/IE415_SLAM_Capture-debug.apk](android-app/releases/IE415_SLAM_Capture-debug.apk) for direct download from the project repository.

Open IE415 SLAM Capture, grant camera access, and wait for ARCore tracking to start. Tap Start, walk through the marked room, tap Stop, then tap Export ZIP and choose a location. The app samples camera images at about 10 Hz and logs IMU readings as they arrive. Keep one rear-camera mode active for a whole experiment.

## Python laptop setup

Python 3.11 or later is recommended.

    cd laptop
    python3 -m venv .venv
    source .venv/bin/activate
    python -m pip install -r requirements.txt

On Windows, activate the environment with:

    .venv\Scripts\activate

Create printable marker images. The sample uses dictionary DICT_4X4_50 and IDs 10 through 17:

    python -m slam_pipeline make-markers --out ../work/markers --ids 10 11 12 13 14 15 16 17 --dictionary DICT_4X4_50

Print the files at the same physical size. Measure the black marker square edge after printing; use that measurement in the map file. Spread about 6 to 10 markers across different walls and heights. Avoid putting all tags in one cluster.

## Map and calibration

Copy marker_map.example.json and edit the marker IDs, physical size, positions, and rotations to match the room. Distances use metres. T_world_marker maps the local printed marker frame into the room frame. The eight entries describe a hypothetical 4 m by 3 m room with tags on two opposite walls; they are illustrative coordinates and must be replaced with measurements from your room. The local marker +z axis points out from each print toward the room, and tag orientation must be represented correctly for each wall.

For a measured camera distortion model, make a board image and print it at 100% scale:

    python -m slam_pipeline make-board --out ../work/chessboard.png --columns 10 --rows 7

Capture at least 8 sharp images with the same phone lens and image mode used in the experiment. The calibration command expects 9 by 6 inner corners and 24 mm squares by default:

    python -m slam_pipeline calibrate --images ../work/calibration-images --out camera_calibration.json --columns 9 --rows 6 --square-size-m 0.024

The app also stores ARCore CPU-image intrinsics in each frame. If no calibration file is provided, the laptop uses those intrinsics and assumes zero distortion. For final quantitative work, prefer a measured calibration file.

## Live streaming & dashboard (Option A)

Start the laptop live server (with a surveyed map, or omit `--map` for gravity-aligned discovery mode):

    cd laptop
    python -m slam_pipeline serve --map marker_map.json --out ../work/live_sessions --port 8000

Over USB with ADB debugging enabled, forward port `8000` so the phone can stream to `127.0.0.1:8000`:

    adb reverse tcp:8000 tcp:8000

Or over the same Wi-Fi network, enter `<laptop-lan-ip>:8000` in the app's server field, tap **Stream**, then tap **Start**. View the live 2D trajectory and annotated camera feed in your laptop browser at `http://127.0.0.1:8000/` or directly inside the app via **WebView**. Click **Generate Report** on the dashboard (or **Stop** and run `process` offline) to produce `index.html`, plots, and metrics.

## Process an Android run offline

Copy the exported ZIP to the laptop (or replay a raw-image session from `dataset/`), then run:

    python -m slam_pipeline process --session ../dataset/ie415_live_20261205_153243_347 --map ../dataset/ie415_live_20261205_153243_347/discovered_marker_map.json --out ../work/results/run_01

Before processing, check the capture for missing images, tracking loss, timestamp ordering, sensor sample counts, and camera rate:

    python -m slam_pipeline inspect --session ../dataset/ie415_live_20261205_153243_347

Add --calibration camera_calibration.json if available. Open `work/results/run_01/index.html` (or view the pre-generated 8-marker room reports directly at [Discovery_run report](dataset/ie415_live_20261206_211241_847/report/index.html) and [Test1 report](dataset/ie415_live_20261206_212751_719/report/index.html)) for the evaluation outputs:

- trajectory_baseline.csv: ARCore VIO after alignment to the first mapped marker.
- trajectory_corrected.csv: VIO trajectory with ArUco pose updates.
- marker_observations.csv: detected IDs, reprojection error, filter acceptance, and correction size.
- summary.json and time_sync.json: run, IMU-rate, and timing diagnostics.
- annotated images and 2D/3D trajectory plots.

The observation CSV also includes each mapped marker's camera-relative 4x4 pose. See [docs/DATA_FORMAT.md](docs/DATA_FORMAT.md) for the schema and [docs/IE415_CONTROL_CONNECTION.md](docs/IE415_CONTROL_CONNECTION.md) for the estimator equations and course connection.

To create an initial persistent map from an exploratory run (using ARCore's gravity-aligned `+y` vertical to construct a horizontal `x-y` floor with `+z` up):

    python -m slam_pipeline build-map --session ../dataset/ie415_live_20261205_153243_347 --out marker_map.json --dictionary DICT_4X4_50 --marker-length-m 0.16 --calibration camera_calibration.json

That map aligns to ARCore gravity at the first tracked frame. For independent metric evaluation against a room CAD/tape reference, supply surveyed marker poses in `marker_map.json`.

To run the automated Python unit and live-server test suite:

    cd laptop
    pytest -c pyproject.toml tests -v

## Ground truth and experiments

Optionally put ground_truth.csv inside the unzipped session folder with columns timestamp_ns,x,y,z. Coordinates must use the same room frame as marker_map.json and the phone's monotonic timebase. The report calculates ATE RMSE, mean position error, endpoint error, and drift per metre when at least two reference points overlap the run.

Run and save separate datasets for:

1. A straight, L-shaped, or rectangular path.
2. A measurable marker-loss segment.
3. A closed loop that re-observes earlier marker IDs.
4. A repeat run using the saved map.
5. One difficult condition such as oblique views, occlusion, motion blur, or poor lighting.

Keep at least one independent reference route or surveyed point out of the correction map when evaluating accuracy.

## Known scope

- The Android app requires an ARCore-compatible device.
- ARCore's camera-IMU fusion is reused, not reimplemented; the report describes it as a reused estimator. Raw IMU data is logged for synchronization and sensor analysis.
- Camera-to-IMU extrinsics are handled internally by ARCore; the project does not claim to recalibrate them.
- The first version corrects the current pose with an EKF. A full pose graph for retroactively refining old keyframes is a possible extension.
- Phone sessions use a monotonic timestamp for both streams, but each device must be checked. The time-offset estimator needs visible rotation; straight-line data may not excite it enough.
- A map created from one exploratory run is not surveyed ground truth. Measure marker geometry independently for final evaluation.

See [docs/TECHNICAL_REPORT.md](docs/TECHNICAL_REPORT.md) for the complete mathematical formulation, real-device experimental results (`R1–R3`, `Discovery_run`, and `Test1`), and failure analysis.
See [docs/IE415_CONTROL_CONNECTION.md](docs/IE415_CONTROL_CONNECTION.md) for the state-estimation formulation and [docs/DATA_FORMAT.md](docs/DATA_FORMAT.md) for the session schema.
See [docs/PROJECT_PLAN.md](docs/PROJECT_PLAN.md) for requirement traceability and milestone status, [docs/PHONE_RUN_CHECKLIST.md](docs/PHONE_RUN_CHECKLIST.md) for field-capture procedures, and [dataset/experiment_log.csv](dataset/experiment_log.csv) / [dataset/marker_survey.csv](dataset/marker_survey.csv) for the recorded experimental logs and marker coordinates.
