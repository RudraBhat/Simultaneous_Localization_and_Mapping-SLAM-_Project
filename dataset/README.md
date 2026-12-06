# IE415 Recorded Datasets & Metadata

This directory contains the curated experimental datasets, fiducial target assets, session metadata, and pre-generated evaluation reports for the IE415 Visual–Inertial SLAM project.

## Contents

| Path | Description |
|---|---|
| `ie415_live_20261205_134542_451/` | Real phone–laptop live hybrid capture (`SM-S928B`, Android 17): 249 frames (32.05 s), 6,044 IMU samples (~94.0 Hz), primary marker ID `10` + `report/` |
| `ie415_live_20261205_152308_673/` | Real phone–laptop live hybrid capture (`SM-S928B`, Android 17): 186 frames (23.46 s), 4,445 IMU samples (~94.1 Hz), primary marker ID `11` + `report/` |
| `ie415_live_20261205_153243_347/` | Primary real phone–laptop live hybrid capture (`SM-S928B`, Android 17): 289 frames (37.08 s), 6,986 IMU samples (~93.9 Hz), primary marker ID `11` + `report/` |
| `synthetic_demo/` | Deterministic synthetic ground-truth benchmark (41 frames, 4 wall markers IDs `10–13`, injected 0.14 m VIO drift) + `report/` |
| `markers/` | Generated printable `DICT_4X4_50` ArUco PNG targets (IDs `10–13`) and `marker_set.json` |
| `experiment_log.csv` | Structured log summarizing runs `R1–R3` and synthetic benchmark `S1` |
| `marker_survey.csv` | Summary of discovered marker poses (`gravity_aligned_z_up`, `0.16 m` edge) across recorded runs |

## Dataset Schema

Each recorded session directory uses the unified live/offline schema:
- `manifest.json`: device model, Android release, sensor clocks, units, and capture mode (`option_a_live_hybrid` or synthetic demo).
- `frames.csv`: ARCore frame nanosecond timestamps, JPEG filenames (`images/frame_XXXXXX.jpg`), ARCore 6-DoF pose (`tx,ty,tz,qx,qy,qz,qw`), `tracking_state`, and per-frame CPU-image intrinsics (`fx,fy,cx,cy,width,height`).
- `imu.csv`: Android `SensorEvent.timestamp` (ns), `sensor` (`accelerometer` in $\text{m/s}^2$, `gyroscope` in $\text{rad/s}$), 3-axis values, and Android sensor accuracy.
- `discovered_marker_map.json`: gravity-aligned $z$-up marker map saved automatically by the live server when running without `--map`.
- `report/`: offline replay outputs (`index.html`, `summary.json`, `time_sync.json`, `trajectory_baseline.csv`, `trajectory_corrected.csv`, `marker_observations.csv`, `trajectory_xy.png`, `trajectory_3d.png`, `annotated/`).

## Reproducing Inspection and Reports

From `laptop/` (with the Python virtual environment activated):

```bash
# Inspect any recorded session
python -m slam_pipeline inspect --session ../dataset/ie415_live_20261205_153243_347

# Replay and regenerate the HTML report and plots
python -m slam_pipeline process --session ../dataset/ie415_live_20261205_153243_347 --map ../dataset/ie415_live_20261205_153243_347/discovered_marker_map.json --out ../work/repro_153243
```
