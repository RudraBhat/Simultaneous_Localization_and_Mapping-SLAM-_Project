# IE415 Recorded Datasets & Metadata

This directory contains the real experimental datasets captured on a Samsung Galaxy S24 Ultra (`SM-S928B`, Android 17), fiducial target assets, 8-marker room map, session metadata, and pre-generated evaluation reports for the IE415 Visual–Inertial SLAM project.

## Contents

| Path | Description |
|---|---|
| `ie415_live_20261206_211241_847/` | **8-Marker Room Discovery Run (`Discovery_run`, `D1`)**: Full room closed-loop walk (`1,410` frames, `183.52 s`, `7.68 Hz`), `34,633` IMU samples (`~94.3 Hz`), observing all 8 printed `DICT_4X4_50` markers (`IDs 10–17`, `0.207 m` edge) + `report/` (Video: [Discovery.mp4](https://youtu.be/V0LR4ghbdsw)) |
| `ie415_live_20261206_212751_719/` | **8-Marker Mapped Repeat Run (`Test1`, `T1`)**: Live hybrid walk in mapped mode (`--map room_map_8markers.json`, `572` frames, `72.97 s`, `7.83 Hz`), `13,766` IMU samples (`~94.1 Hz`), observing markers `IDs 10–17` + `report/` (Videos: [Test1_Laptop.mp4](https://youtu.be/ru3CRkljmJs), [Test1.mp4](https://youtube.com/shorts/SkQhgvWc6S0)) |
| `ie415_live_20261205_134542_451/` | Real phone–laptop live hybrid capture (`R1`, `SM-S928B`, Android 17): `249` frames (`32.05 s`), `6,044` IMU samples (`~94.0 Hz`), primary marker ID `10` (`0.16 m`) + `report/` |
| `ie415_live_20261205_152308_673/` | Real phone–laptop live hybrid capture (`R2`, `SM-S928B`, Android 17): `186` frames (`23.46 s`), `4,445` IMU samples (`~94.1 Hz`), primary marker ID `11` (`0.16 m`) + `report/` |
| `ie415_live_20261205_153243_347/` | Real phone–laptop live hybrid capture (`R3`, `SM-S928B`, Android 17): `289` frames (`37.08 s`), `6,986` IMU samples (`~93.9 Hz`), primary marker ID `11` (`0.16 m`) + `report/` |
| `room_map_8markers.json` | 8-marker room map (`DICT_4X4_50`, `IDs 10–17`, `0.207 m` edge, `gravity_aligned_z_up`) used during live mapped evaluation (`Test1`) |
| `markers/` | Generated printable `DICT_4X4_50` ArUco PNG targets and `marker_set.json` |
| `experiment_log.csv` | Structured experiment log summarizing all 5 real-device runs (`R1–R3`, `D1`, `T1`) |
| `marker_survey.csv` | Summary of mapped marker poses (`gravity_aligned_z_up`) across the 8-marker room study (`0.207 m`) and earlier desk runs (`0.16 m`) |

## Dataset Schema

Each recorded session directory uses the unified live/offline schema:
- `manifest.json`: device model, Android release, sensor clocks, units, and capture mode (`option_a_live_hybrid`).
- `frames.csv`: ARCore frame nanosecond timestamps, JPEG filenames (`images/frame_XXXXXX.jpg`), ARCore 6-DoF pose (`tx,ty,tz,qx,qy,qz,qw`), `tracking_state`, and per-frame CPU-image intrinsics (`fx,fy,cx,cy,width,height`).
- `imu.csv`: Android `SensorEvent.timestamp` (ns), `sensor` (`accelerometer` in $\text{m/s}^2$, `gyroscope` in $\text{rad/s}$), 3-axis values, and Android sensor accuracy.
- `discovered_marker_map.json`: gravity-aligned $z$-up marker map saved automatically by the live server when running in discovery mode (without `--map`).
- `report/`: offline replay outputs (`index.html`, `summary.json`, `time_sync.json`, `trajectory_baseline.csv`, `trajectory_corrected.csv`, `marker_observations.csv`, `trajectory_xy.png`, `trajectory_3d.png`, `annotated/`).
- `images/`: raw `640×480` camera JPEGs are included for the desk runs (`R1–R3`) for full offline CLI replay; for the larger 8-marker room runs (`Discovery_run`, `Test1`), telemetry CSVs, IMU logs, maps, and complete `report/` outputs (including sampled `annotated/` frames) are archived while raw image sequences are kept outside Git alongside the `.mp4` videos.

## Reproducing Inspection and Reports

From `laptop/` (with the Python virtual environment activated):

```bash
# Inspect and replay a full raw-image session (e.g., R3)
python -m slam_pipeline inspect --session ../dataset/ie415_live_20261205_153243_347
python -m slam_pipeline process --session ../dataset/ie415_live_20261205_153243_347 --map ../dataset/ie415_live_20261205_153243_347/discovered_marker_map.json --out ../work/repro_153243
```

Pre-generated HTML reports and plots for the 8-marker room runs are available directly at `ie415_live_20261206_211241_847/report/index.html` and `ie415_live_20261206_212751_719/report/index.html`.
