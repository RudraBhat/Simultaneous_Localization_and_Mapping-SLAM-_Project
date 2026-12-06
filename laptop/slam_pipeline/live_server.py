from __future__ import annotations

import asyncio
import base64
import csv
import datetime
import json
import time
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, HTMLResponse, Response
from scipy.spatial.transform import Rotation

from .geometry import (
    arcore_pose_to_opencv_camera,
    gravity_aligned_world_from_arcore,
    quaternion_xyzw,
)
from .markers import (
    ArucoDetector,
    MarkerMap,
    estimate_world_camera_pose,
    marker_object_corners,
    solve_single_marker_ippe,
)
from .pipeline import process_session
from .session import load_distortion
from .tracker import OnlineSlamTracker, TrackerStep


def _format_float(value: float) -> str:
    return f"{float(value):.9g}"


def _pose_summary(pose: np.ndarray | None) -> dict[str, float] | None:
    if pose is None:
        return None
    rot = pose[:3, :3]
    fwd = rot[:, 2]
    yaw_deg = float(np.rad2deg(np.arctan2(fwd[1], fwd[0])))
    q = quaternion_xyzw(pose)
    return {
        "x": float(pose[0, 3]),
        "y": float(pose[1, 3]),
        "z": float(pose[2, 3]),
        "yaw_deg": yaw_deg,
        "qx": float(q[0]),
        "qy": float(q[1]),
        "qz": float(q[2]),
        "qw": float(q[3]),
    }


class LiveSlamEngine:
    """Real-time Option A SLAM processor that also records standard offline replay sessions."""

    def __init__(
        self,
        out_dir: Path,
        marker_map_path: Path | None = None,
        calibration_path: Path | None = None,
        dictionary_name: str = "DICT_4X4_50",
        marker_length_m: float = 0.16,
    ):
        self.out_dir = out_dir.resolve()
        self.out_dir.mkdir(parents=True, exist_ok=True)
        self.marker_map_path = marker_map_path.resolve() if marker_map_path else None
        self.surveyed_map = (
            MarkerMap.load(self.marker_map_path) if self.marker_map_path else None
        )
        self.calibration_path = calibration_path.resolve() if calibration_path else None
        self.calibration = (
            json.loads(self.calibration_path.read_text(encoding="utf-8"))
            if self.calibration_path
            else None
        )
        self.distortion = load_distortion(self.calibration_path)
        self.dictionary_name = (
            self.surveyed_map.dictionary_name if self.surveyed_map else dictionary_name
        )
        self.marker_length_m = (
            self.surveyed_map.marker_length_m if self.surveyed_map else float(marker_length_m)
        )
        self.detector = ArucoDetector(self.dictionary_name)

        self.session_dir: Path | None = None
        self.recording: bool = False
        self._frames_file = None
        self._frames_writer = None
        self._imu_file = None
        self._imu_writer = None
        self.device_info: dict[str, str] = {}

        self.tracker = OnlineSlamTracker()
        self.discovered_transforms: dict[int, np.ndarray] = {}
        self.pre_anchor_buffer: list[np.ndarray] = []
        self.path_corrected: list[list[float]] = []
        self.path_baseline: list[list[float]] = []
        self.frame_count: int = 0
        self.imu_count: int = 0
        self.latest_annotated_jpeg: bytes | None = None
        self._recent_frame_times: list[float] = []
        self.latest_state: dict[str, Any] = self._build_state_payload(
            tracking_state="IDLE",
            visible_ids=[],
            used_ids=[],
            reprojection_rms="",
            inliers=0,
            update=None,
            reason="Waiting for phone stream...",
            corrected_pose=None,
            baseline_pose=None,
            point_corrected=None,
            point_baseline=None,
            include_paths=False,
        )

    def _markers_payload(self) -> list[dict[str, float | int]]:
        source = (
            self.surveyed_map.transforms
            if self.surveyed_map is not None
            else self.discovered_transforms
        )
        return [
            {
                "id": int(mid),
                "x": float(t[0, 3]),
                "y": float(t[1, 3]),
                "z": float(t[2, 3]),
            }
            for mid, t in sorted(source.items())
        ]

    def start_session(
        self, device: str = "Android Live Stream", android_release: str = "unknown"
    ) -> dict[str, Any]:
        if self.recording:
            self.stop_session()
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]
        self.session_dir = self.out_dir / f"ie415_live_{stamp}"
        images_dir = self.session_dir / "images"
        images_dir.mkdir(parents=True, exist_ok=True)

        self._frames_file = (self.session_dir / "frames.csv").open(
            "w", newline="", encoding="utf-8"
        )
        self._frames_writer = csv.writer(self._frames_file)
        self._frames_writer.writerow(
            [
                "timestamp_ns",
                "image_file",
                "tx",
                "ty",
                "tz",
                "qx",
                "qy",
                "qz",
                "qw",
                "tracking_state",
                "fx",
                "fy",
                "cx",
                "cy",
                "width",
                "height",
            ]
        )
        self._imu_file = (self.session_dir / "imu.csv").open(
            "w", newline="", encoding="utf-8"
        )
        self._imu_writer = csv.writer(self._imu_file)
        self._imu_writer.writerow(["timestamp_ns", "sensor", "x", "y", "z", "accuracy"])

        self.device_info = {"device": device, "android_release": android_release}
        self.recording = True
        self.tracker = OnlineSlamTracker()
        self.discovered_transforms = {}
        self.pre_anchor_buffer = []
        self.path_corrected = []
        self.path_baseline = []
        self.frame_count = 0
        self.imu_count = 0
        self.latest_annotated_jpeg = None
        self._recent_frame_times = []
        self._write_manifest()
        self.latest_state = self._build_state_payload(
            tracking_state="INITIALIZING",
            visible_ids=[],
            used_ids=[],
            reprojection_rms="",
            inliers=0,
            update=None,
            reason="Session started; waiting for frames...",
            corrected_pose=None,
            baseline_pose=None,
            point_corrected=None,
            point_baseline=None,
            include_paths=False,
        )
        return self.snapshot()

    def stop_session(self) -> dict[str, Any]:
        if self._frames_file is not None:
            self._frames_file.flush()
            self._frames_file.close()
            self._frames_file = None
            self._frames_writer = None
        if self._imu_file is not None:
            self._imu_file.flush()
            self._imu_file.close()
            self._imu_file = None
            self._imu_writer = None
        self.recording = False
        if self.session_dir is not None:
            self._write_manifest()
            if self.surveyed_map is None and self.discovered_transforms:
                discovered_map = MarkerMap(
                    dictionary_name=self.dictionary_name,
                    marker_length_m=self.marker_length_m,
                    transforms=dict(self.discovered_transforms),
                    world_frame="gravity_aligned_z_up",
                )
                discovered_map.write(self.session_dir / "discovered_marker_map.json")
        self.latest_state["recording"] = False
        self.latest_state["reason"] = "Session stopped and saved."
        return self.snapshot()

    def _write_manifest(self) -> None:
        if self.session_dir is None:
            return
        manifest = {
            "format_version": 1,
            "device": self.device_info.get("device", "Android Live Stream"),
            "android_release": self.device_info.get("android_release", "unknown"),
            "camera_stream": "Live streamed ARCore JPEG frames",
            "camera_pose": "ARCore physical camera pose in the session world frame",
            "frame_time": "ARCore Frame.timestamp in nanoseconds",
            "imu_time": "SensorEvent.timestamp in nanoseconds",
            "imu_axes": "Android sensor coordinate system; accelerometer in m/s^2; gyroscope in rad/s",
            "images": "images/frame_XXXXXX.jpg",
            "mode": "option_a_live_hybrid",
        }
        (self.session_dir / "manifest.json").write_text(
            json.dumps(manifest, indent=2) + "\n", encoding="utf-8"
        )

    def ingest_imu(self, samples: list[Any]) -> int:
        if not self.recording or self.session_dir is None:
            self.start_session()
        assert self._imu_writer is not None and self._imu_file is not None
        written = 0
        for sample in samples:
            if isinstance(sample, dict):
                row = [
                    int(sample["timestamp_ns"]),
                    str(sample["sensor"]),
                    _format_float(sample["x"]),
                    _format_float(sample["y"]),
                    _format_float(sample["z"]),
                    int(sample.get("accuracy", 3)),
                ]
            else:
                row = [
                    int(sample[0]),
                    str(sample[1]),
                    _format_float(sample[2]),
                    _format_float(sample[3]),
                    _format_float(sample[4]),
                    int(sample[5]) if len(sample) > 5 else 3,
                ]
            self._imu_writer.writerow(row)
            written += 1
        self._imu_file.flush()
        self.imu_count += written
        self.latest_state["imu_count"] = self.imu_count
        return written

    def _camera_matrix_for_frame(
        self, fx: float, fy: float, cx: float, cy: float, width: int, height: int
    ) -> np.ndarray:
        if self.calibration is not None:
            matrix = np.asarray(self.calibration["camera_matrix"], dtype=float).copy()
            calib_size = self.calibration.get("image_size")
            if calib_size and width > 0 and height > 0:
                matrix[0, :] *= width / float(calib_size[0])
                matrix[1, :] *= height / float(calib_size[1])
            return matrix
        return np.array(
            [[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]],
            dtype=float,
        )

    def ingest_frame(self, payload: dict[str, Any]) -> dict[str, Any]:
        if not self.recording or self.session_dir is None:
            self.start_session()
        assert self._frames_writer is not None and self._frames_file is not None

        now = time.perf_counter()
        self._recent_frame_times.append(now)
        self._recent_frame_times = [t for t in self._recent_frame_times if now - t <= 3.0]

        timestamp_ns = int(payload["timestamp_ns"])
        tx, ty, tz = float(payload["tx"]), float(payload["ty"]), float(payload["tz"])
        qx, qy, qz, qw = (
            float(payload["qx"]),
            float(payload["qy"]),
            float(payload["qz"]),
            float(payload["qw"]),
        )
        tracking_state = str(payload.get("tracking_state", "UNKNOWN"))
        fx, fy = float(payload["fx"]), float(payload["fy"])
        cx, cy = float(payload["cx"]), float(payload["cy"])
        width, height = int(payload["width"]), int(payload["height"])

        jpeg_raw = payload.get("jpeg_b64")
        if not jpeg_raw:
            raise ValueError("Missing jpeg_b64 in frame payload.")
        jpeg_bytes = base64.b64decode(jpeg_raw)

        self.frame_count += 1
        rel_image = f"images/frame_{self.frame_count:06d}.jpg"
        (self.session_dir / rel_image).write_bytes(jpeg_bytes)

        self._frames_writer.writerow(
            [
                timestamp_ns,
                rel_image,
                _format_float(tx),
                _format_float(ty),
                _format_float(tz),
                _format_float(qx),
                _format_float(qy),
                _format_float(qz),
                _format_float(qw),
                tracking_state,
                _format_float(fx),
                _format_float(fy),
                _format_float(cx),
                _format_float(cy),
                width,
                height,
            ]
        )
        self._frames_file.flush()

        image = cv2.imdecode(np.frombuffer(jpeg_bytes, dtype=np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            raise ValueError("Could not decode incoming JPEG frame.")

        camera_matrix = self._camera_matrix_for_frame(fx, fy, cx, cy, image.shape[1], image.shape[0])
        pose_arcore_cv = arcore_pose_to_opencv_camera((tx, ty, tz), (qx, qy, qz, qw))

        if self.surveyed_map is not None:
            measurement, report, annotated = estimate_world_camera_pose(
                image, camera_matrix, self.distortion, self.surveyed_map, self.detector
            )
            if not self.tracker.is_initialized and tracking_state.upper() == "TRACKING" and measurement is None:
                self.pre_anchor_buffer.append(pose_arcore_cv.copy())
            step = self.tracker.step(
                timestamp_ns, tracking_state, pose_arcore_cv, measurement, report
            )
            if step.initialized_now and self.pre_anchor_buffer and self.tracker.world_from_arcore is not None:
                for buf_pose in self.pre_anchor_buffer:
                    w_pose = self.tracker.world_from_arcore @ buf_pose
                    self.path_baseline.append([float(w_pose[0, 3]), float(w_pose[1, 3]), float(w_pose[2, 3])])
                self.pre_anchor_buffer.clear()
        else:
            # Mapless discovery mode: align z-up using ARCore gravity on first tracked pose.
            annotated = image.copy()
            corners, ids, _ = self.detector.detect(image)
            ids_list = [] if ids is None else [int(v) for v in ids.flatten()]
            if ids is not None and len(ids):
                cv2.aruco.drawDetectedMarkers(annotated, corners, ids)
            if not self.tracker.is_initialized and tracking_state.upper() == "TRACKING":
                wfa = gravity_aligned_world_from_arcore(pose_arcore_cv)
                self.tracker.initialize_from_pose(
                    wfa @ pose_arcore_cv, pose_arcore_cv, timestamp_ns, world_from_arcore=wfa
                )
            report = {
                "marker_ids": ids_list,
                "used_ids": ids_list,
                "reprojection_rms_px": "",
                "inliers": 0,
                "reason": "discovery mode",
            }
            if self.tracker.is_initialized and self.tracker.frame_index == 0 and self.tracker.world_from_arcore is not None:
                self.tracker.frame_index = 1
                step_pose = self.tracker.filter_state.pose.copy()
                step_base = self.tracker.world_from_arcore @ pose_arcore_cv
                step = TrackerStep(step_pose, step_base, None, "gravity-aligned start")
            else:
                step = self.tracker.step(
                    timestamp_ns, tracking_state, pose_arcore_cv, None, report
                )
            if ids is not None and step.pose is not None:
                local_corners = marker_object_corners(self.marker_length_m)
                for idx, mid in enumerate(ids_list):
                    img_pts = np.asarray(corners[idx], dtype=np.float32).reshape(4, 2)
                    solved = solve_single_marker_ippe(
                        local_corners, img_pts, camera_matrix, self.distortion
                    )
                    if solved is not None:
                        cam_marker, rvec, tvec = solved
                        if mid not in self.discovered_transforms:
                            self.discovered_transforms[mid] = step.pose @ cam_marker
                        cv2.drawFrameAxes(
                            annotated,
                            camera_matrix,
                            self.distortion,
                            rvec,
                            tvec,
                            min(0.06, self.marker_length_m * 0.3),
                        )

        cv2.putText(
            annotated,
            f"{tracking_state} | #{self.frame_count}",
            (12, 26),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (40, 210, 120),
            2,
            cv2.LINE_AA,
        )
        ok_jpg, encoded = cv2.imencode(
            ".jpg", annotated, [int(cv2.IMWRITE_JPEG_QUALITY), 75]
        )
        if ok_jpg:
            self.latest_annotated_jpeg = encoded.tobytes()

        point_corr = (
            [float(step.pose[0, 3]), float(step.pose[1, 3]), float(step.pose[2, 3])]
            if step.pose is not None and self.tracker.is_initialized
            else None
        )
        point_base = (
            [float(step.baseline_pose[0, 3]), float(step.baseline_pose[1, 3]), float(step.baseline_pose[2, 3])]
            if step.baseline_pose is not None
            else None
        )
        if point_corr is not None:
            self.path_corrected.append(point_corr)
        if point_base is not None:
            self.path_baseline.append(point_base)

        state = self._build_state_payload(
            tracking_state=tracking_state,
            visible_ids=report.get("marker_ids", []),
            used_ids=report.get("used_ids", []),
            reprojection_rms=report.get("reprojection_rms_px", ""),
            inliers=int(report.get("inliers", 0)),
            update=step.update,
            reason=step.reason,
            corrected_pose=_pose_summary(step.pose if self.tracker.is_initialized else None),
            baseline_pose=_pose_summary(step.baseline_pose),
            point_corrected=point_corr,
            point_baseline=point_base,
            include_paths=False,
        )
        self.latest_state = {
            **state,
            "path_corrected": list(self.path_corrected),
            "path_baseline": list(self.path_baseline),
        }
        return state

    def _compute_fps(self) -> float:
        if len(self._recent_frame_times) < 2:
            return 0.0
        span = self._recent_frame_times[-1] - self._recent_frame_times[0]
        return (len(self._recent_frame_times) - 1) / span if span > 1e-6 else 0.0

    def _build_state_payload(
        self,
        *,
        tracking_state: str,
        visible_ids: list[int],
        used_ids: list[int],
        reprojection_rms: object,
        inliers: int,
        update,
        reason: str,
        corrected_pose: dict[str, float] | None,
        baseline_pose: dict[str, float] | None,
        point_corrected: list[float] | None,
        point_baseline: list[float] | None,
        include_paths: bool,
    ) -> dict[str, Any]:
        payload: dict[str, Any] = {
            "type": "snapshot" if include_paths else "update",
            "session_id": self.session_dir.name if self.session_dir else None,
            "recording": self.recording,
            "frame_count": self.frame_count,
            "imu_count": self.imu_count,
            "fps": round(self._compute_fps(), 2),
            "tracking_state": tracking_state,
            "initialized": self.tracker.is_initialized,
            "map_mode": "surveyed" if self.surveyed_map is not None else "discovery",
            "corrected_pose": corrected_pose,
            "baseline_pose": baseline_pose,
            "visible_marker_ids": list(visible_ids),
            "used_marker_ids": list(used_ids),
            "reprojection_rms_px": reprojection_rms,
            "inliers": inliers,
            "filter_update": None if update is None else update.accepted,
            "mahalanobis": None if update is None else round(update.mahalanobis, 3),
            "position_correction_m": None if update is None else round(update.position_correction_m, 4),
            "angle_correction_deg": None if update is None else round(update.angle_correction_deg, 3),
            "accepted_updates": self.tracker.marker_updates_accepted,
            "rejected_updates": self.tracker.marker_updates_rejected,
            "reason": reason,
            "markers": self._markers_payload(),
            "point_corrected": point_corrected,
            "point_baseline": point_baseline,
            "annotated_jpeg_b64": (
                base64.b64encode(self.latest_annotated_jpeg).decode("ascii")
                if self.latest_annotated_jpeg is not None
                else None
            ),
        }
        if include_paths:
            payload["path_corrected"] = list(self.path_corrected)
            payload["path_baseline"] = list(self.path_baseline)
        return payload

    def snapshot(self) -> dict[str, Any]:
        return {
            **self.latest_state,
            "type": "snapshot",
            "session_id": self.session_dir.name if self.session_dir else None,
            "recording": self.recording,
            "markers": self._markers_payload(),
            "path_corrected": list(self.path_corrected),
            "path_baseline": list(self.path_baseline),
        }

    def finalize_session(self) -> dict[str, Any]:
        if self.session_dir is None or self.frame_count == 0:
            raise ValueError("No live session frames recorded yet.")
        if self.recording:
            self.stop_session()
        map_path = self.marker_map_path
        if map_path is None:
            discovered_path = self.session_dir / "discovered_marker_map.json"
            if not discovered_path.exists():
                raise ValueError(
                    "No marker map was provided and no ArUco markers were discovered during the run."
                )
            map_path = discovered_path
        report_dir = self.session_dir / "report"
        summary = process_session(
            self.session_dir,
            map_path,
            report_dir,
            calibration_path=self.calibration_path,
        )
        return {
            "session_id": self.session_dir.name,
            "report_url": f"/reports/{self.session_dir.name}/report/index.html",
            "summary": summary,
        }


def create_app(
    out_dir: Path,
    marker_map_path: Path | None = None,
    calibration_path: Path | None = None,
    dictionary_name: str = "DICT_4X4_50",
    marker_length_m: float = 0.16,
) -> FastAPI:
    engine = LiveSlamEngine(
        out_dir=out_dir,
        marker_map_path=marker_map_path,
        calibration_path=calibration_path,
        dictionary_name=dictionary_name,
        marker_length_m=marker_length_m,
    )
    engine_lock = asyncio.Lock()
    dashboard_path = Path(__file__).parent / "static" / "dashboard.html"

    @asynccontextmanager
    async def lifespan(_app: FastAPI):
        yield
        async with engine_lock:
            if engine.recording:
                engine.stop_session()

    app = FastAPI(title="IE415 Live SLAM Server", lifespan=lifespan)
    app.state.engine = engine
    dashboard_clients: set[WebSocket] = set()

    async def broadcast_dashboard(message: dict[str, Any]) -> None:
        if not dashboard_clients:
            return
        text = json.dumps(message)
        stale: list[WebSocket] = []
        for client in list(dashboard_clients):
            try:
                await client.send_text(text)
            except Exception:
                stale.append(client)
        for client in stale:
            dashboard_clients.discard(client)

    @app.get("/", response_class=HTMLResponse)
    async def get_dashboard() -> HTMLResponse:
        return HTMLResponse(dashboard_path.read_text(encoding="utf-8"))

    @app.get("/api/status")
    async def get_status() -> dict[str, Any]:
        async with engine_lock:
            return engine.snapshot()

    @app.get("/api/latest_frame.jpg")
    async def get_latest_frame() -> Response:
        async with engine_lock:
            jpg = engine.latest_annotated_jpeg
        if jpg is None:
            raise HTTPException(status_code=404, detail="No frame received yet.")
        return Response(content=jpg, media_type="image/jpeg")

    @app.post("/api/session/start")
    async def api_start_session(body: dict[str, Any] | None = None) -> dict[str, Any]:
        body = body or {}
        async with engine_lock:
            snap = engine.start_session(
                device=str(body.get("device", "Android Live Stream")),
                android_release=str(body.get("android_release", "unknown")),
            )
        await broadcast_dashboard(snap)
        return snap

    @app.post("/api/session/stop")
    async def api_stop_session() -> dict[str, Any]:
        async with engine_lock:
            snap = engine.stop_session()
        await broadcast_dashboard(snap)
        return snap

    @app.post("/api/session/finalize")
    async def api_finalize_session() -> dict[str, Any]:
        async with engine_lock:
            try:
                result = await asyncio.to_thread(engine.finalize_session)
            except Exception as exc:
                raise HTTPException(status_code=400, detail=str(exc)) from exc
            snap = engine.snapshot()
        await broadcast_dashboard(snap)
        return result

    @app.post("/api/ingest/imu")
    async def api_ingest_imu(body: dict[str, Any]) -> dict[str, Any]:
        samples = body.get("samples", [])
        async with engine_lock:
            count = engine.ingest_imu(samples)
        return {"accepted": count}

    @app.post("/api/ingest/frame")
    async def api_ingest_frame(body: dict[str, Any]) -> dict[str, Any]:
        async with engine_lock:
            try:
                state = await asyncio.to_thread(engine.ingest_frame, body)
            except Exception as exc:
                raise HTTPException(status_code=400, detail=str(exc)) from exc
        await broadcast_dashboard(state)
        return {
            "frame_count": state["frame_count"],
            "tracking_state": state["tracking_state"],
            "corrected_pose": state["corrected_pose"],
            "visible_marker_ids": state["visible_marker_ids"],
            "reason": state["reason"],
        }

    @app.get("/reports/{file_path:path}")
    async def get_report_file(file_path: str) -> FileResponse:
        base = engine.out_dir
        target = (base / file_path).resolve()
        if base not in target.parents or not target.is_file():
            raise HTTPException(status_code=404, detail="Report file not found.")
        return FileResponse(target)

    @app.websocket("/ws/dashboard")
    async def ws_dashboard(websocket: WebSocket) -> None:
        await websocket.accept()
        dashboard_clients.add(websocket)
        try:
            async with engine_lock:
                snap = engine.snapshot()
            await websocket.send_text(json.dumps(snap))
            while True:
                await websocket.receive_text()
        except WebSocketDisconnect:
            pass
        except Exception:
            pass
        finally:
            dashboard_clients.discard(websocket)

    @app.websocket("/ws/ingest")
    async def ws_ingest(websocket: WebSocket) -> None:
        await websocket.accept()
        try:
            while True:
                raw = await websocket.receive_text()
                msg = json.loads(raw)
                msg_type = msg.get("type", "")
                if msg_type == "session_start":
                    async with engine_lock:
                        snap = engine.start_session(
                            device=str(msg.get("device", "Android Live Stream")),
                            android_release=str(msg.get("android_release", "unknown")),
                        )
                    await broadcast_dashboard(snap)
                    await websocket.send_text(
                        json.dumps({"type": "session_ack", "session_id": snap["session_id"]})
                    )
                elif msg_type == "imu":
                    async with engine_lock:
                        engine.ingest_imu(msg.get("samples", []))
                elif msg_type == "frame":
                    async with engine_lock:
                        state = await asyncio.to_thread(engine.ingest_frame, msg)
                    await broadcast_dashboard(state)
                    await websocket.send_text(
                        json.dumps(
                            {
                                "type": "pose_ack",
                                "frame_count": state["frame_count"],
                                "tracking_state": state["tracking_state"],
                                "corrected_pose": state["corrected_pose"],
                                "visible_marker_ids": state["visible_marker_ids"],
                                "reason": state["reason"],
                            }
                        )
                    )
                elif msg_type == "session_stop":
                    async with engine_lock:
                        snap = engine.stop_session()
                    await broadcast_dashboard(snap)
                    await websocket.send_text(
                        json.dumps({"type": "stop_ack", "session_id": snap["session_id"]})
                    )
        except WebSocketDisconnect:
            pass

    return app


def run_live_server(
    host: str = "0.0.0.0",
    port: int = 8000,
    out_dir: Path = Path("../work/live_sessions"),
    marker_map_path: Path | None = None,
    calibration_path: Path | None = None,
    dictionary_name: str = "DICT_4X4_50",
    marker_length_m: float = 0.16,
) -> None:
    import uvicorn

    app = create_app(
        out_dir=out_dir,
        marker_map_path=marker_map_path,
        calibration_path=calibration_path,
        dictionary_name=dictionary_name,
        marker_length_m=marker_length_m,
    )
    uvicorn.run(app, host=host, port=port, log_level="info")
