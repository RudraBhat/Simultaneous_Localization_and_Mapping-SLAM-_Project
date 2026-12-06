from __future__ import annotations

import asyncio
import base64
import csv
import json
import socket
import threading
import time
import urllib.request
from pathlib import Path

import uvicorn
import websockets

from slam_pipeline.demo import create_synthetic_session
from slam_pipeline.diagnostics import inspect_session
from slam_pipeline.live_server import create_app


def _free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return int(sock.getsockname()[1])


def test_live_server_streams_records_and_finalizes(tmp_path: Path):
    synth_dir = tmp_path / "synth"
    session_dir, map_path = create_synthetic_session(synth_dir, frame_count=15)

    live_out = tmp_path / "live_out"
    port = _free_port()
    app = create_app(out_dir=live_out, marker_map_path=map_path)
    config = uvicorn.Config(app, host="127.0.0.1", port=port, log_level="warning")
    server = uvicorn.Server(config)
    thread = threading.Thread(target=server.run, daemon=True)
    thread.start()

    try:
        # Wait until server is ready
        deadline = time.time() + 10.0
        while time.time() < deadline:
            try:
                with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/status", timeout=1.0) as resp:
                    if resp.status == 200:
                        break
            except Exception:
                time.sleep(0.05)
        else:
            raise AssertionError("Live server did not start in time.")

        # Check dashboard HTML
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/", timeout=2.0) as resp:
            html = resp.read().decode("utf-8")
            assert "IE415 Live Visual-Inertial + ArUco SLAM" in html

        with (session_dir / "frames.csv").open(newline="", encoding="utf-8") as f:
            frame_rows = list(csv.DictReader(f))
        with (session_dir / "imu.csv").open(newline="", encoding="utf-8") as f:
            imu_rows = list(csv.DictReader(f))

        async def _stream() -> tuple[list[dict], list[dict]]:
            dash_msgs: list[dict] = []
            acks: list[dict] = []
            async with websockets.connect(f"ws://127.0.0.1:{port}/ws/dashboard") as dash_ws:
                snap = json.loads(await asyncio.wait_for(dash_ws.recv(), timeout=3.0))
                assert snap["type"] == "snapshot"

                async with websockets.connect(f"ws://127.0.0.1:{port}/ws/ingest") as ingest_ws:
                    await ingest_ws.send(
                        json.dumps({"type": "session_start", "device": "PytestPhone", "android_release": "14"})
                    )
                    session_ack = json.loads(await asyncio.wait_for(ingest_ws.recv(), timeout=3.0))
                    assert session_ack["type"] == "session_ack"

                    # Drain session_start broadcast
                    await asyncio.wait_for(dash_ws.recv(), timeout=3.0)

                    # Send IMU batch
                    imu_batch = [
                        [int(r["timestamp_ns"]), r["sensor"], float(r["x"]), float(r["y"]), float(r["z"]), int(r["accuracy"])]
                        for r in imu_rows
                    ]
                    await ingest_ws.send(json.dumps({"type": "imu", "samples": imu_batch}))

                    # Stream frames
                    for row in frame_rows:
                        jpg_b64 = base64.b64encode((session_dir / row["image_file"]).read_bytes()).decode("ascii")
                        await ingest_ws.send(
                            json.dumps(
                                {
                                    "type": "frame",
                                    "timestamp_ns": int(row["timestamp_ns"]),
                                    "tx": float(row["tx"]),
                                    "ty": float(row["ty"]),
                                    "tz": float(row["tz"]),
                                    "qx": float(row["qx"]),
                                    "qy": float(row["qy"]),
                                    "qz": float(row["qz"]),
                                    "qw": float(row["qw"]),
                                    "tracking_state": row["tracking_state"],
                                    "fx": float(row["fx"]),
                                    "fy": float(row["fy"]),
                                    "cx": float(row["cx"]),
                                    "cy": float(row["cy"]),
                                    "width": int(row["width"]),
                                    "height": int(row["height"]),
                                    "jpeg_b64": jpg_b64,
                                }
                            )
                        )
                        ack = json.loads(await asyncio.wait_for(ingest_ws.recv(), timeout=5.0))
                        acks.append(ack)
                        dash_update = json.loads(await asyncio.wait_for(dash_ws.recv(), timeout=5.0))
                        dash_msgs.append(dash_update)

                    await ingest_ws.send(json.dumps({"type": "session_stop"}))
                    stop_ack = json.loads(await asyncio.wait_for(ingest_ws.recv(), timeout=3.0))
                    assert stop_ack["type"] == "stop_ack"

            return acks, dash_msgs

        acks, dash_msgs = asyncio.run(_stream())
        assert len(acks) == len(frame_rows)
        assert acks[-1]["frame_count"] == len(frame_rows)
        assert acks[-1]["corrected_pose"] is not None
        assert len(acks[-1]["visible_marker_ids"]) > 0
        assert dash_msgs[-1]["annotated_jpeg_b64"]

        with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/latest_frame.jpg", timeout=2.0) as resp:
            assert resp.status == 200
            assert resp.read(2) == b"\xff\xd8"

        # Finalize offline report
        req = urllib.request.Request(f"http://127.0.0.1:{port}/api/session/finalize", method="POST")
        with urllib.request.urlopen(req, timeout=15.0) as resp:
            finalized = json.loads(resp.read().decode("utf-8"))
        assert finalized["summary"]["frames"] == len(frame_rows)
        assert finalized["summary"]["marker_updates_accepted"] > 0
        assert finalized["summary"]["imu"]["samples"] == len(imu_rows)
        assert finalized["summary"]["arcore_tracking_rate"] == 1.0

        with urllib.request.urlopen(f"http://127.0.0.1:{port}{finalized['report_url']}", timeout=3.0) as resp:
            assert resp.status == 200
            assert "IE415 phone-laptop SLAM run" in resp.read().decode("utf-8")

        recorded_session = live_out / finalized["session_id"]
        inspected = inspect_session(recorded_session)
        assert inspected["camera_frames_in_csv"] == len(frame_rows)
        assert inspected["imu"]["samples"] == len(imu_rows)
    finally:
        server.should_exit = True
        thread.join(timeout=5.0)


def test_live_server_discovery_mode_and_http_ingest(tmp_path: Path):
    synth_dir = tmp_path / "synth"
    session_dir, _ = create_synthetic_session(synth_dir, frame_count=6)

    live_out = tmp_path / "live_discovery"
    port = _free_port()
    app = create_app(out_dir=live_out, marker_map_path=None, marker_length_m=0.20)
    config = uvicorn.Config(app, host="127.0.0.1", port=port, log_level="warning")
    server = uvicorn.Server(config)
    thread = threading.Thread(target=server.run, daemon=True)
    thread.start()

    try:
        deadline = time.time() + 10.0
        while time.time() < deadline:
            try:
                with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/status", timeout=1.0) as resp:
                    if resp.status == 200:
                        break
            except Exception:
                time.sleep(0.05)
        else:
            raise AssertionError("Live server did not start in time.")

        with (session_dir / "frames.csv").open(newline="", encoding="utf-8") as f:
            frame_rows = list(csv.DictReader(f))

        for row in frame_rows:
            jpg_b64 = base64.b64encode((session_dir / row["image_file"]).read_bytes()).decode("ascii")
            payload = json.dumps(
                {
                    "timestamp_ns": int(row["timestamp_ns"]),
                    "tx": float(row["tx"]),
                    "ty": float(row["ty"]),
                    "tz": float(row["tz"]),
                    "qx": float(row["qx"]),
                    "qy": float(row["qy"]),
                    "qz": float(row["qz"]),
                    "qw": float(row["qw"]),
                    "tracking_state": row["tracking_state"],
                    "fx": float(row["fx"]),
                    "fy": float(row["fy"]),
                    "cx": float(row["cx"]),
                    "cy": float(row["cy"]),
                    "width": int(row["width"]),
                    "height": int(row["height"]),
                    "jpeg_b64": jpg_b64,
                }
            ).encode("utf-8")
            req = urllib.request.Request(
                f"http://127.0.0.1:{port}/api/ingest/frame",
                data=payload,
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urllib.request.urlopen(req, timeout=5.0) as resp:
                ack = json.loads(resp.read().decode("utf-8"))
                assert ack["corrected_pose"] is not None

        req = urllib.request.Request(f"http://127.0.0.1:{port}/api/session/finalize", method="POST")
        with urllib.request.urlopen(req, timeout=15.0) as resp:
            finalized = json.loads(resp.read().decode("utf-8"))
        assert finalized["summary"]["frames"] == len(frame_rows)
        assert finalized["summary"]["mapped_markers"] >= 1
    finally:
        server.should_exit = True
        thread.join(timeout=5.0)
