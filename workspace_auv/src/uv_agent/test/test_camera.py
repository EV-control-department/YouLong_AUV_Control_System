"""Unit tests for :mod:`uv_agent.camera` (mock / MJPEG / HTTP / ROS-error paths)."""

from __future__ import annotations

import importlib.util
import json
import threading
import time
from http.server import BaseHTTPRequestHandler

import pytest

import uv_agent.camera as camera_mod
from uv_agent.camera import (
    CameraSource,
    CameraUnavailableError,
    HttpSnapshotSource,
    MjpegSource,
    MockSource,
    NullSource,
    RosImageSource,
    _extract_jpeg,
    _format_url,
    make_camera,
    resize_jpeg,
)


# ---------------------------------------------------------------------------
# mock source
# ---------------------------------------------------------------------------

def test_null_source():
    source = make_camera("none")
    assert isinstance(source, NullSource)
    assert source.snapshot() is None
    assert source.snapshot("down", annotated=True) is None


def test_mock_source_without_image_returns_none():
    source = MockSource()
    assert source.snapshot("front") is None
    assert source.last_error


def test_mock_source_reads_file(tmp_path, tiny_jpeg):
    path = tmp_path / "front.jpg"
    path.write_bytes(tiny_jpeg)
    source = MockSource(str(path))
    assert source.snapshot() == tiny_jpeg
    assert source.snapshot("down") == tiny_jpeg  # a file is returned for any camera


def test_mock_source_reads_camera_from_directory(tmp_path, tiny_jpeg):
    (tmp_path / "front.jpg").write_bytes(tiny_jpeg)
    (tmp_path / "front_annotated.jpg").write_bytes(b"\xff\xd8annotated\xff\xd9")
    source = MockSource(str(tmp_path))
    assert source.snapshot("front") == tiny_jpeg
    assert source.snapshot("front", annotated=True) == b"\xff\xd8annotated\xff\xd9"


def test_mock_source_missing_file_falls_back_to_none(tmp_path):
    source = MockSource(str(tmp_path / "does_not_exist.jpg"))
    assert source.snapshot() is None


def test_mock_source_camera_paths_mapping(tiny_jpeg):
    source = MockSource(camera_paths={"front": _write_temp(tiny_jpeg, "f.jpg"),
                                      "down": _write_temp(tiny_jpeg, "d.jpg")})
    assert source.snapshot("front") == tiny_jpeg
    assert source.snapshot("down") == tiny_jpeg
    assert source.snapshot("side") is None


def _write_temp(data: bytes, name: str) -> str:
    import tempfile
    from pathlib import Path

    directory = Path(tempfile.mkdtemp())
    path = directory / name
    path.write_bytes(data)
    return str(path)


def test_mock_source_synthetic():
    source = MockSource(synthetic=True)
    data = source.snapshot("front")
    assert data is not None and data.startswith(b"\xff\xd8") and data.endswith(b"\xff\xd9")
    annotated = source.snapshot("front", annotated=True)
    assert annotated is not None and annotated.startswith(b"\xff\xd8")


# ---------------------------------------------------------------------------
# JPEG stream helpers
# ---------------------------------------------------------------------------

def test_extract_jpeg(tiny_jpeg):
    buffer = b"preamble--frame\r\n\r\n" + tiny_jpeg + b"\r\n--frame--"
    assert _extract_jpeg(buffer) == tiny_jpeg
    assert _extract_jpeg(b"no jpeg here") is None
    assert _extract_jpeg(tiny_jpeg[:-2]) is None
    # multiple frames: the first complete one is returned
    assert _extract_jpeg(tiny_jpeg + tiny_jpeg) == tiny_jpeg


def test_format_url():
    assert _format_url("http://h:1/{camera}{suffix}", "front", False) == \
        "http://h:1/front"
    assert _format_url("http://h:1/{camera}{suffix}", "down", True) == \
        "http://h:1/down_annotated"
    assert _format_url("http://h:1/plain", "front", True) == "http://h:1/plain"


# ---------------------------------------------------------------------------
# MJPEG source
# ---------------------------------------------------------------------------

def build_mjpeg_server(http_server, frames, *, pre_delay=0.0):
    state = {"paths": []}

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.0"

        def log_message(self, *args):
            pass

        def do_GET(self):
            state["paths"].append(self.path)
            self.send_response(200)
            self.send_header("Content-Type",
                             "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            try:
                if pre_delay:
                    time.sleep(pre_delay)
                for frame in frames:
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n")
                    self.wfile.write(frame)
                    self.wfile.write(b"\r\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError):
                pass

    return http_server(Handler), state


def test_mjpeg_snapshot(http_server, tiny_jpeg):
    server, state = build_mjpeg_server(http_server, [tiny_jpeg])
    source = MjpegSource(server.url + "/{camera}{suffix}", timeout_s=2.0)
    assert source.snapshot("front") == tiny_jpeg
    assert state["paths"] == ["/front"]
    assert source.snapshot("down", annotated=True) == tiny_jpeg
    assert state["paths"][-1] == "/down_annotated"


def test_mjpeg_snapshot_takes_first_complete_frame(http_server, tiny_jpeg):
    other = b"\xff\xd8second\xff\xd9"
    server, _ = build_mjpeg_server(http_server, [tiny_jpeg, other])
    source = MjpegSource(server.url + "/{camera}", timeout_s=2.0)
    assert source.snapshot("front") == tiny_jpeg


def test_mjpeg_timeout_returns_none(http_server, tiny_jpeg):
    # Server announces a frame but stalls after the SOI bytes.
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.0"

        def log_message(self, *args):
            pass

        def do_GET(self):
            self.send_response(200)
            self.send_header("Content-Type",
                             "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n\xff\xd8")
            self.wfile.flush()
            time.sleep(0.5)

    server = http_server(Handler)
    source = MjpegSource(server.url + "/{camera}", timeout_s=0.15)
    started = time.monotonic()
    assert source.snapshot("front") is None
    assert time.monotonic() - started < 0.5
    assert source.last_error


def test_mjpeg_connection_refused_returns_none():
    import socket

    sock = socket.socket()
    sock.bind(("127.0.0.1", 0))
    port = sock.getsockname()[1]
    sock.close()
    source = MjpegSource(f"http://127.0.0.1:{port}/{{camera}}", timeout_s=0.3)
    assert source.snapshot("front") is None
    assert source.last_error


# ---------------------------------------------------------------------------
# HTTP single-shot snapshot source
# ---------------------------------------------------------------------------

def test_http_snapshot_source(http_server, tiny_jpeg):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("X-Frame-Timestamp", "123.456")
            self.send_header("Content-Length", str(len(tiny_jpeg)))
            self.end_headers()
            self.wfile.write(tiny_jpeg)

    server = http_server(Handler)
    source = HttpSnapshotSource(server.url + "/snapshot/{camera}{suffix}.jpg",
                                timeout_s=2.0)
    assert source.snapshot("front") == tiny_jpeg
    assert source.last_frame_timestamp == "123.456"


def test_http_snapshot_non_jpeg_returns_none(http_server):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            body = b"<html>not an image</html>"
            self.send_response(200)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    server = http_server(Handler)
    source = HttpSnapshotSource(server.url + "/x", timeout_s=2.0)
    assert source.snapshot("front") is None
    assert source.last_error


# ---------------------------------------------------------------------------
# ROS source: optional dependency must fail with a clear message
# ---------------------------------------------------------------------------

def test_ros_source_missing_deps_clear_error(monkeypatch):
    def boom():
        raise CameraUnavailableError(
            "RosImageSource requires ROS 2 (rclpy, sensor_msgs) and cv_bridge")

    monkeypatch.setattr(camera_mod, "_import_ros_deps", boom)
    with pytest.raises(CameraUnavailableError, match="rclpy"):
        RosImageSource()
    with pytest.raises(CameraUnavailableError, match="cv_bridge"):
        make_camera("ros")


@pytest.mark.skipif(importlib.util.find_spec("rclpy") is not None,
                    reason="rclpy installed; the import-error path is unreachable")
def test_ros_import_error_message_mentions_ros():
    with pytest.raises(CameraUnavailableError) as excinfo:
        RosImageSource()
    message = str(excinfo.value)
    assert "rclpy" in message
    assert "camera:=mjpeg" in message


def test_make_camera_dispatch(http_server, tiny_jpeg, tmp_path):
    assert isinstance(make_camera("none"), NullSource)
    image = tmp_path / "front.jpg"
    image.write_bytes(tiny_jpeg)
    assert isinstance(make_camera("mock", {"path": str(image)}), MockSource)
    mjpeg = make_camera("mjpeg", {"url": "http://127.0.0.1:9/x/{camera}"})
    assert isinstance(mjpeg, MjpegSource)
    assert mjpeg.url == "http://127.0.0.1:9/x/{camera}"
    http = make_camera("http", {"snapshot_url": "http://127.0.0.1:9/s/{camera}.jpg"})
    assert isinstance(http, HttpSnapshotSource)
    with pytest.raises(ValueError):
        make_camera("usb-camera")


def test_make_camera_nested_config():
    source = make_camera("mjpeg", {"camera": {"mjpeg": {"url": "http://h/{camera}",
                                                        "timeout_s": 0.5}}})
    assert isinstance(source, MjpegSource)
    assert source.timeout_s == 0.5


def test_make_camera_env_override(monkeypatch):
    monkeypatch.setenv("AGENT_MJPEG_URL", "http://envhost:8090/{camera}")
    source = make_camera("mjpeg")
    assert source.url == "http://envhost:8090/{camera}"


# ---------------------------------------------------------------------------
# resize helper
# ---------------------------------------------------------------------------

def test_resize_jpeg_small_input_is_passthrough():
    data = b"\xff\xd8not-a-real-jpeg\xff\xd9"
    assert resize_jpeg(data, max_side_px=960) == data
    assert resize_jpeg(None) is None


def test_resize_jpeg_downscales():
    cv2 = pytest.importorskip("cv2")
    np = pytest.importorskip("numpy")
    image = np.zeros((400, 2000, 3), dtype=np.uint8)
    ok, buffer = cv2.imencode(".jpg", image)
    assert ok
    data = buffer.tobytes()

    resized = resize_jpeg(data, max_side_px=200, quality=80)
    decoded = cv2.imdecode(np.frombuffer(resized, dtype=np.uint8),
                           cv2.IMREAD_COLOR)
    assert decoded.shape[1] == 200
    assert decoded.shape[0] == 40


def test_camera_source_context_manager():
    with MockSource() as source:
        assert isinstance(source, CameraSource)
        assert source.snapshot() is None


def test_make_camera_flat_config():
    source = make_camera("mjpeg", {"url": "http://flat/{camera}",
                                   "timeout_s": 0.7})
    assert isinstance(source, MjpegSource)
    assert source.timeout_s == 0.7


def test_ros_native_sizes_match_split_yolo_input():
    from types import SimpleNamespace
    from uv_agent.camera import RosImageSource

    source = object.__new__(RosImageSource)
    source._latest = {'front': SimpleNamespace(width=1280, height=480)}
    assert source.image_sizes() == {'front': (1280, 480),
                                     'front_left': (640, 480),
                                     'front_right': (640, 480)}


def test_ros_snapshot_waits_for_requested_camera_not_other_camera():
    cv2=pytest.importorskip('cv2')
    np=pytest.importorskip('numpy')
    from types import SimpleNamespace
    source=object.__new__(RosImageSource)
    old=np.zeros((16,32,3),dtype=np.uint8)
    fresh=np.full((16,32,3),255,dtype=np.uint8)
    source._latest={'front':old};source._seq=1;source._seq_by_camera={'front':1}
    source.topics={'front':'/front','down':'/down'};source.timeout_s=.5
    source.jpeg_quality=85;source.node=object();source.last_error=''
    source._bridge=SimpleNamespace(imgmsg_to_cv2=lambda msg,desired_encoding:msg)
    calls=[]
    def spin(*args,**kwargs):
        camera='down' if not calls else 'front'
        calls.append(camera);source._store(camera,fresh)
    source._rclpy=SimpleNamespace(spin_once=spin)
    encoded=source.snapshot('front')
    assert calls==['down','front']
    decoded=cv2.imdecode(np.frombuffer(encoded,dtype=np.uint8),cv2.IMREAD_COLOR)
    assert decoded.mean()>250
