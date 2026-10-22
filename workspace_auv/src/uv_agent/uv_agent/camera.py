"""Unified camera sources for the AUV agent (pure Python; ROS optional).

Plan §7.1 freezes three sources behind one interface::

    snapshot(camera="front", annotated=False, timeout=None) -> bytes | None

* :class:`MjpegSource` — recommended unified path; reads the latest JPEG frame
  from the ``vision`` node's MJPEG server (multipart stream) with a hard timeout.
* :class:`HttpSnapshotSource` — preferred when available: single-shot
  ``/snapshot/{camera}.jpg`` GET (avoids MJPEG old-frame/buffering issues, §7.2).
* :class:`MockSource` — no-GPU development: reads a local image / generates a
  synthetic JPEG / returns ``None`` when no image is available.
* :class:`RosImageSource` — sim-only debug source (subscribes to stitched camera
  topics); raises :class:`CameraUnavailableError` with a clear message when
  ``rclpy``/``cv_bridge`` are missing.

``make_camera(name, cfg=None)`` builds one by name (``"mock" | "mjpeg" | "ros" |
"http" | "none"``).  Failure to grab a frame never raises — it returns ``None``
and records ``last_error`` so the observation can mark ``camera_ok=false`` and
the agent can still decide from structured state (plan §7.1).
"""

from __future__ import annotations

import base64
import logging
import os
import socket
import time
import urllib.error
import urllib.request
from typing import Any, Mapping, Optional

__all__ = [
    "CameraSource",
    "CameraError",
    "CameraUnavailableError",
    "NullSource",
    "MockSource",
    "MjpegSource",
    "HttpSnapshotSource",
    "RosImageSource",
    "make_camera",
    "resize_jpeg",
    "AGENT_MJPEG_URL_ENV",
]

log = logging.getLogger(__name__)

AGENT_MJPEG_URL_ENV = "AGENT_MJPEG_URL"
DEFAULT_MJPEG_URL = "http://127.0.0.1:8090/{camera}{suffix}"
DEFAULT_SNAPSHOT_URL = "http://127.0.0.1:8090/snapshot/{camera}{suffix}.jpg"
DEFAULT_TIMEOUT_S = 1.0
DEFAULT_MAX_BYTES = 8 * 1024 * 1024

#: 8x8 white JPEG fallback used by ``MockSource(synthetic=True)`` when OpenCV is
#: unavailable (camera.py must not hard-depend on cv2).
_TINY_JPEG = base64.b64decode(
    "/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDABALDA4MChAODQ4SERATGCgaGBYWGDEjJR0oOjM9PDkz"
    "ODdASFxOQERXRTc4UG1RV19iZ2hnPk1xeXBkeFxlZ2P/2wBDARESEhgVGC8aGi9jQjhCY2NjY2Nj"
    "Y2NjY2NjY2NjY2NjY2NjY2NjY2NjY2NjY2NjY2NjY2NjY2NjY2NjY2NjY2P/wAARCAAIAAgDASIA"
    "AhEBAxEB/8QAHwAAAQUBAQEBAQEAAAAAAAAAAAECAwQFBgcICQoL/8QAtRAAAgEDAwIEAwUFBAQA"
    "AAF9AQIDAAQRBRIhMUEGE1FhByJxFDKBkaEII0KxwRVS0fAkM2JyggkKFhcYGRolJicoKSo0NTY3"
    "ODk6Q0RFRkdISUpTVFVWV1hZWmNkZWZnaGlqc3R1dnd4eXqDhIWGh4iJipKTlJWWl5iZmqKjpKWm"
    "p6ipqrKztLW2t7i5usLDxMXGx8jJytLT1NXW19jZ2uHi4+Tl5ufo6erx8vP09fb3+Pn6/8QAHwEA"
    "AwEBAQEBAQEBAQAAAAAAAAECAwQFBgcICQoL/8QAtREAAgECBAQDBAcFBAQAAQJ3AAECAxEEBSEx"
    "BhJBUQdhcRMiMoEIFEKRobHBCSMzUvAVYnLRChYkNOEl8RcYGRomJygpKjU2Nzg5OkNERUZHSElK"
    "U1RVVldYWVpjZGVmZ2hpanN0dXZ3eHl6goOEhYaHiImKkpOUlZaXmJmaoqOkpaanqKmqsrO0tba3"
    "uLm6wsPExcbHyMnK0tPU1dbX2Nna4uPk5ebn6Onq8vP09fb3+Pn6/9oADAMBAAIRAxEAPwD0Ciii"
    "gD//2Q=="
)


class CameraError(RuntimeError):
    """Base camera error."""


class CameraUnavailableError(CameraError):
    """The requested camera source cannot be constructed (missing ROS/cv_bridge...)."""


# ---------------------------------------------------------------------------
# Base
# ---------------------------------------------------------------------------

class CameraSource:
    """One image source; ``snapshot`` returns JPEG bytes or ``None``."""

    name = "base"

    def snapshot(self, camera: str = "front", annotated: bool = False,
                 timeout: Optional[float] = None) -> Optional[bytes]:  # pragma: no cover
        raise NotImplementedError

    def close(self) -> None:
        pass

    def __enter__(self) -> "CameraSource":
        return self

    def __exit__(self, *exc_info) -> None:
        self.close()

    def __repr__(self) -> str:  # pragma: no cover - debug helper
        return f"<{type(self).__name__} name={self.name!r}>"


class NullSource(CameraSource):
    """Always ``None`` (camera disabled / ``camera:=none``)."""

    name = "none"

    def snapshot(self, camera: str = "front", annotated: bool = False,
                 timeout: Optional[float] = None) -> Optional[bytes]:
        return None


# ---------------------------------------------------------------------------
# Mock source (no camera / GPU)
# ---------------------------------------------------------------------------

class MockSource(CameraSource):
    """Local-image / synthetic source for no-GPU development.

    * ``path`` file: return that file's bytes for every camera.
    * ``path`` directory: look for ``<camera>[_annotated].jpg`` (then any ``*.jpg``).
    * ``camera_paths``: explicit ``camera -> path`` mapping.
    * ``synthetic=True``: generate a JPEG (cv2 if available, tiny constant otherwise).
    * otherwise: ``None`` ("no image"), which is a valid observation state.
    """

    name = "mock"

    def __init__(self, path: Any = None, *, camera_paths: Optional[Mapping] = None,
                 synthetic: bool = False):
        self.path = path
        self.camera_paths = dict(camera_paths or {})
        self.synthetic = bool(synthetic)
        self._synthetic_cache: dict = {}
        self.last_error = ""

    def _resolve_file(self, camera: str, annotated: bool) -> Optional[str]:
        if self.camera_paths:
            key = f"{camera}_annotated" if annotated else camera
            value = self.camera_paths.get(key) or self.camera_paths.get(camera)
            return str(value) if value else None
        if not self.path:
            return None
        path = str(self.path)
        if os.path.isdir(path):
            names = [f"{camera}_annotated.jpg"] if annotated else []
            names += [f"{camera}.jpg", f"{camera}.jpeg", f"{camera}.png",
                      f"{camera}_annotated.jpg"]
            for name in names:
                candidate = os.path.join(path, name)
                if os.path.isfile(candidate):
                    return candidate
            try:
                for name in sorted(os.listdir(path)):
                    if name.lower().endswith((".jpg", ".jpeg", ".png")):
                        return os.path.join(path, name)
            except OSError:
                return None
            return None
        if os.path.isfile(path):
            return path
        return None

    def _synthetic_jpeg(self, camera: str, annotated: bool) -> bytes:
        key = (camera, bool(annotated))
        if key in self._synthetic_cache:
            return self._synthetic_cache[key]
        data = _TINY_JPEG
        try:  # optional dependency, same as the perception stack
            import cv2
            import numpy as np

            height, width = 240, 320
            image = np.zeros((height, width, 3), dtype=np.uint8)
            image[:, :, 0] = np.linspace(40, 200, width, dtype=np.uint8)[None, :]
            image[:, :, 1] = np.linspace(200, 40, height, dtype=np.uint8)[:, None]
            cv2.putText(image, f"{camera}{' annotated' if annotated else ''}",
                        (10, height // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                        (255, 255, 255), 2, cv2.LINE_AA)
            if annotated:
                cv2.rectangle(image, (100, 60), (220, 180), (0, 255, 0), 2)
            ok, buffer = cv2.imencode(".jpg", image,
                                      [int(cv2.IMWRITE_JPEG_QUALITY), 85])
            if ok:
                data = buffer.tobytes()
        except Exception:  # noqa: BLE001 - fall back to the tiny constant
            data = _TINY_JPEG
        self._synthetic_cache[key] = data
        return data

    def snapshot(self, camera: str = "front", annotated: bool = False,
                 timeout: Optional[float] = None) -> Optional[bytes]:
        candidate = self._resolve_file(camera, annotated)
        if candidate is not None:
            try:
                with open(candidate, "rb") as handle:
                    data = handle.read()
                if data:
                    return data
            except OSError as exc:
                self.last_error = f"{candidate}: {exc}"
                log.debug("MockSource read failed: %s", self.last_error)
        if self.synthetic:
            return self._synthetic_jpeg(camera, annotated)
        self.last_error = self.last_error or "no image configured"
        return None


# ---------------------------------------------------------------------------
# MJPEG source
# ---------------------------------------------------------------------------

def _extract_jpeg(buffer: bytes) -> Optional[bytes]:
    """Return the first complete JPEG frame (SOI..EOI) inside ``buffer``."""
    start = buffer.find(b"\xff\xd8")
    if start < 0:
        return None
    end = buffer.find(b"\xff\xd9", start + 2)
    if end < 0:
        return None
    return buffer[start:end + 2]


def _format_url(template: str, camera: str, annotated: bool) -> str:
    suffix = "_annotated" if annotated else ""
    try:
        return template.format(camera=camera, suffix=suffix,
                               annotated="annotated" if annotated else "")
    except (KeyError, IndexError, ValueError):
        return template


class MjpegSource(CameraSource):
    """Read the latest frame from an MJPEG multipart stream over HTTP.

    A fresh connection is opened per snapshot: that is exactly the "give me the
    current frame" semantics the agent needs (§5.2) and avoids a stuck long-lived
    stream.  The stream is scanned incrementally for a complete JPEG (SOI..EOI);
    the call returns ``None`` on timeout / disconnect / server error, never raises.
    """

    name = "mjpeg"

    def __init__(self, url: str = DEFAULT_MJPEG_URL, *,
                 timeout_s: float = DEFAULT_TIMEOUT_S,
                 max_bytes: int = DEFAULT_MAX_BYTES):
        self.url = url
        self.timeout_s = float(timeout_s)
        self.max_bytes = int(max_bytes)
        self.last_error = ""

    def _url(self, camera: str, annotated: bool) -> str:
        return _format_url(self.url, camera, annotated)

    def _read_frame(self, url: str, timeout: float) -> Optional[bytes]:
        request = urllib.request.Request(
            url, headers={"User-Agent": "uv_agent-camera/0.1",
                          "Accept": "multipart/x-mixed-replace, image/jpeg"})
        deadline = time.monotonic() + max(0.05, timeout)
        buffer = bytearray()
        with urllib.request.urlopen(request, timeout=max(0.05, timeout)) as response:
            while time.monotonic() <= deadline:
                chunk = response.read(8192)
                if not chunk:
                    break
                buffer.extend(chunk)
                if len(buffer) > self.max_bytes:
                    self.last_error = f"frame exceeds {self.max_bytes} bytes"
                    return None
                frame = _extract_jpeg(bytes(buffer))
                if frame is not None:
                    return frame
        return _extract_jpeg(bytes(buffer))

    def snapshot(self, camera: str = "front", annotated: bool = False,
                 timeout: Optional[float] = None) -> Optional[bytes]:
        effective_timeout = float(timeout if timeout is not None else self.timeout_s)
        url = self._url(camera, annotated)
        try:
            frame = self._read_frame(url, effective_timeout)
        except (urllib.error.URLError, urllib.error.HTTPError, socket.timeout,
                TimeoutError, ConnectionError, OSError, ValueError) as exc:
            self.last_error = f"{url}: {type(exc).__name__}: {exc}"
            log.debug("MjpegSource snapshot failed: %s", self.last_error)
            return None
        if frame is None:
            self.last_error = self.last_error or f"{url}: no JPEG frame in stream"
            log.debug("MjpegSource snapshot empty: %s", self.last_error)
        return frame


# ---------------------------------------------------------------------------
# Single-shot HTTP snapshot source (preferred when vision exposes it, §7.2)
# ---------------------------------------------------------------------------

class HttpSnapshotSource(CameraSource):
    """GET a single JPEG from ``/snapshot/{camera}.jpg`` (timeout-bounded)."""

    name = "http"

    def __init__(self, url: str = DEFAULT_SNAPSHOT_URL, *,
                 timeout_s: float = DEFAULT_TIMEOUT_S,
                 max_bytes: int = 4 * 1024 * 1024):
        self.url = url
        self.timeout_s = float(timeout_s)
        self.max_bytes = int(max_bytes)
        self.last_error = ""
        self.last_frame_timestamp: Optional[str] = None

    def snapshot(self, camera: str = "front", annotated: bool = False,
                 timeout: Optional[float] = None) -> Optional[bytes]:
        url = _format_url(self.url, camera, annotated)
        effective_timeout = float(timeout if timeout is not None else self.timeout_s)
        request = urllib.request.Request(
            url, headers={"User-Agent": "uv_agent-camera/0.1",
                          "Accept": "image/jpeg"})
        try:
            with urllib.request.urlopen(request, timeout=max(0.05, effective_timeout)) as resp:
                data = resp.read(self.max_bytes + 1)
                self.last_frame_timestamp = resp.headers.get("X-Frame-Timestamp")
        except (urllib.error.URLError, urllib.error.HTTPError, socket.timeout,
                TimeoutError, ConnectionError, OSError, ValueError) as exc:
            self.last_error = f"{url}: {type(exc).__name__}: {exc}"
            log.debug("HttpSnapshotSource snapshot failed: %s", self.last_error)
            return None
        if len(data) > self.max_bytes:
            self.last_error = f"frame exceeds {self.max_bytes} bytes"
            return None
        if not data.startswith(b"\xff\xd8"):
            self.last_error = "response is not a JPEG"
            return None
        return data


# ---------------------------------------------------------------------------
# ROS image source (optional; sim/debug only)
# ---------------------------------------------------------------------------

def _import_ros_deps():
    """Import rclpy/sensor_msgs/cv_bridge lazily with a clear error message."""
    try:
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import Image
        from cv_bridge import CvBridge
    except ImportError as exc:  # pragma: no cover - depends on environment
        raise CameraUnavailableError(
            "RosImageSource requires ROS 2 (rclpy, sensor_msgs) and cv_bridge "
            "(ros-${ROS_DISTRO}-cv-bridge). Use camera:=mjpeg or camera:=mock on "
            f"a machine without ROS. Original import error: {exc}") from exc
    return rclpy, Node, Image, CvBridge


class RosImageSource(CameraSource):
    """Subscribe to the stitched camera topics (slow; debug/comparison only).

    Default topics: ``/auv/front_cam/stitched`` and ``/auv/down_cam/stitched``.
    ``camera="front_left"`` / ``"front_right"`` (same for ``down``) splits the
    stitched frame at ``w // 2`` (plan §7.1) — this is a debug convenience only.

    Requires ``rclpy``, ``sensor_msgs`` and ``cv_bridge``; constructing the source
    without them raises :class:`CameraUnavailableError` with instructions.
    """

    name = "ros"

    DEFAULT_TOPICS = {
        "front": "/auv/front_cam/stitched",
        "down": "/auv/down_cam/stitched",
    }

    def __init__(self, node: Any = None, *,
                 topics: Optional[Mapping[str, str]] = None,
                 timeout_s: float = DEFAULT_TIMEOUT_S,
                 jpeg_quality: int = 85):
        self._rclpy, self._Node, self._Image, self._CvBridge = _import_ros_deps()
        self.timeout_s = float(timeout_s)
        self.jpeg_quality = int(jpeg_quality)
        self.topics = dict(self.DEFAULT_TOPICS)
        if topics:
            self.topics.update({str(k): str(v) for k, v in topics.items()})
        self._owns_node = False
        self._owns_context = False
        if node is None:
            if not self._rclpy.ok():
                self._rclpy.init(args=None)
                self._owns_context = True
            node = self._Node("uv_agent_ros_camera")
            self._owns_node = True
        self.node = node
        self._bridge = self._CvBridge()
        self._latest: dict = {}
        self._seq = 0
        self._seq_by_camera = {}
        self._last_returned_seq = -1
        self._subscriptions = []
        for name, topic in self.topics.items():
            self._subscriptions.append(
                self.node.create_subscription(
                    self._Image, topic,
                    lambda msg, key=name: self._store(key, msg), 10))
        self.last_error = ""

    def _store(self, key: str, msg: Any) -> None:
        self._latest[key] = msg
        self._seq += 1
        self._seq_by_camera[key] = self._seq_by_camera.get(key, 0) + 1

    @staticmethod
    def _split_name(camera: str) -> tuple:
        camera = camera or "front"
        for base in ("front", "down"):
            if camera == base or camera.startswith(base + "_"):
                side = camera[len(base) + 1:] or ""
                return base, side
        return camera, ""

    def image_sizes(self) -> dict:
        """Native image sizes used by YOLO (before prompt JPEG resizing)."""
        sizes = {}
        for camera, msg in self._latest.items():
            width, height = int(msg.width), int(msg.height)
            sizes[camera] = (width, height)
            sizes[camera + '_left'] = (width // 2, height)
            sizes[camera + '_right'] = (width // 2, height)
        return sizes

    def snapshot(self, camera: str = "front", annotated: bool = False,
                 timeout: Optional[float] = None) -> Optional[bytes]:
        base, side = self._split_name(camera)
        if base not in self._latest and base not in self.topics:
            self.last_error = f"unknown camera {camera!r}; topics={sorted(self.topics)}"
            return None
        deadline = time.monotonic() + max(0.0, float(
            timeout if timeout is not None else self.timeout_s))
        start_seq = self._seq_by_camera.get(base, 0)
        message = self._latest.get(base)
        while message is None or self._seq_by_camera.get(base, 0) == start_seq:
            if time.monotonic() > deadline:
                self.last_error = f"no frame on {self.topics.get(base)!r} within timeout"
                return None
            self._rclpy.spin_once(self.node, timeout_sec=0.02)
            message = self._latest.get(base)
        try:
            import cv2
            import numpy as np

            image = self._bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
            if side in ("left", "right"):
                width = image.shape[1]
                half = width // 2
                image = image[:, :half] if side == "left" else image[:, half:]
                image = np.ascontiguousarray(image)
            ok, buffer = cv2.imencode(".jpg", image,
                                      [int(cv2.IMWRITE_JPEG_QUALITY),
                                       self.jpeg_quality])
            if not ok:
                self.last_error = "cv2.imencode failed"
                return None
            return buffer.tobytes()
        except Exception as exc:  # noqa: BLE001 - never raise into the agent loop
            self.last_error = f"{type(exc).__name__}: {exc}"
            log.warning("RosImageSource conversion failed: %s", self.last_error)
            return None

    def close(self) -> None:
        for subscription in self._subscriptions:
            try:
                self.node.destroy_subscription(subscription)
            except Exception:  # noqa: BLE001
                pass
        self._subscriptions = []
        if self._owns_node:
            try:
                self.node.destroy_node()
            except Exception:  # noqa: BLE001
                pass
        if self._owns_context:
            try:
                self._rclpy.try_shutdown()
            except Exception:  # noqa: BLE001
                pass


# ---------------------------------------------------------------------------
# JPEG downscale helper (Agent-side resize once: plan §7.1/§7.2)
# ---------------------------------------------------------------------------

def resize_jpeg(data: Optional[bytes], max_side_px: int = 960,
                quality: int = 85) -> Optional[bytes]:
    """Downscale a JPEG so its long side is ≤ ``max_side_px`` (no-op if small).

    Returns the input unchanged when OpenCV is unavailable or decoding fails —
    the caller may always prepend the original bytes to the VLM.  Never raises.
    """
    if not data:
        return data
    try:
        import cv2
        import numpy as np

        image = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            return data
        height, width = image.shape[:2]
        longest = max(height, width)
        if longest <= int(max_side_px):
            return data
        scale = float(max_side_px) / float(longest)
        resized = cv2.resize(image, (max(1, int(width * scale)),
                                     max(1, int(height * scale))),
                             interpolation=cv2.INTER_AREA)
        ok, buffer = cv2.imencode(".jpg", resized,
                                  [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
        return buffer.tobytes() if ok else data
    except Exception:  # noqa: BLE001
        return data


# ---------------------------------------------------------------------------
# Factory
# ---------------------------------------------------------------------------

def _camera_config(cfg: Any) -> dict:
    if not isinstance(cfg, Mapping):
        return {}
    nested = cfg.get("camera")
    if isinstance(nested, Mapping):
        merged = dict(nested)
        return merged
    return dict(cfg)


def _section(config: Mapping, kind: str) -> dict:
    section = config.get(kind)
    if isinstance(section, Mapping):
        return dict(section)
    return {}


def make_camera(name: str = "none", cfg: Optional[Mapping[str, Any]] = None) -> CameraSource:
    """Build a camera source by name.

    ``name`` is one of ``"mock" | "mjpeg" | "http" | "ros" | "none"``.
    ``cfg`` accepts the agent/camera YAML mapping, optionally with nested
    ``camera`` / ``mjpeg`` / ``mock`` sections.
    """
    config = _camera_config(cfg)
    kind = (name or "none").strip().lower()
    if kind in ("", "null", "none"):
        return NullSource()
    if kind == "mock":
        section = _section(config, "mock")
        path = section.get("path", config.get("path", config.get("mock_path")))
        synthetic = section.get("synthetic", config.get("synthetic", False))
        camera_paths = section.get("camera_paths", config.get("camera_paths"))
        return MockSource(path, camera_paths=camera_paths, synthetic=bool(synthetic))
    if kind == "mjpeg":
        section = _section(config, "mjpeg")
        url = (section.get("url") or section.get("url_template")
               or config.get("url") or config.get("mjpeg_url")
               or os.environ.get(AGENT_MJPEG_URL_ENV) or DEFAULT_MJPEG_URL)
        timeout_s = section.get("timeout_s", config.get("timeout_s", DEFAULT_TIMEOUT_S))
        return MjpegSource(str(url), timeout_s=float(timeout_s))
    if kind == "http":
        section = _section(config, "http")
        url = (section.get("url") or config.get("snapshot_url")
               or os.environ.get("AGENT_SNAPSHOT_URL") or DEFAULT_SNAPSHOT_URL)
        timeout_s = section.get("timeout_s", config.get("timeout_s", DEFAULT_TIMEOUT_S))
        return HttpSnapshotSource(str(url), timeout_s=float(timeout_s))
    if kind == "ros":
        section = _section(config, "ros")
        topics = section.get("topics") or config.get("topics")
        node = section.get("node") or config.get("node")
        timeout_s = section.get("timeout_s", config.get("timeout_s", DEFAULT_TIMEOUT_S))
        return RosImageSource(node=node, topics=topics, timeout_s=float(timeout_s))
    raise ValueError(
        f"unknown camera source {name!r}; expected mock|mjpeg|http|ros|none")
