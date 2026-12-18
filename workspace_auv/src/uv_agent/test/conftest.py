"""Test bootstrap for the uv_agent core modules (no ROS, no network).

Adds ``workspace_auv/src/uv_agent`` to ``sys.path`` so tests import the package
straight from the source tree (the ament install layout is not needed) and
provides small shared fixtures: a tiny valid JPEG and a threaded ``http.server``
factory used by the backend/camera tests.
"""

from __future__ import annotations

import sys
import threading
from http.server import ThreadingHTTPServer
from pathlib import Path

import pytest

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))


class HttpServerHandle:
    """A ``ThreadingHTTPServer`` running in a daemon thread on 127.0.0.1:0."""

    def __init__(self, handler_class):
        self.server = ThreadingHTTPServer(("127.0.0.1", 0), handler_class)
        self.thread = threading.Thread(target=self.server.serve_forever,
                                       kwargs={"poll_interval": 0.02}, daemon=True)
        self.thread.start()

    @property
    def port(self) -> int:
        return self.server.server_address[1]

    @property
    def url(self) -> str:
        return f"http://127.0.0.1:{self.port}"

    def close(self) -> None:
        try:
            self.server.shutdown()
        finally:
            self.server.server_close()
            self.thread.join(timeout=2.0)


@pytest.fixture
def http_server():
    """Factory: ``http_server(HandlerClass) -> HttpServerHandle`` (auto-closed)."""
    handles = []

    def factory(handler_class):
        handle = HttpServerHandle(handler_class)
        handles.append(handle)
        return handle

    yield factory
    for handle in handles:
        handle.close()


@pytest.fixture
def tiny_jpeg() -> bytes:
    from uv_agent.camera import _TINY_JPEG

    assert _TINY_JPEG.startswith(b"\xff\xd8")
    assert _TINY_JPEG.endswith(b"\xff\xd9")
    return _TINY_JPEG
