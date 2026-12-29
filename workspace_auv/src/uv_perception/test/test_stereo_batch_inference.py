"""Unit tests for stereo batch=2 inference and graceful batch=1 fallback in vision.py."""

from __future__ import annotations

import threading
from types import SimpleNamespace

import numpy as np

from uv_perception import vision as vision_mod


class _FakeArray:
    def __init__(self, vals):
        self._vals = list(vals)

    def __len__(self):
        return len(self._vals)

    def __getitem__(self, idx):
        return self._vals[idx]


class _FakeBoxRow:
    def __init__(self, vals):
        self._vals = vals

    def tolist(self):
        return list(self._vals)


class _FakeBoxes:
    def __init__(self, rows):
        # rows: list of (cls_id, conf, (x1, y1, x2, y2))
        self.cls = _FakeArray([r[0] for r in rows])
        self.conf = _FakeArray([r[1] for r in rows])
        self.xyxy = _FakeArray([_FakeBoxRow(r[2]) for r in rows])

    def __len__(self):
        return len(self.cls)


class _FakeResult:
    def __init__(self, rows):
        self.boxes = _FakeBoxes(rows)
        self.masks = None


class _FakePub:
    def get_subscription_count(self):
        return 0

    def publish(self, _msg):
        pass


class _FakeLogger:
    def __init__(self):
        self.warnings = []
        self.errors = []

    def info(self, _msg):
        pass

    def warn(self, msg):
        self.warnings.append(str(msg))

    def error(self, msg):
        self.errors.append(str(msg))


def _make_header():
    try:
        from std_msgs.msg import Header
        h = Header()
        h.stamp.sec = 10
        h.stamp.nanosec = 500
        return h
    except ImportError:
        return SimpleNamespace(stamp=SimpleNamespace(sec=10, nanosec=500))


def _make_stub_node(model, *, batch_stereo: bool = True):
    node = object.__new__(vision_mod.VisionNode)
    node._model = model
    node._inference_lock = threading.Lock()
    node._confidence = 0.22
    node._imgsz = 960
    node._batch_stereo = batch_stereo
    node._batch_fallback_logged = False
    node._red_drum_ids = {4}
    node._line_contour_min_area = 100.0
    node._line_filters = {}
    node.pub_gate_evidence = _FakePub()
    node.pub_instance_geometry = _FakePub()
    logger = _FakeLogger()
    node.get_logger = lambda: logger
    return node, logger


def test_detect_pair_runs_single_batched_call_with_cardinality_filter():
    calls = []

    class _BatchModel:
        names = {0: 'blue_drump', 4: 'red_drump'}

        def __call__(self, inp, conf, imgsz, verbose=False):
            calls.append((isinstance(inp, list), len(inp) if isinstance(inp, list) else 1, conf, imgsz, verbose))
            return [
                _FakeResult([
                    (0, 0.91, (10.0, 20.0, 110.0, 120.0)),
                ]),
                _FakeResult([
                    (4, 0.95, (1.0, 1.0, 11.0, 11.0)),
                    (4, 0.85, (2.0, 2.0, 12.0, 12.0)),
                    (4, 0.75, (3.0, 3.0, 13.0, 13.0)),
                    (4, 0.55, (4.0, 4.0, 14.0, 14.0)),
                ]),
            ]

    node, logger = _make_stub_node(_BatchModel(), batch_stereo=True)
    left = np.zeros((720, 960, 3), dtype=np.uint8)
    right = np.zeros((720, 960, 3), dtype=np.uint8)

    (det_l, _pl, _ll, _dl), (det_r, _pr, _lr, _dr) = node._detect_pair(
        _make_header(), 'front_left', left, 'front_right', right
    )

    assert calls == [(True, 2, 0.22, 960, False)]
    assert node._batch_stereo is True
    assert len(det_l.detections) == 1
    assert det_l.detections[0].class_id == 0
    assert abs(det_l.detections[0].pixel_x - 60.0) < 1e-6
    # MAX_RED_DRUMS=3 keeps top 3 red drums on right eye
    assert len(det_r.detections) == 3
    assert min(d.confidence for d in det_r.detections) >= 0.74
    assert not logger.errors


def test_detect_pair_falls_back_gracefully_on_static_batch1_engine():
    calls = []

    class _Batch1OnlyModel:
        names = {0: 'blue_drump', 4: 'red_drump'}

        def __call__(self, inp, conf, imgsz, verbose=False):
            is_list = isinstance(inp, list)
            calls.append((is_list, len(inp) if is_list else 1, imgsz))
            if is_list:
                raise RuntimeError('TensorRT static batch=1 profile mismatch')
            return [_FakeResult([(0, 0.88, (20.0, 30.0, 60.0, 70.0))])]

    node, logger = _make_stub_node(_Batch1OnlyModel(), batch_stereo=True)
    left = np.zeros((540, 960, 3), dtype=np.uint8)
    right = np.zeros((540, 960, 3), dtype=np.uint8)

    (det_l, *_), (det_r, *_) = node._detect_pair(
        _make_header(), 'down_left', left, 'down_right', right
    )

    # First call tried batch=2, failed, then fell back to two batch=1 calls
    assert calls == [(True, 2, 960), (False, 1, 960), (False, 1, 960)]
    assert node._batch_stereo is False
    assert len(logger.warnings) == 1
    assert len(det_l.detections) == 1 and len(det_r.detections) == 1

    # Second pair skips batch=2 directly
    calls.clear()
    node._detect_pair(_make_header(), 'down_left', left, 'down_right', right)
    assert calls == [(False, 1, 960), (False, 1, 960)]
    assert len(logger.warnings) == 1
