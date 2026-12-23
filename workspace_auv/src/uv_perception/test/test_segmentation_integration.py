"""Class-ID independence and actual mask consumption in the vision detection path."""
import ast
import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace
import threading

import cv2
import numpy as np
import pytest

SOURCE=Path(__file__).parents[1]/'uv_perception'
spec=importlib.util.spec_from_file_location('segmentation_geometry', SOURCE/'segmentation_geometry.py')
geometry=importlib.util.module_from_spec(spec)
spec.loader.exec_module(geometry)


class Detection:
    pass


class Publisher:
    def __init__(self, sub_count=0):
        self.messages = []
        self._sub_count = sub_count

    def publish(self, msg):
        self.messages.append(msg)

    def get_subscription_count(self):
        return self._sub_count


def detect_method(gate_evidence_fn=None):
    tree = ast.parse((SOURCE / 'vision.py').read_text())
    method = next(
        n for c in tree.body if isinstance(c, ast.ClassDef)
        for n in c.body if isinstance(n, ast.FunctionDef) and n.name == '_detect'
    )
    namespace = {
        'Detection': Detection,
        'DetectionArray': lambda: SimpleNamespace(detections=[]),
        'LineState': SimpleNamespace,
        'String': SimpleNamespace,
        'json': json,
        'np': np,
        'cv2': cv2,
        'PIPE_CONFIDENCE': .7,
        'MAX_RED_DRUMS': 3,
        'class_name': geometry.class_name,
        'instance_geometry': geometry.instance_geometry,
        'image_gate_evidence': gate_evidence_fn or (lambda *_: None),
    }
    filters = [
        n for n in tree.body
        if isinstance(n, ast.ClassDef) and n.name in ('_ScalarKalman', '_LineFilterState')
    ]
    exec(compile(ast.Module(body=filters + [method], type_ignores=[]), str(SOURCE / 'vision.py'), 'exec'), namespace)
    return namespace['_detect']


def run(class_name, confidence=.65, gate_subs=0, instance_subs=0, gate_evidence_fn=None, imgsz=512, node_conf=0.30):
    poly = np.array([[90, 30], [110, 30], [120, 170], [100, 170]], np.float32)

    class Boxes(SimpleNamespace):
        def __len__(self):
            return len(self.cls)

    boxes = Boxes(cls=np.array([3]), conf=np.array([confidence]), xyxy=np.array([[90, 30, 120, 170]]))
    result = SimpleNamespace(boxes=boxes, masks=SimpleNamespace(xy=[poly]))
    calls = []

    class Model:
        names = {3: class_name}

        def __call__(self, *a, **kw):
            calls.append(kw)
            return [result]

    node = SimpleNamespace(
        _model=Model(),
        _inference_lock=threading.Lock(),
        _confidence=node_conf,
        _imgsz=imgsz,
        _red_drum_ids=set(),
        _model_calls=calls,
        pub_gate_evidence=Publisher(sub_count=gate_subs),
        pub_instance_geometry=Publisher(sub_count=instance_subs),
        _line_contour_min_area=1,
        _line_filters={},
        _line_filter_process_noise=1.,
        _line_filter_measurement_noise=3.,
        get_logger=lambda: SimpleNamespace(error=lambda e: pytest.fail(e)),
    )
    header = SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=0))
    return detect_method(gate_evidence_fn=gate_evidence_fn)(
        node, header, 'front_left', np.zeros((200, 240, 3), np.uint8)
    ), node


def test_red_gate_class_three_uses_mask_without_pipe_threshold_or_line_state():
    (detections,polygons,line,debug),node=run('gate_red_stick', instance_subs=1)
    assert len(detections.detections)==1
    assert len(polygons)==1 and polygons[0] is not None
    assert not line.detected
    assert debug['instances'][0]['bearing_source']=='mask_centerline'
    assert json.loads(node.pub_instance_geometry.messages[0].data)['instances'][0]['class']=='gate_red_stick'


def test_actual_pipe_keeps_semantic_confidence_threshold():
    (detections,polygons,line,_),_=run('pipe')
    assert not detections.detections and not polygons and not line.detected


def test_real_pipe_segmentation_still_produces_line_state():
    (detections,polygons,line,_),_=run('pipe',confidence=.9)
    assert len(detections.detections)==1 and len(polygons)==1
    assert line.detected and line.area_ratio>0


def test_drum_mask_retains_existing_bearing_definition():
    result=geometry.instance_geometry([[20,20],[80,20],[80,80],[20,80]],'blue_drump',(100,100,3),[20,20,80,80])
    assert result['pixel']==[50,50] and result['bearing_source']=='box_center'
    assert result['area_pixels']>3000 and not result['truncated']


def test_invalid_mask_cannot_generate_geometry():
    assert geometry.instance_geometry([[1,2],[3,4]],'blue_stick',(100,100,3),[0,0,5,5]) is None
    assert geometry.instance_geometry([[0,0],[float('nan'),1],[1,2]],'blue_stick',(100,100,3),[0,0,5,5]) is None


def test_detect_forwards_confidence_and_imgsz_and_lazy_gate_evidence():
    gate_calls = []

    def fake_gate(img, items):
        gate_calls.append(items)
        return {'source': 'test'}

    _, node_no_sub = run('gate_red_stick', gate_subs=0, gate_evidence_fn=fake_gate, imgsz=512, node_conf=0.30)
    assert node_no_sub._model_calls == [{'conf': 0.30, 'imgsz': 512, 'verbose': False}]
    assert gate_calls == []
    assert node_no_sub.pub_gate_evidence.messages == []

    _, node_with_sub = run('gate_red_stick', gate_subs=1, gate_evidence_fn=fake_gate, imgsz=640, node_conf=0.35)
    assert node_with_sub._model_calls == [{'conf': 0.35, 'imgsz': 640, 'verbose': False}]
    assert len(gate_calls) == 1
    assert len(node_with_sub.pub_gate_evidence.messages) == 1


def test_resolve_model_imgsz_and_drum_aliases():
    tree = ast.parse((SOURCE / 'vision.py').read_text())
    fn = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == '_resolve_model_imgsz')
    ns = {'DEFAULT_IMGSZ': 640}
    exec(compile(ast.Module(body=[fn], type_ignores=[]), str(SOURCE / 'vision.py'), 'exec'), ns)
    resolve = ns['_resolve_model_imgsz']

    assert resolve(SimpleNamespace(ckpt={'train_args': {'imgsz': 512}}), 0) == 512
    assert resolve(SimpleNamespace(ckpt={'train_args': {'imgsz': [512, 384]}}), 0) == 512
    assert resolve(SimpleNamespace(ckpt={}, overrides={'imgsz': 480}), 0) == 480
    assert resolve(SimpleNamespace(ckpt={'train_args': {'imgsz': 512}}), 640) == 640
    assert resolve(SimpleNamespace(ckpt={}, overrides={}), 0) == 640

    # Check drum alias sets exist and cover both spellings in vision.py and position.py
    vision_tree = ast.parse((SOURCE / 'vision.py').read_text())
    vision_ns = {}
    for node in vision_tree.body:
        if isinstance(node, ast.Assign) and any(
            isinstance(t, ast.Name) and t.id == 'RED_DRUM_NAMES' for t in node.targets
        ):
            exec(compile(ast.Module(body=[node], type_ignores=[]), 'vision.py', 'exec'), vision_ns)
    assert {'red_drump', 'red_drum'} <= vision_ns['RED_DRUM_NAMES']

    pos_tree = ast.parse((SOURCE / 'position.py').read_text())
    pos_ns = {}
    for node in pos_tree.body:
        if isinstance(node, ast.Assign) and any(
            isinstance(t, ast.Name) and t.id in ('RED_DRUM_NAMES', 'BLUE_DRUM_NAMES') for t in node.targets
        ):
            exec(compile(ast.Module(body=[node], type_ignores=[]), 'position.py', 'exec'), pos_ns)
    assert {'red_drump', 'red_drum'} <= pos_ns['RED_DRUM_NAMES']
    assert {'blue_drump', 'blue_drum'} <= pos_ns['BLUE_DRUM_NAMES']
