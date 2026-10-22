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
    def __init__(self):self.messages=[]
    def publish(self,msg):self.messages.append(msg)


def detect_method():
    tree=ast.parse((SOURCE/'vision.py').read_text())
    method=next(n for c in tree.body if isinstance(c,ast.ClassDef)
                for n in c.body if isinstance(n,ast.FunctionDef) and n.name=='_detect')
    namespace={'Detection':Detection,'DetectionArray':lambda:SimpleNamespace(detections=[]),
               'LineState':SimpleNamespace,'String':SimpleNamespace,'json':json,'np':np,'cv2':cv2,
               'PIPE_CONFIDENCE':.7,'MAX_RED_DRUMS':3,'class_name':geometry.class_name,
               'instance_geometry':geometry.instance_geometry,'image_gate_evidence':lambda *_:None}
    filters=[n for n in tree.body if isinstance(n,ast.ClassDef) and n.name in ('_ScalarKalman','_LineFilterState')]
    exec(compile(ast.Module(body=filters+[method],type_ignores=[]),str(SOURCE/'vision.py'),'exec'),namespace)
    return namespace['_detect']


def run(class_name, confidence=.65):
    poly=np.array([[90,30],[110,30],[120,170],[100,170]],np.float32)
    class Boxes(SimpleNamespace):
        def __len__(self):return len(self.cls)
    boxes=Boxes(cls=np.array([3]),conf=np.array([confidence]),xyxy=np.array([[90,30,120,170]]))
    result=SimpleNamespace(boxes=boxes,masks=SimpleNamespace(xy=[poly]))
    class Model:
        names={3:class_name}
        def __call__(self,*a,**kw):return [result]
    node=SimpleNamespace(_model=Model(),_inference_lock=threading.Lock(),_confidence=.55,
                         _red_drum_ids=set(),pub_gate_evidence=Publisher(),pub_instance_geometry=Publisher(),
                         _line_contour_min_area=1,_line_filters={},_line_filter_process_noise=1.,
                         _line_filter_measurement_noise=3.,get_logger=lambda:SimpleNamespace(error=lambda e:pytest.fail(e)))
    header=SimpleNamespace(stamp=SimpleNamespace(sec=1,nanosec=0))
    return detect_method()(node,header,'front_left',np.zeros((200,240,3),np.uint8)),node


def test_red_gate_class_three_uses_mask_without_pipe_threshold_or_line_state():
    (detections,polygons,line,debug),node=run('gate_red_stick')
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
