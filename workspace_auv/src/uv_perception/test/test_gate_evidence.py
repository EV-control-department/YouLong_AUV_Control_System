"""Gate identity regressions: pixels and structure, not a class-name shortcut."""
import importlib.util
from pathlib import Path
import cv2
import numpy as np

spec = importlib.util.spec_from_file_location('gate_evidence',
    Path(__file__).parents[1]/'uv_perception/gate_evidence.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def scene(bands=True):
    image = np.full((360, 480, 3), (110, 80, 15), np.uint8)
    cv2.rectangle(image, (134, 72), (153, 288), (45, 35, 80), -1)
    cv2.rectangle(image, (326, 72), (345, 288), (80, 130, 30), -1)
    if bands:
        for y in (110, 164, 218):
            cv2.rectangle(image, (326, y), (345, y+15), (25, 25, 20), -1)
    return image


def detections():
    return [{'class': 'gate_red_stick', 'conf': .9, 'bbox': [.28, .2, .32, .8]},
            {'class': 'yellow_stick', 'conf': .9, 'bbox': [.68, .2, .72, .8]}]


def test_mislabeled_green_banded_post_forms_pair_without_relabeling_yolo():
    ds=detections()
    result=module.image_gate_evidence(scene(), ds)
    assert result and result['dark_bands'] == 3
    assert abs(result['center_error']) < .02
    assert ds[1]['class'] == 'yellow_stick'


def test_completely_missed_green_label_can_use_pixel_proposal():
    result=module.image_gate_evidence(scene(), detections()[:1])
    assert result and result['green_detector_class'] == 'image_green_banded_post'


def test_bare_green_or_yellow_flare_is_not_a_gate_post():
    assert module.image_gate_evidence(scene(bands=False), detections()) is None
    image=scene()
    image[72:289,326:346]=(30,160,180)  # genuinely yellow, even with dark bands
    for y in (110,164,218):image[y:y+16,326:346]=(25,25,20)
    assert module.image_gate_evidence(image,detections()) is None


def test_no_red_anchor_and_wrong_height_do_not_establish_pair():
    assert module.image_gate_evidence(scene(),detections()[1:]) is None
    ds=detections();ds[0]['bbox']=[.28,.4,.32,.8]
    assert module.image_gate_evidence(scene(),ds) is None


def test_left_green_post_does_not_establish_correct_approach():
    image=cv2.flip(scene(),1)
    ds=[{'class':'gate_red_stick','conf':.9,'bbox':[.68,.2,.72,.8]}]
    assert module.image_gate_evidence(image,ds) is None
