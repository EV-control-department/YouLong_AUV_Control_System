"""The observation camera must be outside the hull, with matching extrinsics."""
import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np

REPO=Path(__file__).resolve().parents[4]
DATA=REPO/'workspace_sim/src/stonefish_ros2/Data'
spec=importlib.util.spec_from_file_location('passage_bounds',REPO/'scripts/agent_e2e/validate_scene_passage.py')
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)


def test_down_clearance_variant_is_below_body_and_preserves_camera_rotation():
    old=ET.parse(DATA/'xunyun_fixed.scn').getroot()
    new=ET.parse(DATA/'xunyun_down_clearance.scn').getroot()
    _,upper=module.body_mesh_bounds(DATA)
    for name in ('down_cam_left','down_cam_right'):
        a=old.find(f'.//sensor[@name="{name}"]/origin')
        b=new.find(f'.//sensor[@name="{name}"]/origin')
        ap=np.array([float(v) for v in a.get('xyz').split()])
        bp=np.array([float(v) for v in b.get('xyz').split()])
        assert np.allclose(ap[:2],bp[:2])
        assert b.get('rpy')==a.get('rpy')
        assert bp[2]>=upper[2]+.015
        assert ap[2]<upper[2]  # regression: old lens was inside the body envelope


def test_training_scene_uses_clearance_variant_but_legacy_scene_keeps_original():
    clear=ET.parse(DATA/'sauvc_2026_finals_training_appearance_3615778749.scn').getroot()
    legacy=ET.parse(DATA/'sauvc_2026_finals.scn').getroot()
    assert clear.find('include').get('file')=='xunyun_down_clearance.scn'
    assert legacy.find('include').get('file')=='xunyun_fixed.scn'
