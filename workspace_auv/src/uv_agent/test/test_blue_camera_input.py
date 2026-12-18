"""Trace the blue-phase camera grab all the way to multimodal request parts."""
import base64
from pathlib import Path
from types import SimpleNamespace
import yaml
from uv_agent import agent_node, prompts
from uv_agent.blue_drum_cycle import BlueDrumCycle


def test_blue_hover_front_and_down_are_both_model_inputs(monkeypatch):
    profile=yaml.safe_load((Path(__file__).parents[1]/'config/blue_drum_cycle_profile.yaml').read_text())
    guard=BlueDrumCycle(profile);guard.mode='blue_hover'
    frames={'front':b'\xff\xd8front\xff\xd9','down':b'\xff\xd8down\xff\xd9'}
    camera=SimpleNamespace(name='mock',snapshot=lambda camera:frames[camera])
    node=SimpleNamespace(_camera=camera,_guard=guard,_last_images={},_step=1)
    monkeypatch.setattr(agent_node,'resize_jpeg',lambda data,**kwargs:data)
    images=agent_node.AgentNode._grab_images(node)
    assert images==[frames['front'],frames['down']]
    messages=prompts.build_messages({},images=images,skill_catalog=[])
    parts=[part for message in messages if isinstance(message['content'],list)
           for part in message['content'] if part['type']=='image_url']
    assert len(parts)==2
    assert [base64.b64decode(part['image_url']['url'].split(',')[1]) for part in parts]==images


def test_ros_inputs_are_single_left_views(monkeypatch):
    profile=yaml.safe_load((Path(__file__).parents[1]/'config/blue_drum_cycle_profile.yaml').read_text())
    guard=BlueDrumCycle(profile);guard.mode='blue_hover'
    calls=[]
    def snapshot(camera):
        calls.append(camera)
        return camera.encode()
    node=SimpleNamespace(_camera=SimpleNamespace(name='ros',snapshot=snapshot),
                         _guard=guard,_last_images={},_step=1)
    monkeypatch.setattr(agent_node,'resize_jpeg',lambda data,**kwargs:data)
    assert agent_node.AgentNode._grab_images(node)==[b'front_left',b'down_left']
    assert calls==['front_left','down_left']


def test_down_image_is_attached_before_blue_phase_including_gate_exit(monkeypatch):
    profile=yaml.safe_load((Path(__file__).parents[1]/'config/blue_drum_cycle_profile.yaml').read_text())
    guard=BlueDrumCycle(profile);guard.leg.phase='verify'
    camera=SimpleNamespace(name='ros',snapshot=lambda name:name.encode())
    node=SimpleNamespace(_camera=camera,_guard=guard,_last_images={},_step=1)
    monkeypatch.setattr(agent_node,'resize_jpeg',lambda data,**kwargs:data)
    assert agent_node.AgentNode._grab_images(node)==[b'front_left',b'down_left']
