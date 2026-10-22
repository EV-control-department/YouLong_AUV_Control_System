from concurrent.futures import Future
from types import SimpleNamespace
from pathlib import Path
import xml.etree.ElementTree as ET
from uv_sim.indicator_sim import IndicatorSim


class Client:
    def __init__(self):self.calls=[]
    def service_is_ready(self):return True
    def call_async(self,request):
        f=Future();self.calls.append((request.data,f));return f


def relay():
    n=object.__new__(IndicatorSim);n.desired=0;n.applied={1:None,2:None,3:None};n.pending={}
    n._retry_after={k:0. for k in n.applied}
    n._light_clients={k:Client() for k in n.applied};n._error=''
    return n


def drain(n):
    for _ in range(20):
        futures=[v[0] for v in n.pending.values()]
        if not futures:return
        for f in futures:
            if not f.done():f.set_result(SimpleNamespace(success=True))
    raise AssertionError('relay did not settle')


def test_only_the_latest_colour_is_enabled_after_rapid_commands():
    n=relay();n._command(SimpleNamespace(data=1))
    n._command(SimpleNamespace(data=2));n._command(SimpleNamespace(data=3));drain(n)
    assert n.applied=={1:False,2:False,3:True}
    n._command(SimpleNamespace(data=0));drain(n)
    assert not any(n.applied.values())


def test_old_on_finishes_then_is_turned_off_before_new_colour_is_enabled():
    n=relay();n._pump();drain(n)
    n._command(SimpleNamespace(data=1))
    red_future=n.pending[1][0]
    n._command(SimpleNamespace(data=2))
    assert not n._light_clients[2].calls[-1][0]
    red_future.set_result(SimpleNamespace(success=True))
    assert n.pending[1] and len(n._light_clients[2].calls)==1
    drain(n)
    assert n.applied=={1:False,2:True,3:False}


def test_failed_switch_backs_off_instead_of_retrying_in_callback_loop():
    n=relay();n._pump()
    future=n.pending[1][0]
    future.set_result(SimpleNamespace(success=False))
    for color in (2,3):n.pending[color][0].set_result(SimpleNamespace(success=True))
    assert n.applied[1] is None and not n.pending
    n._pump()
    assert len(n._light_clients[1].calls)==1 and not n.pending


def test_indicator_scene_has_one_lens_and_three_ros_switches():
    scene=Path(__file__).parents[2]/'stonefish_ros2/Data/xunyun_down_clearance_indicator.scn'
    root=ET.parse(scene).getroot()
    assert len(root.findall('.//external_part[@name="IndicatorLens"]'))==1
    lights=root.findall('.//robot/light')
    assert {n.find('ros_service').get('topic') for n in lights}=={
        '/auv/indicator/red','/auv/indicator/green','/auv/indicator/yellow'}
    assert all(n.find('link').get('name')=='Vehicle' for n in lights)
    positions=[tuple(map(float,n.find('origin').get('xyz').split())) for n in lights]
    assert len(set(positions))==3  # Native light source meshes must not overlap.
