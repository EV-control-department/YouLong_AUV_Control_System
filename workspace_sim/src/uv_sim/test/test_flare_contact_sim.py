from collections import deque
from types import SimpleNamespace
import xml.etree.ElementTree as ET
from pathlib import Path
from uv_sim.flare_contact_sim import FlareContactSim


def test_real_force_only_debounce_and_no_truth_coordinates(monkeypatch):
    clock=[100.]
    monkeypatch.setattr('uv_sim.flare_contact_sim.time.time',lambda:clock[0])
    n=object.__new__(FlareContactSim)
    n.session='trial';n.events=deque(maxlen=128);n.last={};n.count=0;n.publish=lambda:None
    def marker(force):
        return SimpleNamespace(action=0,points=[SimpleNamespace(x=0,y=0,z=0),SimpleNamespace(x=force,y=0,z=0)])
    n.contact(marker(0),'blue','pole');assert not n.events
    n.contact(marker(float('nan')),'blue','pole');assert not n.events
    n.contact(marker(.2),'blue','pole');assert n.count==1
    assert not any(k in n.events[0] for k in ('x','y','z','position','world'))
    clock[0]=100.1;n.contact(marker(1),'blue','ball');assert n.count==1
    clock[0]=102.;n.contact(marker(1),'blue','pole');assert n.count==2
    n.contact(marker(1),'orange','pole');assert n.events[-1]['color']=='orange'


def test_runtime_contacts_reference_real_entities():
    repo=Path(__file__).resolve().parents[4]
    arena=ET.parse(repo/'sauvc_stonefish/sauvc_stonefish/data/scenarios/finals_assets.scn').getroot()
    names={e.get('name') for e in arena}
    for color in ('blue','red','yellow','orange'):
        assert ('orange_obstacle' if color=='orange' else 'flare_'+color) in names
        if color!='orange':assert 'golf_ball_'+color in names
