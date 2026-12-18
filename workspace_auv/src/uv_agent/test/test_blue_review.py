import hashlib
import json
from types import SimpleNamespace
import pytest
from uv_agent.backend import BackendConfig,OpenAIBackend,ChatResult
from uv_agent.blue_review import classify_blue,parse_review,review_backend
from uv_agent.visual_assessment import bind_assessment
from test_mission_guard import obs


def sighting(**kwargs):
    raw=dict(kind='blue_barrel',visible=True,reason='curved barrel rim',center=[.5,.5],
             clipped=False,edge='none',overhead=True,certainty='high')
    raw.update(kwargs)
    return json.dumps(raw)


def test_focused_reviewer_keeps_the_primary_model_and_has_no_route_or_history(tiny_jpeg):
    primary=OpenAIBackend(BackendConfig(model='same-model',extra_body={'enable_thinking':False}))
    backend=review_backend(primary)
    assert backend.config.model=='same-model' and backend.config.timeout_s==15
    assert primary.config.timeout_s==20 and backend.config.max_retries==0
    seen=[]
    def chat(messages,**kwargs):
        seen.append(messages)
        return ChatResult(ok=True,text=sighting(),model='same-model')
    result=classify_blue(SimpleNamespace(chat=chat),tiny_jpeg)
    assert result['ok'] and result['perception']['overhead']
    assert result['image_sha256']==hashlib.sha256(tiny_jpeg).hexdigest()
    assert len(seen[0])==1 and len(seen[0][0]['content'])==2
    assert 'mission_guard' not in json.dumps(seen)


@pytest.mark.parametrize('kind',['vehicle_shadow','pool_markings','other','uncertain'])
def test_background_cannot_be_a_positive_barrel(kind):
    with pytest.raises(ValueError):parse_review(sighting(kind=kind))
    p,_,_=parse_review(sighting(kind=kind,visible=False,center=None,overhead=False))
    assert not p['visible'] and not p['overhead']


def test_partial_real_barrel_is_trackable_without_a_complete_circle():
    p,_,_=parse_review(sighting(center=[.5,.2],clipped=True,edge='top'))
    assert p['visible'] and p['clipped'] and not p['overhead']
    o=obs(x=24,y=-5,z=.2);o['t']=100
    bound=bind_assessment({'blue_drum':p},[b'front',b'down'],o,o)
    assert bound['blue_drum']['visible']


@pytest.mark.parametrize('center',[[.7,.5],[.5,.1]])
def test_offcentre_full_barrel_is_not_overhead(center):
    p,_,_=parse_review(sighting(center=center))
    assert p['visible'] and not p['overhead']


@pytest.mark.parametrize('output',['{}','not json',sighting(center=[float('nan'),.5]),sighting(visible='true')])
def test_invalid_classifier_supplies_no_positive_evidence(output,tiny_jpeg):
    backend=SimpleNamespace(chat=lambda *a,**kw:ChatResult(ok=True,text=output))
    r=classify_blue(backend,tiny_jpeg)
    assert not r['ok'] and 'perception' not in r


def test_clipped_centre_requires_focused_geometry_evidence_and_host_permission():
    text=sighting(clipped=True,center_supported=True)
    strict,_,_=parse_review(text)
    allowed,_,_=parse_review(text,allow_clipped=True)
    assert not strict['overhead'] and allowed['overhead']
    o=obs(x=24,y=-5,z=.2);o['t']=100
    denied=bind_assessment({'blue_drum':allowed},[b'front',b'down'],o,o)
    accepted=bind_assessment({'blue_drum':allowed},[b'front',b'down'],o,o,allow_clipped_overhead=True)
    assert not denied['blue_drum']['overhead'] and accepted['blue_drum']['overhead']
    weak,_,_=parse_review(sighting(clipped=True,center_supported=False),allow_clipped=True)
    assert not weak['overhead']
