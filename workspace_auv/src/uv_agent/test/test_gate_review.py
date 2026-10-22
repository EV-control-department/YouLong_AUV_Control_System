import json
from copy import deepcopy
from pathlib import Path
import pytest
import yaml
from uv_agent.backend import BackendConfig,OpenAIBackend,ChatResult
from uv_agent.gate_review import parse_review,review_backend,classify_gate
from uv_agent.mission_guard import MissionGuard


def go():
    return dict(decision='go',certainty='high',opening_visible=True,both_boundaries_visible=True,
                correct_approach=True,aligned=True,corridor_clear=True,obstruction_visible=False,
                view='left',post_centers=[.25,.75],evidence='Both coloured posts and the clear opening are visible.',reason='Centred open gate.')


def test_reviewer_has_separate_reasoning_budget_without_mutating_primary():
    primary=OpenAIBackend(BackendConfig(extra_body={'enable_thinking':False},max_tokens=128))
    reviewer=review_backend(primary)
    assert reviewer.config.extra_body['enable_thinking'] is True
    assert reviewer.config.max_tokens>primary.config.max_tokens
    assert primary.config.extra_body['enable_thinking'] is False


@pytest.mark.parametrize('mutation',[{'opening_visible':False},{'certainty':'low'},
    {'obstruction_visible':True},{'both_boundaries_visible':False},{'post_centers':[.05,.25]},
    {'aligned':'true'},{'post_centers':[float('nan'),.7]}])
def test_incomplete_or_inconsistent_go_cannot_authorize(mutation):
    output=go();output.update(mutation)
    with pytest.raises(ValueError):parse_review(json.dumps(output))


def test_model_cannot_inject_actions_or_completion_flags():
    output=go();output.update(gate_passed=True,skill='move_body')
    parsed=parse_review(json.dumps(output))
    assert 'gate_passed' not in parsed and 'skill' not in parsed


def test_gate_review_can_unlock_visual_checks_but_not_stale_pose_or_motion():
    p=yaml.safe_load((Path(__file__).parents[1]/'config/blue_drum_cycle_profile.yaml').read_text())
    def observation():return {'pose':dict(x=13,y=2,z=1.05,yaw=0,origin=[0,0,0,0],valid=True,stamp_age_s=.01),
        'camera_ok':{'front':True},'safety':{'actuation_enabled':True,'estop':False}}
    guard=MissionGuard(p);guard.phase='align';guard.phase_steps=2
    inspected=observation();current=observation()
    assert guard.apply_gate_review(dict(go(),ok=True),inspected,current)
    assert guard.phase=='cross' and not guard.gate_passed and guard.entry_authority=='vlm_gate_review'
    for mutate in ('stale','moved','estop'):
        guard=MissionGuard(p);guard.phase='align';guard.phase_steps=2
        current=observation()
        if mutate=='stale':current['pose']['stamp_age_s']=1.
        elif mutate=='moved':current['pose']['x']+=.2
        else:current['safety']['estop']=True
        assert not guard.apply_gate_review(dict(go(),ok=True),inspected,current)
        assert guard.phase=='align'


def test_classification_logs_only_final_summary_not_hidden_reasoning():
    class Fake:
        def chat(self,messages):
            assert any(part['type']=='image_url' for part in messages[1]['content'])
            return ChatResult(ok=True,text=json.dumps(go()),model='test',raw={
                'choices':[{'message':{'reasoning_content':'private internal content'}}]})
    result=classify_gate(Fake(),{},b'\xff\xd8test')
    assert result['ok'] and result['reasoning_returned']
    assert 'private internal content' not in json.dumps(result)


def test_regular_fresh_second_frame_does_not_trigger_slow_escalation():
    from uv_agent.mission_guard import front_pair
    p=yaml.safe_load((Path(__file__).parents[1]/'config/blue_drum_cycle_profile.yaml').read_text())
    guard=MissionGuard(p);guard.phase='align';guard.phase_steps=2
    o={'t':100.,'pose':dict(x=13,y=2,z=1.05,yaw=0,origin=[0,0,0,0],valid=True,stamp_age_s=.01),
       'camera_ok':{'front':True},'safety':{'actuation_enabled':True,'estop':False},
       'detections':{'front_left':[
           {'class':'gate_red_stick','conf':.9,'bbox':[.28,.2,.32,.8]},
           {'class':'gate_green_stick','conf':.9,'bbox':[.68,.2,.72,.8]}]},
       'detection_stamps':{'front_left':100.}}
    guard.update(o)
    assert guard.aligned_frames==1
    assert not guard.review_eligible(o)


def test_fast_review_is_bounded_without_changing_entry_evidence_or_primary():
    for kind in ('online', 'local'):
        primary=OpenAIBackend(BackendConfig(kind=kind,extra_body={
            'enable_thinking':True,'thinking_budget':512,
            'chat_template_kwargs':{'enable_thinking':True}},max_tokens=128))
        reviewer=review_backend(primary,dict(enable_thinking=False,timeout_s=15,max_tokens=512))
        extra=reviewer.config.extra_body
        assert reviewer.config.timeout_s==15 and reviewer.config.max_tokens==512
        assert reviewer.config.max_retries==0 and 'thinking_budget' not in extra
        assert extra['chat_template_kwargs']['enable_thinking'] is False if kind=='local' else extra['enable_thinking'] is False
        assert primary.config.extra_body['thinking_budget']==512
        output=go();output['corridor_clear']=False
        with pytest.raises(ValueError):parse_review(json.dumps(output))
