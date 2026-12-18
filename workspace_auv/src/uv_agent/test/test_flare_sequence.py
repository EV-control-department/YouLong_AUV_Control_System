from pathlib import Path
from copy import deepcopy
import yaml
from uv_agent.flare_sequence import FlareSequence,path_error,route_waypoint,permit_valid
from uv_agent.mission_guard import action


def profile():
    return yaml.safe_load((Path(__file__).parents[1]/'config/blue_drum_flare_sequence_profile.yaml').read_text())


def observation(t=100):
    return {'t':t,'pose':dict(x=11,y=.8,z=.72,yaw=-90,origin=[0,0,0,0],valid=True,stamp_age_s=.01),
            'camera_ok':{'front':True},'safety':{'estop':False,'actuation_enabled':True,'limits':{'max_step_m':4.5}},
            'detections':{'front_left':[{'class':'blue_stick','conf':.95,'bbox':[.45,.2,.55,.8]}]},
            'objects':[{'class':'blue_stick','world':[11,-.1,.8],'age_s':.1,
                        'localization':{'localization_quality':.5,'effective_baseline_m':.6,
                                        'support_ratio':.9,'ray_residual_m':.1}}]}


def test_contact_only_advances_in_order_not_on_goal_arrival():
    g=FlareSequence(profile());g.mode='flare_approach';g.flare_started=99
    obs=observation();g.update(obs)
    assert g.contact_index==0
    obs['flare_contacts']={'session':'a','events':[{'id':1,'color':'blue','t':99.5}]}
    g.update(obs)
    assert g.contact_index==1 and g.mode=='flare_retreat'
    g.update(obs)
    assert g.contact_index==1
    obs['flare_contacts']['events'].append({'id':2,'color':'yellow','t':100})
    g.update(obs)
    assert 'out-of-order' in g.failure and g.contact_index==1


def test_stale_events_and_orange():
    g=FlareSequence(profile());g.mode='flare_approach';g.flare_started=99
    obs=observation();obs['flare_contacts']={'session':'a','events':[{'id':1,'color':'blue','t':98}]}
    g.update(obs);assert g.contact_index==0
    obs['flare_contacts']['events'].append({'id':2,'color':'orange','t':100})
    g.update(obs);assert g.failure=='orange flare contact'


def test_drums_continue_to_return_leg_and_fourth_crossing_starts_flare_task():
    g=FlareSequence(profile());g.deliveries=1;g._accept_blue_checkpoint('alignment_completed')
    assert g.deliveries==2 and g.mode=='turn_to_return'
    g.mode='gate';g.direction=-1;g.leg.phase='observe';g.leg.gate_passed=True
    g.leg.update=lambda obs:None
    g.traversals=3
    g.update(observation())
    assert g.mode=='flare_approach' and g.traversals==4


def test_geometry_baseline_and_identity_before_bump():
    g=FlareSequence(profile());g.mode='flare_approach';obs=observation()
    assert g.recommend(obs).skill=='bump_flare'
    g=FlareSequence(profile());g.mode='flare_approach'
    obs['objects'][0]['localization']['effective_baseline_m']=.01
    assert g.recommend(obs).skill!='bump_flare'
    g=FlareSequence(profile());g.mode='flare_approach'
    obs=observation();obs['detections']['front_left'][0]['class']='blue_drump'
    assert g.recommend(obs).skill!='bump_flare'


def test_permit_binds_target_pose_color_and_age():
    g=FlareSequence(profile());g.mode='flare_approach';obs=observation()
    d=g.recommend(obs);p=g.make_flare_permit(d,obs);params={**d.params,'permit_id':p['id']}
    pose=(11,.8,.72,-90);origin=(0,0,0,0)
    assert permit_valid(p,params,g.profile,pose,origin,now=p['issued_at'])
    assert not permit_valid(p,params,g.profile,pose,origin,now=p['issued_at']+4)
    assert not permit_valid(p,{**params,'x':12},g.profile,pose,origin,now=p['issued_at'])
    assert not permit_valid(p,params,g.profile,(11,1.2,.72,-90),origin,now=p['issued_at'])
    assert not permit_valid(p,{**params,'class':'red_stick'},g.profile,pose,origin,now=p['issued_at'])


def test_route_keeps_orange_and_other_flares_protected():
    p=profile()
    assert path_error(p,(11,.8,.72),(11,-1,.72))
    assert not path_error(p,(11,.8,.72),(11,-1,.72),'blue_flare')
    assert path_error(p,(6,2,.72),(6,-1,.72),'blue_flare')
    start=(13.5,0,.72);goal=(9,0,.72)
    waypoint=route_waypoint(p,start,goal)
    assert waypoint and not path_error(p,start,waypoint)


def test_no_early_final_or_wrong_color_contact_command():
    g=FlareSequence(profile());g.mode='flare_approach';obs=observation()
    proposed=action('bump_flare',{'class':'red_stick','x':14.,'y':-2.,'z':.72},'wrong')
    applied,reason=g.enforce(proposed,obs)
    assert applied.skill=='bump_flare' and applied.params['class']=='blue_stick' and reason


def test_bump_holds_on_contact_timeout_and_cancel(monkeypatch):
    import threading
    from uv_agent.skills import SkillExecutor,SafetyLimits,SkillResult
    e=object.__new__(SkillExecutor);e.limits=SafetyLimits(fence_radius_m=26.,max_step_m=4.5)
    e.flare_permit_provider=lambda p:{'id':'test'}
    e._safety_check=lambda *a:None
    e._execute_basic=lambda *a,**k:SkillResult(True,'latched')
    holds=[];e.hold_now=lambda:holds.append(True)
    event={'color':'blue','t':100}
    e.flare_contact_provider=lambda *a:event
    monkeypatch.setattr('uv_agent.skills.make_pose_monitor',lambda *a:None)
    p={'class':'blue_stick','x':11.,'y':-1.,'z':.72}
    pose=lambda:(11,0,.72,-90);origin=lambda:(0,0,0,0)
    result=e._bump_flare(p,15.,None,pose,origin)
    assert result.success and result.data['ball_drop_verified'] is False and len(holds)==1
    cancel=threading.Event();cancel.set()
    result=e._bump_flare(p,15.,cancel,pose,origin)
    assert not result.success and result.message=='cancelled' and len(holds)==2
    result=e._bump_flare(p,0.,None,pose,origin)
    assert not result.success and result.message=='NO_CONTACT' and len(holds)==3


def test_three_contacts_and_retreats_are_required_before_final_success():
    from uv_agent.policy import Decision
    g=FlareSequence(profile());g.mode='flare_approach';g.flare_started=99
    obs=observation();events={'session':'trial','events':[]};obs['flare_contacts']=events
    for index,color in enumerate(('blue','red','yellow'),1):
        events['events'].append({'id':index,'color':color,'t':100+index})
        obs['t']=100+index;g.update(obs)
        assert g.mode=='flare_retreat' and g.contact_index==index
        x,y,z=g.retreat_target;obs['pose'].update(x=x,y=y,z=z)
        g.update(obs)
        assert g.mode==('complete' if index==3 else 'flare_approach')
    assert g.recommend(obs).skill=='hold'
    obs['last_skill']={'name':'hold','ok':True}
    assert g.recommend(obs).kind=='final' and g.recommend(obs).status=='success'


def test_repeated_blind_quarter_turns_are_replaced_by_target_look_at():
    g=FlareSequence(profile());g.mode='flare_approach';g.contact_index=1
    obs=observation();obs['pose'].update(x=12,y=.4,yaw=0);obs['objects']=[];obs['detections']={}
    wrong=action('turn_body',{'dyaw':90.},'scan again')
    applied,reason=g.enforce(wrong,obs)
    assert reason and applied.skill=='look_at_point'
    assert (applied.params['x'],applied.params['y'])==(14.,-2.)
    good=action('turn_body',{'dyaw':-15.},'face red')
    assert g.enforce(good,obs)[1]==''


def test_fourth_gate_leg_keeps_straight_clearance_before_flare_task():
    g=FlareSequence(profile());g.mode='gate';g.direction=-1;g.deliveries=2;g.traversals=3
    g.leg.phase='observe';g.leg.gate_passed=True;g.leg.update=lambda obs:None
    obs=observation();obs['pose'].update(x=15.,y=0,z=.78,yaw=180)
    g.update(obs)
    assert g.traversals==4 and g.mode=='turn_to_forward'
    assert g._clearance_pending(obs) and g.recommend(obs).skill=='move_body'
    obs['pose'].update(x=13.5)
    g.update(obs)
    assert g.mode=='flare_approach' and g.traversals==4
