from pathlib import Path
import math
import yaml
from uv_agent.blue_drum_cycle import BlueDrumCycle
from uv_agent.mission_guard import action,wrap


def profile():
    return yaml.safe_load((Path(__file__).parents[1]/'config/blue_drum_cycle_profile.yaml').read_text())


def test_complete_three_crossings_two_hover_route_in_closed_loop():
    guard=BlueDrumCycle(profile())
    x,y,z,yaw=.7,0,.04,0
    last={};trace=[]
    for frame in range(240):
        ahead=(x<16 if abs(wrap(yaw))<20 else x>16 if abs(wrap(yaw-180))<20 else False)
        names=('gate_red_stick','gate_green_stick') if abs(wrap(yaw))<20 else ('gate_green_stick','gate_red_stick')
        posts=[{'class':names[0],'conf':.9,'bbox':[.28,.2,.32,.8]},
               {'class':names[1],'conf':.9,'bbox':[.68,.2,.72,.8]}] if ahead else []
        down=[{'class':'blue_drump','conf':.95,'bbox':[.45,.45,.55,.55]}] if math.hypot(x-22,y-2)<.15 else []
        obs={'t':1000+frame,'pose':dict(x=x,y=y,z=z,yaw=yaw,origin=[0,0,0,0],valid=True,stamp_age_s=.01),
             'camera_ok':{'front':True,'down':True},'safety':{'actuation_enabled':True,'estop':False,'limits':{'max_step_m':3}},
             'detections':{'front_left':posts,'down_left':down},'detection_stamps':{'front_left':frame,'down_left':frame},
             'objects':[{'class':'blue_drump','world':[22,2,1.4],'localization':{'localization_quality':.8,'support_ratio':1.,'effective_baseline_m':1.,'ray_residual_m':.1}}],
             'last_skill':last}
        ctx=guard.update(obs);trace.append((guard.mode,ctx['phase'],x,y,yaw))
        decision,reason=guard.enforce(action('move_body',{'dx':3,'dy':0,'dz':0},'ignored'),obs)
        if decision.kind=='final':
            assert decision.status=='success', (decision,trace[-10:])
            break
        params=decision.params
        if decision.skill=='move_body':
            a=math.radians(yaw);dx,dy=params.get('dx',0),params.get('dy',0)
            x+=math.cos(a)*dx-math.sin(a)*dy;y+=math.sin(a)*dx+math.cos(a)*dy;z+=params.get('dz',0)
        elif decision.skill=='travel_world':
            yaw=math.degrees(math.atan2(params['y']-y,params['x']-x))
            x,y,z=params['x'],params['y'],params['z']
        elif decision.skill=='look_at_point':yaw=math.degrees(math.atan2(params['y']-y,params['x']-x))
        elif decision.skill=='turn_body':yaw=wrap(yaw+params['dyaw'])
        guard.record_result(decision,{'success':True})
        last={'name':decision.skill,'ok':True}
    else:raise AssertionError(trace[-12:])
    assert guard.traversals==3 and guard.deliveries==2
    assert not any(phase=='verify' for _,phase,*_ in trace)
    assert frame<140
    assert any(mode=='turn_to_return' for mode,*_ in trace)
    assert any(mode=='turn_to_forward' for mode,*_ in trace)


def test_front_view_blue_drum_alone_is_not_an_overhead_checkpoint():
    guard=BlueDrumCycle(profile());guard.mode='blue_hover'
    obs={'objects':[],'pose':dict(x=22,y=2,z=1.05,yaw=0,origin=[0,0,0,0]),
         'detections':{'front_left':[{'class':'blue_drump','conf':.99,'bbox':[.4,.4,.6,.6]}]}}
    for i in range(3):guard.update(obs)
    assert guard.deliveries==0


def test_weak_geometry_is_only_a_consistent_search_hint_not_hover_completion():
    guard=BlueDrumCycle(profile())
    obj={'class':'blue_drump','world':[23.9,1.2,1.4],
         'localization':{'localization_quality':.12,'support_ratio':.9,
                         'effective_baseline_m':3.6,'ray_residual_m':.57}}
    guard._remember_blue({'objects':[obj]})
    assert guard.blue_hint is None
    guard._remember_blue({'objects':[obj]})
    assert guard.blue_hint['tentative'] and guard.blue_hint['uncertainty_m']>=1.
    assert guard.deliveries==0
