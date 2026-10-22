import math
import numpy as np
from uv_agent.front_stereo import target_from_front
from uv_task.stereo_alignment import rotation


def packet(point=(3.,1.,.9),yaw=10.):
    poses={c:[1.,.5,.72,0.,0.,yaw] for c in ('front_left','front_right')}
    ds={};focal=.5/math.tan(math.radians(57.19)/2)
    for camera,side in (('front_left',-.05),('front_right',.05)):
        pose=poses[camera];R=rotation(pose)
        body=R.T@(np.array(point)-np.array(pose[:3]))-np.array([.23,side,.076])
        u=.5+focal*body[1]/body[0];v=.5+focal*body[2]/body[0]/.75
        ds[camera]=[{'class':'blue_stick','conf':.9,'bbox':[u-.005,v-.05,u+.005,v+.05]}]
    return {'t':100.,'pose':{'origin':[0.,0.,0.,0.]},'camera_poses':poses,'detection_stamps':{'front_left':99.9,'front_right':99.9},'detections':ds}


def test_front_stereo_reconstructs_measured_map_position_without_survey_truth():
    obs=packet();target=target_from_front(obs,'blue_stick')
    assert target and math.dist(target['world'],(3,1,.9))<.002
    assert target['localization']['source']=='fresh_front_stereo'
    assert target['localization']['effective_baseline_m']<=.101
    assert 'error' in target['localization']['accuracy_note']


def test_stale_unsynchronized_class_mismatch_and_degenerate_pair_rejected():
    obs=packet();obs['t']=102.;assert target_from_front(obs,'blue_stick') is None
    obs=packet();obs['detection_stamps']['front_right']-=.2
    assert target_from_front(obs,'blue_stick') is None
    obs=packet();assert target_from_front(obs,'red_stick') is None
    obs=packet();obs['detections']['front_right']=obs['detections']['front_left']
    assert target_from_front(obs,'blue_stick') is None


def test_look_at_uses_fresh_stereo_when_global_ray_history_is_empty():
    from test_flare_sequence import profile
    from uv_agent.flare_sequence import FlareSequence
    g=FlareSequence(profile());g.mode='flare_approach'
    base=packet(yaw=0.);g.survey['obstacles'][1].update(x=3.,y=1.)
    base.update(pose=dict(x=1,y=.5,z=.72,yaw=0.,origin=[0,0,0,0],valid=True,stamp_age_s=.01),objects=[])
    assert g._geometry(base)['localization']['measurement_source']=='fresh_front_stereo'
    assert g.recommend(base).skill=='look_at_point'


def test_missing_class_holds_odom_position_without_expiry_but_cannot_confirm_contact():
    from test_flare_sequence import profile
    from uv_agent.flare_sequence import FlareSequence
    g=FlareSequence(profile());g.mode='flare_approach';g.survey['obstacles'][1].update(x=3.,y=1.)
    obs=packet(yaw=0.);first=g._geometry(obs)
    assert first['localization']['measurement_source']=='fresh_front_stereo'
    obs['t']=110.;obs['detections']={'front_left':[],'front_right':[]}
    estimate=g._geometry(obs)
    assert estimate['position_odom']==first['position_odom']
    assert estimate['localization']['position_is_cached'] and estimate['age_s']>10
    assert not g._contact_identity(obs,estimate)
    obs['t']=1000.
    assert g._geometry(obs)['position_odom']==first['position_odom']


def test_vision_primary_then_stereo_fallback_when_primary_stops_updating():
    from test_flare_sequence import profile
    from uv_agent.flare_sequence import FlareSequence
    g=FlareSequence(profile());g.mode='flare_approach';g.survey['obstacles'][1].update(x=3.,y=1.)
    obs=packet(yaw=0.)
    obs['objects']=[{'class':'blue_stick','world':[3.1,1.,.9],'age_s':.2,'num_obs':30,
        'localization':{'localization_quality':.8,'effective_baseline_m':1.,
                        'support_ratio':.9,'ray_residual_m':.05,'observation_frames':20}}]
    primary=g._geometry(obs)
    assert primary['position_source_mode']=='vision_primary'
    assert primary['localization']['measurement_source']=='vision_multi_view'
    # Cached array publication does not make an expired position fresh.
    obs['objects'][0]['age_s']=2.
    fallback=g._geometry(obs)
    assert fallback['position_source_mode']=='stereo_fallback'
    assert fallback['localization']['measurement_source']=='fresh_front_stereo'
    assert fallback['filter_updates']==2
    # New vision evidence takes priority again, without resetting the odom filter.
    obs['objects'][0].update(age_s=.1,world=[3.05,1.,.9])
    recovered=g._geometry(obs)
    assert recovered['position_source_mode']=='vision_primary' and recovered['filter_updates']==3
    obs['objects']=[];obs['detections']={};obs['t']=200.
    held=g._geometry(obs)
    assert held['position_source_mode']=='held_odom_estimate'
    assert held['position_odom']==recovered['position_odom']
