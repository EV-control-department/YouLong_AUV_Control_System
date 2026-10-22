from copy import deepcopy
import math
import pytest
from uv_agent.alignment_gate import make_permit,permit_valid,path_error
from uv_agent.blue_drum_cycle import BlueDrumCycle
from uv_agent.mission_guard import action
from uv_agent.skills import SkillExecutor,SkillResult,SafetyLimits,validate_skill_params,build_catalog
from test_blue_drum_cycle import profile
from test_mission_guard import obs


def confirmed():
    g=BlueDrumCycle(profile());g.mode='blue_hover';g.traversals=1;g.leg.phase='observe';g.leg.gate_passed=True
    o=obs(x=22,y=1,z=.2);o['camera_ok']['down']=True;o['primary_vision']=True
    o['visual_assessment']={'blue_drum':dict(visible=True,camera='down_left',source='primary_vlm',
        stamp='frame',certainty='high',center=[.7,.5],overhead=False,clipped=False)}
    return g,o


def test_only_confirmed_down_target_is_admitted_and_model_may_choose_the_tool():
    g,o=confirmed();d=action('align_to_class',{'class':'blue_drump'},'centre')
    assert g.alignment_allowed(o)
    applied,reason=g.enforce(d,o);assert not reason and applied is d
    for field,value in [('visible',False),('camera','front_left'),('certainty','medium')]:
        bad=deepcopy(o);bad['visual_assessment']['blue_drum'][field]=value
        assert not g.alignment_allowed(bad)
        assert g.enforce(d,bad)[0].skill!='align_to_class'
    assert 'permit_id' not in next(s for s in build_catalog() if s['name']=='align_to_class')['params']


def test_visual_permit_is_bound_to_target_pose_time_and_single_call_identity():
    g,o=confirmed();p=make_permit(o,g)
    params=validate_skill_params('align_to_class',{'class':'blue_drump','permit_id':p['id']})
    pose=[o['pose'][k] for k in ('x','y','z','yaw')]
    assert permit_valid(p,params,pose,now=p['issued_at']+.5)
    assert not permit_valid(p,params,pose,now=p['issued_at']+2.1)
    assert not permit_valid(p,{**params,'permit_id':'forged'},pose,now=p['issued_at'])
    assert not permit_valid(p,params,[pose[0]+.2,*pose[1:]],now=p['issued_at'])


def test_alignment_stops_are_recoverable_without_counting_a_checkpoint():
    g,o=confirmed();d=action('align_to_class',{'class':'blue_drump'},'centre')
    g.record_result(d,{'success':False,'message':'TARGET_LOST'})
    assert g.recovery_hold and g.deliveries==0 and not g.failure
    g.record_result(action('hold',{},''),{'success':True})
    assert g.alignment_allowed(o)
    g.record_result(d,{'success':False,'message':'TIMEOUT'})
    assert not g.alignment_allowed(o) and not g.failure


def test_executor_cannot_align_without_host_permit():
    e=object.__new__(SkillExecutor)
    p=validate_skill_params('align_to_class',{'class':'blue_drump'})
    r=e._align_to_class(p,30,None,None,None)
    assert not r.success and r.data['code']=='NO_VISUAL_PERMIT'


def test_executor_sends_two_hundred_nonblocking_targets_and_accepts_bias(monkeypatch):
    import uv_task.alignment as module
    core=module.align_down;t=[0.]
    def fast(*args,**kwargs):
        return core(*args,**kwargs,clock=lambda:t[0],sleep=lambda dt:t.__setitem__(0,t[0]+dt))
    monkeypatch.setattr(module,'align_down',fast)
    e=object.__new__(SkillExecutor);e.limits=SafetyLimits()
    pose=[0.,0.,.2,0.];frame=[0];moves=[];held=[]
    e.alignment_permit_provider=lambda p:dict(depth_m=.2)
    def target(p,permit):
        frame[0]+=1
        return dict(target_xy=[1.,0.],age_s=0.,frame_id=frame[0])
    e.alignment_target_provider=target
    e.alignment_path_check=lambda *args:None
    e.hold_now=lambda:held.append(True) or True
    def basic(cmd,target,timeout,cancel,**kwargs):
        assert kwargs['update_only'] and kwargs['axes']=='xyzrz'
        moves.append(tuple(target));return SkillResult(True,'',{})
    e._execute_basic=basic
    params=validate_skill_params('align_to_class',{'class':'blue_drump'})
    assert 'max_translation_m' not in params
    result=e._align_to_class(params,60,None,lambda:pose,lambda:(0,0,0,0))
    assert result.success and result.message=='ALIGNED' and len(moves)==200
    assert held==[] and pose==[0.,0.,.2,0.]


def test_successful_alignment_accepts_checkpoint_without_extra_images_or_hold():
    g,o=confirmed();d=action('align_to_class',{'class':'blue_drump'},'align')
    g.record_result(d,{'success':True,'data':{'code':'ALIGNED','updates':200}})
    assert g.deliveries==1 and g.mode=='turn_to_return' and not g.recovery_hold
    assert g.recommend(o).skill=='turn_body'
    g.mode='blue_hover';g.record_result(d,{'success':True,'data':{'code':'ALIGNED','updates':200}})
    assert g.deliveries==2 and g.mode=='complete'


def test_alignment_checks_pool_gate_and_obstacles():
    g,o=confirmed();p=make_permit(o,g)
    assert not path_error((22,1,.2,0),(22.1,1,.2,0),(0,0,0,0),profile(),p)
    assert path_error((24.3,1,.2,0),(24.6,1,.2,0),(0,0,0,0),profile(),p)=='pool boundary'
    assert path_error((17,2,.2,0),(17.1,2,.2,0),(0,0,0,0),profile(),p)=='gate clearance'


def test_skill_server_triangulates_both_eyes_at_frame_time_pose():
    import threading,time
    from types import SimpleNamespace as NS
    from uv_agent.skill_server import SkillServerNode
    width,height=1920,1080;fx=width/(2*math.tan(math.radians(87.19)/2))
    pose=(22.,-5.,.2,0.,0.,0.);target=(22.1,-5.,1.1);depth=1.1-.2-.23
    entries={}
    for camera,side in (('down_left',-.05),('down_right',.05)):
        px=width/2+fx*(-side)/depth
        py=height/2-fx*(target[0]-pose[0]+.13)/depth
        det=NS(class_id=0,confidence=.9,pixel_x=px,pixel_y=py)
        msg=NS(header=NS(stamp=NS(sec=1000,nanosec=0)),detections=[det])
        entries[camera]=(time.monotonic(),msg)
    n=NS(_alignment_lock=threading.Lock(),_pose_lock=threading.Lock(),
         _alignment_detections=entries,_alignment_size=(width,height),_alignment_center=None,
         _mission_profile={'class_names':{0:'blue_drump'},'mission':{'alignment':{'camera_offset_z_m':.23}}},
         _pose_history=[(1000,pose),(1001,(24.,-5.,.2,0.,0.,0.))])
    sample=SkillServerNode._alignment_target(n,{'class':'blue_drump'},{'center':[.5,.5]})
    assert sample['source']=='stereo' and sample['target_xy']==pytest.approx(target[:2])
    assert len(sample['frame_id'])==2
