import pytest
from uv_hm.indicator import Indicator,pattern


def running(phase='transit',loop='acting',**guard):
    return dict(mission=dict(running=True,phase=loop,status='idle'),mission_guard=dict(phase=phase,**guard))


def test_search_alignment_thinking_and_success_have_distinct_patterns():
    i=Indicator();i.heartbeat(10)
    for phase,loop,wanted in [('acquire','acting','searching'),('align','acting','aligning'),
                              ('cross','acting','working'),('transit','thinking','thinking')]:
        i.agent_status(running(phase,loop),10)
        assert i.tick(10)['state']==wanted
    i.agent_status({'mission':{'running':False,'status':'success'}},11)
    assert i.tick(11)['state']=='success'
    assert pattern('success',.2)==0 and pattern('working',.2)==2


def test_hardware_faults_and_heartbeat_loss_override_legacy_and_success():
    i=Indicator();i.legacy=2;i.task_busy=True
    assert i.tick(1)['color']==2
    assert i.tick(1,'MCU lost')['color']==1
    i.agent_status(running(),10);i.heartbeat(10)
    assert i.tick(10)['owner']=='agent'
    assert i.tick(14)['state']=='failure'
    i.supervisor_fault='watchdog';assert i.tick(14)['state']=='failure'


def test_repeated_status_does_not_reset_flash_phase():
    i=Indicator();i.heartbeat(1);i.agent_status(running('align'),1)
    assert i.tick(1)['color']==2
    i.agent_status(running('align'),1.6);i.heartbeat(1.6)
    assert i.tick(1.6)['color']==0
    assert i.tick(1.6)['segments']==[(.5,2),(.5,0)]


@pytest.mark.parametrize('status',['failed','failure','error','aborted','timeout','safe_hold'])
def test_every_abnormal_terminal_result_is_visible(status):
    i=Indicator();i.agent_status({'mission':{'running':False,'status':status}},1)
    assert i.tick(1)['state']=='failure'
