from copy import deepcopy
import math
from uv_agent.front_stereo import OdomPositionFilter


def obs(t=100,yaw=0,origin=(10,20,.2,90)):
    return {'t':t,'pose':{'origin':list(origin),'yaw':yaw}}


def measurement(point=(10,22,1.2),stamp=99.9,color='blue_stick'):
    return {'class':color,'world':list(point),'measurement_stamps':[stamp,stamp],
            'localization':{'source':'fresh_front_stereo'}}


def test_ema_updates_once_per_distinct_stereo_frame_in_odom():
    f=OdomPositionFilter(.25)
    first=f.estimate(obs(),'blue_stick',measurement())
    assert first['position_odom']==[2.,0.,1.]
    second=f.estimate(obs(101),'blue_stick',measurement((10,24,1.2),100.9))
    assert second['position_odom']==[2.5,0.,1.] and second['filter_updates']==2
    duplicate=f.estimate(obs(101.1),'blue_stick',measurement((10,24,1.2),100.9))
    assert duplicate['position_odom']==second['position_odom'] and duplicate['filter_updates']==2
    assert not duplicate['filter_updated']


def test_dropout_and_yaw_preserve_the_same_odom_point_indefinitely():
    f=OdomPositionFilter(.25);first=f.estimate(obs(),'blue_stick',measurement())
    held=f.estimate(obs(1000,yaw=175),'blue_stick')
    assert held['position_odom']==first['position_odom']
    assert held['world']==first['world'] and held['localization']['position_is_cached']
    assert held['age_s']>900 and not held['filter_updated']
    assert held['last_measurement_stamp']==first['last_measurement_stamp']


def test_origin_reset_clears_old_frame_and_classes_do_not_mix():
    f=OdomPositionFilter();f.estimate(obs(),'blue_stick',measurement())
    assert f.estimate(obs(),'red_stick') is None
    assert f.estimate(obs(origin=(11,20,.2,90)),'blue_stick') is None
    fresh=f.estimate(obs(origin=(11,20,.2,90)),'blue_stick',measurement())
    assert fresh['position_odom']==[2.,1.,1.] and fresh['filter_updates']==1


def test_invalid_measurement_retains_last_valid_state():
    f=OdomPositionFilter();first=f.estimate(obs(),'blue_stick',measurement())
    for invalid in (measurement((math.nan,22,1.2)),measurement(color='red_stick')):
        held=f.estimate(obs(101),'blue_stick',invalid)
        assert held['position_odom']==first['position_odom'] and held['localization']['position_is_cached']
