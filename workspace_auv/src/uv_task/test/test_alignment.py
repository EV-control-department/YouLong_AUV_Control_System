import math
import numpy as np
import pytest
from uv_task.alignment import align_down
from uv_task.stereo_alignment import triangulate,rotation,single_eye_target


class World:
    def __init__(self):self.t=0.;self.pose=[0.,0.,.2,0.];self.moves=[];self.holds=0
    def clock(self):return self.t
    def sleep(self,dt):self.t+=dt
    def target(self):return dict(target_xy=[1.,.2],frame_id=int(self.t/.05),age_s=0.)
    def move(self,target,remaining):self.moves.append(target);return True
    def hold(self):self.holds+=1;return True
    def run(self,**kwargs):
        args=dict(timeout_s=60.,clock=self.clock,sleep=self.sleep);args.update(kwargs)
        return align_down(self.target,lambda:self.pose,self.move,self.hold,**args)


def test_two_hundred_updates_do_not_wait_for_arrival_or_demand_pixel_centring():
    w=World();r=w.run()
    assert r['success'] and r['code']=='ALIGNED' and r['updates']==200
    assert len(w.moves)==200 and w.holds==0 and 9.9<r['elapsed_s']<10.1
    assert w.pose==[0.,0.,.2,0.]  # Target can have a stable relative bias.
    assert all(p[2]==.2 and p[3]==0 for p in w.moves)


def test_alignment_has_no_half_metre_cumulative_cap():
    w=World()
    def move(target,remaining):
        w.moves.append(target);w.pose[0]+=.01;return True
    w.move=move
    r=w.run();assert r['success'] and r['travelled_m']>1.5


def test_ema_smooths_new_targets_without_waiting_for_previous_target():
    w=World();w.target=lambda:dict(target_xy=[1. if w.moves else 0.,0.],frame_id=w.t,age_s=0.)
    assert w.run()['success']
    assert w.moves[0][0]==0 and w.moves[1][0]==pytest.approx(.08)


def test_target_loss_cancel_and_blocked_path_hold_without_fake_completion():
    w=World();w.target=lambda:None
    r=w.run();assert r['code']=='TARGET_LOST' and not w.moves and w.holds==1
    w=World();r=w.run(cancelled=lambda:True)
    assert r['code']=='CANCELLED' and not w.moves and w.holds==1
    w=World();r=w.run(check_target=lambda a,b:'obstacle')
    assert r['code']=='PATH_BLOCKED:obstacle' and not w.moves and w.holds==1


def test_timeout_and_frozen_frame_cannot_claim_completed_tracking():
    w=World();r=w.run(timeout_s=1)
    assert not r['success'] and r['updates']<200 and w.holds==1
    w=World();w.target=lambda:dict(target_xy=[1.,0.],frame_id='frozen',age_s=0.)
    assert w.run()['code']=='NO_FRESH_FRAMES'


def test_stereo_uses_real_image_dimensions_offsets_and_each_frame_pose():
    point=np.array([1.2,2.1,1.]);size=(1920,1080)
    left=(1.,2.,.2,5.,-3.,30.);right=(1.01,2.,.2,5.,-3.,30.)
    fx=1920/(2*math.tan(math.radians(87.19)/2))
    pixels=[]
    for pose,side in ((left,-.05),(right,.05)):
        R=rotation(pose);body=R.T@(point-np.array(pose[:3]))-np.array([-.13,side,.23])
        pixels.append((960+fx*body[1]/body[2],540-fx*body[0]/body[2]))
    assert triangulate(*pixels,left,right,size,offset_z=.23)==pytest.approx(point)
    assert triangulate((960,540),(960,540),left,left,size) is None


def test_single_eye_direction_matches_original_controller():
    assert single_eye_target((1400,200),(0,0,.2,0,0,0),(1920,1080))[:2]==pytest.approx((.1,.1))


def test_early_converge_stops_once_pose_and_target_stabilize():
    w=World();w.pose=[.95,.18,.2,0.]
    r=w.run(early_converge_frames=35,converge_std_m=.16,converge_xy_tol_m=.25)
    assert r['success'] and r['code']=='ALIGNED_CONVERGED'
    assert 35<=r['updates']<200 and r['measurement_frames']>=35 and w.holds==0


def test_flickering_target_preserves_converged_estimate_on_loss():
    w=World();count={'n':0}
    def flaky_target():
        count['n']+=1
        if count['n']<=18:
            jitter=0.02 if count['n']%2==0 else -0.02
            return dict(target_xy=[21.75+jitter,-8.12-jitter],frame_id=count['n'],age_s=0.)
        return None
    w.target=flaky_target
    r=w.run(min_converged_frames=12,converge_std_m=.16,max_missing_s=1.0)
    assert r['success'] and r['code']=='ALIGNED_PARTIAL'
    assert r['measurement_frames']==18
    assert r['filtered_target_xy']==pytest.approx([21.75,-8.12],abs=.05)


def test_too_few_or_noisy_frames_still_report_target_lost():
    w=World();count={'n':0}
    def noisy_target():
        count['n']+=1
        if count['n']<=15:
            return dict(target_xy=[20.0+count['n']*0.5,-8.0],frame_id=count['n'],age_s=0.)
        return None
    w.target=noisy_target
    r=w.run(min_converged_frames=12,converge_std_m=.16,max_missing_s=1.0)
    assert not r['success'] and r['code']=='TARGET_LOST' and w.holds==1
