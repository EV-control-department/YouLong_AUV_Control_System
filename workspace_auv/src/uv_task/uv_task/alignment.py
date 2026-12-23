"""Stereo target tracking: continuously latch position targets without waiting for arrival."""
import math
import time


def align_down(target_provider, pose_provider, move, hold, *, cancelled=lambda:False,
               check_target=lambda current,target:None, timeout_s=60., updates=200,
               alpha=.08, period_s=.05, depth=None, max_age_s=.6, max_missing_s=.75,
               clock=time.monotonic, sleep=time.sleep):
    started=clock();initial=pose_provider();sent=0;filtered=None;frames=set()
    missing_since=None;previous=initial;travelled=0.;last_target=None
    def finish(ok,code):
        # Successful tracking leaves the final position target active. A turn
        # can take over immediately; only failed/cancelled tracking needs HOLD.
        held=True if ok else bool(hold())
        return dict(success=ok and held,code=code if held else 'HOLD_FAILED',
                    steps=sent,updates=sent,requested_updates=updates,
                    measurement_frames=len(frames),completion_basis='target_updates',
                    filtered_target_xy=list(filtered) if filtered else None,
                    travelled_m=round(travelled,3),elapsed_s=round(clock()-started,3))
    if initial is None:return finish(False,'POSE_UNAVAILABLE')
    initial=tuple(initial);previous=initial
    z=initial[2] if depth is None else depth
    while clock()-started<timeout_s:
        tick=clock()
        if cancelled():return finish(False,'CANCELLED')
        pose=pose_provider()
        if pose is None:return finish(False,'POSE_UNAVAILABLE')
        travelled+=math.dist(previous[:3],pose[:3]);previous=tuple(pose)
        sample=target_provider()
        if not sample or sample.get('age_s',float('inf'))>max_age_s:
            if missing_since is None:missing_since=clock()
            if clock()-missing_since>=max_missing_s:return finish(False,'TARGET_LOST')
            sleep(.05);continue
        missing_since=None
        point=sample.get('target_xy')
        if (not isinstance(point,(list,tuple)) or len(point)!=2
                or any(type(v) not in (int,float) or not math.isfinite(v) for v in point)):
            return finish(False,'INVALID_TARGET')
        stamp=sample.get('frame_id')
        if stamp is not None:frames.add(str(stamp))
        filtered=tuple(point) if filtered is None else tuple(alpha*p+(1-alpha)*f for p,f in zip(point,filtered))
        last_target=(*filtered,z,initial[3])
        reason=check_target(pose,last_target)
        if reason:return finish(False,'PATH_BLOCKED:'+str(reason))
        if not move(last_target,max(.1,timeout_s-(clock()-started))):return finish(False,'MOTION_FAILED')
        sent+=1
        if sent>=updates:
            return finish(len(frames)>=2,'ALIGNED' if len(frames)>=2 else 'NO_FRESH_FRAMES')
        sleep(max(0.,period_s-(clock()-tick)))
    return finish(False,'TIMEOUT')
