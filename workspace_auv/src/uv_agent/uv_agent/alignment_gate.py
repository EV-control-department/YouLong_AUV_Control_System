"""Host-issued visual permits and swept-path checks for local blue alignment."""
import math
import time
import uuid
from .mission_guard import map_pose,segment_distance,wrap


def make_permit(obs,guard):
    if not guard.alignment_allowed(obs):return None
    v=obs['visual_assessment']['blue_drum'];p=obs['pose']
    return dict(id=uuid.uuid4().hex,issued_at=time.time(),confirmed=True,
                class_name='blue_drump',camera='down_left',source=v['source'],certainty=v['certainty'],
                center=v['center'],frame_id=v['stamp'],pose=[p[k] for k in ('x','y','z','yaw')],
                depth_m=guard.hover_depth)


def permit_valid(permit,params,pose,*,now=None):
    try:
        if (not permit or pose is None or permit['id']!=params.get('permit_id')
                or permit['confirmed'] is not True or permit['class_name']!=params['class']
                or permit['camera']!=params['camera'] or permit['certainty']!='high'
                or permit['source'] not in ('primary_vlm','focused_vlm')
                or not 0<=(time.time() if now is None else now)-permit['issued_at']<=2.):return False
        if math.dist(pose[:3],permit['pose'][:3])>.15 or abs(wrap(pose[3]-permit['pose'][3]))>4:return False
        return (len(permit['center'])==2 and all(type(v) in (int,float) and math.isfinite(v) and 0<=v<=1 for v in permit['center'])
                and .18<=permit['depth_m']<=.3)
    except (KeyError,TypeError,ValueError,IndexError):return False


def path_error(current,target,origin,profile,permit):
    if not profile or not origin:return 'survey/origin unavailable'
    def world(point):
        return map_pose({'pose':dict(zip(('x','y','z','yaw'),point),origin=origin)})
    a,b=world(current),world(target);s=profile['survey'];pool=s['pool'];v=profile['vehicle']
    if abs(b[2]-permit['depth_m'])>.04:return 'observation depth'
    if min(a[0],b[0])<s['gate']['x']+s['gate']['x_error_m']+v['half_length_m']+.2:return 'gate clearance'
    radius=math.hypot(v['half_length_m'],v['radius_m'])+.1
    if not (pool['x_min']+radius<=b[0]<=pool['x_max']-radius
            and pool['y_min']+radius<=b[1]<=pool['y_max']-radius):return 'pool boundary'
    for ob in s.get('obstacles',[]):
        if segment_distance(a,b,(ob['x'],ob['y']))<ob['radius_m']+ob['error_m']+v['radius_m']+.15:
            return 'obstacle '+ob['name']
    return ''
