"""Near-field front stereo target estimates, with per-eye exposure-time poses."""
import math
import numpy as np
from uv_task.stereo_alignment import rotation


def target_from_front(obs,class_name):
    rays=[];stamps=obs.get('detection_stamps',{});poses=obs.get('camera_poses',{})
    for camera,side in (('front_left',-.05),('front_right',.05)):
        stamp=stamps.get(camera);frame_pose=poses.get(camera)
        if not isinstance(stamp,(int,float)) or not frame_pose:return None
        if not 0<=obs.get('t',0)-stamp<=1.5:return None
        detections=[d for d in obs.get('detections',{}).get(camera,[]) if d.get('class')==class_name
                    and (d.get('conf') or 0)>=.55 and len(d.get('bbox',[]))==4]
        if not detections:return None
        detection=max(detections,key=lambda d:d['conf']);bbox=detection['bbox']
        if not all(isinstance(v,(int,float)) and math.isfinite(v) for v in bbox):return None
        if not (0<=bbox[0]<bbox[2]<=1 and 0<=bbox[1]<bbox[3]<=1):return None
        if len(frame_pose)!=6 or not all(isinstance(v,(int,float)) and math.isfinite(v) for v in frame_pose):return None
        # Normalized pixel coordinates: fy=fx, actual image aspect is 1280/960.
        focal=.5/math.tan(math.radians(57.19)/2)
        u=(bbox[0]+bbox[2])/2;v=(bbox[1]+bbox[3])/2
        R=rotation(frame_pose)
        ray=R@np.array([1.,(u-.5)/focal,(v-.5)*.75/focal]);ray/=np.linalg.norm(ray)
        origin=np.array(frame_pose[:3])+R@np.array([.23,side,.076])
        rays.append((origin,ray,detection['conf']))
    if abs(stamps['front_left']-stamps['front_right'])>.1:return None
    (a,u,lc),(b,v,rc)=rays;matrix=np.column_stack((u,-v))
    angle=math.degrees(math.acos(float(np.clip(u@v,-1,1))))
    if angle<1. or np.linalg.cond(matrix)>500:return None
    distances=np.linalg.lstsq(matrix,b-a,rcond=None)[0]
    if not all(.05<float(d)<5. for d in distances):return None
    pa,pb=a+distances[0]*u,b+distances[1]*v;residual=float(np.linalg.norm(pa-pb))
    if residual>.08:return None
    point=(pa+pb)/2;baseline=float(np.linalg.norm(b-a))
    effective=float(np.linalg.norm(np.cross(b-a,(u+v)/np.linalg.norm(u+v))))
    return {'class':class_name,'measurement_stamps':[stamps['front_left'],stamps['front_right']],'world':[round(float(x),3) for x in point],
            'confidence':min(lc,rc),'age_s':round(obs['t']-min(stamps['front_left'],stamps['front_right']),3),
            'localization':{'source':'fresh_front_stereo','baseline_m':round(baseline,3),
                'effective_baseline_m':round(effective,3),'parallax_deg':round(angle,2),
                'ray_residual_m':round(residual,3),'independent_views':2,
                'localization_quality':round(min(1.,effective/.5)*max(0.,1-residual/.08),3),
                'accuracy_note':'Uncalibrated geometry; fixed 0.1m stereo baseline. Not a metric error guarantee.'}}


class OdomPositionFilter:
    """Per-class EMA in the episode odom frame; missing frames never erase state."""
    def __init__(self,alpha=.25):
        if not 0<float(alpha)<=1:raise ValueError('filter alpha must be in (0,1]')
        self.alpha=float(alpha);self.origin=None;self.states={}

    def estimate(self,obs,class_name,measurement=None):
        from copy import deepcopy
        origin=obs.get('pose',{}).get('origin')
        if (not isinstance(origin,(list,tuple)) or len(origin)!=4
                or not all(isinstance(v,(int,float)) and math.isfinite(v) for v in origin)):
            return None
        origin=tuple(origin)
        if self.origin!=origin:self.origin=origin;self.states.clear()
        now=float(obs.get('t',0))
        if measurement is not None and measurement.get('class')!=class_name:measurement=None
        if measurement is not None:
            point=measurement.get('world',[])
            if len(point)!=3 or not all(isinstance(v,(int,float)) and math.isfinite(v) for v in point):
                measurement=None
        if measurement is not None:
            a=math.radians(origin[3]);dx=point[0]-origin[0];dy=point[1]-origin[1]
            raw=np.array([math.cos(a)*dx+math.sin(a)*dy,-math.sin(a)*dx+math.cos(a)*dy,point[2]-origin[2]])
            stamps=measurement.get('measurement_stamps')
            key=tuple(stamps) if stamps else (tuple(point),measurement.get('num_obs'),
                                             (measurement.get('localization') or {}).get('observation_frames'))
            previous=self.states.get(class_name)
            if previous is None or key!=previous['key']:
                filtered=raw if previous is None else previous['odom']+self.alpha*(raw-previous['odom'])
                stamp=min(stamps) if stamps else now-float(measurement.get('age_s') or 0)
                self.states[class_name]={'odom':filtered,'raw':raw,'key':key,'stamp':float(stamp),
                    'packet':deepcopy(measurement),'update_observation_t':now,'updates':1 if previous is None else previous['updates']+1}
        state=self.states.get(class_name)
        if state is None:return None
        packet=deepcopy(state['packet']);odom=state['odom'];a=math.radians(origin[3])
        packet.update(frame='odom',position_odom=[round(float(v),3) for v in odom],
                      raw_position_odom=[round(float(v),3) for v in state['raw']],
                      world=[round(float(origin[0]+math.cos(a)*odom[0]-math.sin(a)*odom[1]),3),
                             round(float(origin[1]+math.sin(a)*odom[0]+math.cos(a)*odom[1]),3),
                             round(float(origin[2]+odom[2]),3)],world_frame='map',
                      age_s=round(max(0.,now-state['stamp']),3),last_measurement_stamp=state['stamp'],
                      measurement_available=measurement is not None,
                      filter_updated=state['update_observation_t']==now,filter_updates=state['updates'])
        packet['localization']=dict(packet.get('localization') or {})
        packet['localization'].update(source='filtered_front_position',
            measurement_source=(state['packet'].get('localization') or {}).get('source','accumulated_front_rays'),
            filter='EMA in odom',filter_alpha=self.alpha,position_is_cached=measurement is None,
            missing_measurement_policy='retain unchanged until new measurement or odom reset')
        return packet
