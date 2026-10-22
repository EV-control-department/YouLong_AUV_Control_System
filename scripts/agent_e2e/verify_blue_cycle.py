"""Offline-only trajectory/body/blue-hover audit. Never imported by the agent."""
import argparse
import itertools
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from validate_scene_passage import body_mesh_bounds, rotation


def audit(scene,poses,episode):
    root=ET.parse(scene).getroot()
    objects={n.get('name'):n for n in root.findall('static')}
    xyz=lambda name:np.array([float(v) for v in objects[name].find('world_transform').get('xyz').split()])
    red,green,top,blue=(xyz(n) for n in ('NavGateLeftRed','NavGateRightGreen','NavGateTop','DrumBlue'))
    plane=(red[0]+green[0])/2
    rows=[json.loads(s) for s in poses.read_text().splitlines()]
    lower,upper=body_mesh_bounds(scene.parent)
    corners=np.array(list(itertools.product(*zip(lower,upper))))
    events=[];last_side=None;surface=[];gaps=[]
    for row in rows:
        x,y,z=row['x'],row['y'],row['z']
        side=-1 if x<plane-.65 else 1 if x>plane+.65 else None
        if side is not None:
            if last_side is not None and side!=last_side:events.append({'t':row['t'],'direction':side})
            last_side=side
        angles=[math.radians(row[k]) for k in ('roll','pitch','yaw')]
        rotated=corners @ rotation(angles).T
        if x>1.5:surface.append(z+float(rotated[:,2].min()))
        if abs(x-plane)<.65:
            yaw,pitch,roll=map(math.radians,(row['yaw'],row['pitch'],row['roll']))
            hy=.30*abs(math.cos(yaw))+.60*abs(math.sin(yaw))
            hz=.25+.60*abs(math.sin(pitch))+.30*abs(math.sin(roll))
            gaps.append(min(y-hy-(red[1]+.08),(green[1]-.08)-(y+hy),z-hz-(top[2]+.04),1.6-(z+hz)))
    decisions=[json.loads(s) for s in (episode/'decisions.jsonl').read_text().splitlines()]
    checkpoints=[];previous=0
    for index,row in enumerate(decisions):
        obs=row.get('observation') or {};g=obs.get('mission_guard') or {}
        count=int(g.get('blue_hover_checkpoints') or 0)
        if count>previous:
            p=obs['pose'];o=p['origin'];a=math.radians(o[3])
            point=np.array([o[0]+math.cos(a)*p['x']-math.sin(a)*p['y'],
                            o[1]+math.sin(a)*p['x']+math.cos(a)*p['y'],o[2]+p['z']])
            stamps=set()
            for entry in decisions[max(0,index-3):index+1]:
                v=entry['observation']
                assessment = v.get('visual_assessment', {}).get('blue_drum') or {}
                centre = assessment.get('center') or []
                if (assessment.get('visible') and assessment.get('overhead')
                        and assessment.get('certainty') == 'high' and len(centre) == 2
                        and max(abs(c-.5) for c in centre) <= .12):
                    stamps.add(assessment['stamp'])
                if v.get('primary_vision'):
                    continue
                for camera,ds in v.get('detections',{}).items():
                    if not camera.startswith('down'):continue
                    for d in ds:
                        b=d.get('bbox')
                        if (d.get('class')=='blue_drump' and b and (d.get('conf') or 0)>=.6
                                and abs((b[0]+b[2])/2-.5)<=.12 and abs((b[1]+b[3])/2-.5)<=.12):
                            stamp=v.get('detection_stamps',{}).get(camera)
                            if stamp is not None:stamps.add(stamp)
            distance=float(np.linalg.norm(point[:2]-blue[:2]))
            checkpoints.append({'number':count,'seq':row['seq'],'map_position':point.tolist(),
                'distance_to_actual_blue_xy_m':distance,'distinct_down_frames':len(stamps),
                'verified':distance<=.35 and abs(point[2]-.2)<=.1 and len(stamps)>=2})
            previous=count
    meta=json.loads((episode/'meta.json').read_text())
    passed=(len(events)==3 and [e['direction'] for e in events]==[1,-1,1]
            and gaps and min(gaps)>0 and surface and min(surface)>0
            and len(checkpoints)==2 and all(c['verified'] for c in checkpoints)
            and meta.get('result',{}).get('status')=='success')
    return {'audit_only':True,'scene':str(scene),'episode':str(episode),'physical_cycle_verified':bool(passed),
            'gate_crossing_events':events,'minimum_gate_clearance_m':min(gaps) if gaps else None,
            'minimum_physical_body_depth_below_surface_m':min(surface) if surface else None,
            'blue_hover_checkpoints':checkpoints,'mission_result':meta.get('result')}


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--scene',type=Path,required=True);p.add_argument('--poses',type=Path,required=True)
    p.add_argument('--episode',type=Path,required=True);p.add_argument('--report',type=Path,required=True)
    args=p.parse_args();report=audit(args.scene,args.poses,args.episode)
    args.report.write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))
