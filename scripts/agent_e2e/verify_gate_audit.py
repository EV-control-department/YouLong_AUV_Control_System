"""Offline ground-truth audit ONLY; never imported by the mission executive."""
import argparse,json,math,xml.etree.ElementTree as ET
from pathlib import Path
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--scene',type=Path,required=True)
parser.add_argument('--poses',type=Path,required=True)
parser.add_argument('--report',type=Path,required=True)
args=parser.parse_args()
root=ET.parse(args.scene).getroot()
props={n.get('name'):n for n in root.findall('static')}
def xyz(name):return [float(x) for x in props[name].find('world_transform').get('xyz').split()]
r,g,top=xyz('NavGateLeftRed'),xyz('NavGateRightGreen'),xyz('NavGateTop')
plane=(r[0]+g[0])/2
rows=[json.loads(l) for l in args.poses.read_text().splitlines()]
slab=[p for p in rows if abs(p['x']-plane)<.65]
clearances=[]
for p in slab:
 yaw,pitch,roll=map(math.radians,(p['yaw'],p['pitch'],p['roll']))
 # Conservative box envelope, intentionally larger than the profile's radius/height.
 half_y=.30*abs(math.cos(yaw))+.60*abs(math.sin(yaw))
 half_z=.25+.60*abs(math.sin(pitch))+.30*abs(math.sin(roll))
 clearances.append(min(p['y']-half_y-(r[1]+.08), (g[1]-.08)-(p['y']+half_y),
                       p['z']-half_z-(top[2]+.04), 1.6-(p['z']+half_z)))
crosses=any(a['x']<plane<=b['x'] for a,b in zip(rows,rows[1:]))
last=rows[-1] if rows else {}
surface_breach = any(p['x'] > 1.5 and p['z'] < .25 for p in rows)
passed=bool(crosses and slab and last.get('x',0)>plane+.65 and min(clearances)>0 and not surface_breach)
report={'audit_only':True,'scene':str(args.scene),'poses':str(args.poses),'gate_plane_x':plane,'physical_passage_verified':passed,'surface_breach_after_departure':surface_breach,
        'samples_in_gate_slab':len(slab),'minimum_conservative_clearance_m':min(clearances) if clearances else None,
        'last_pose':last,'gate_slab_y_range':[min(p['y'] for p in slab),max(p['y'] for p in slab)] if slab else None,
        'gate_slab_depth_range':[min(p['z'] for p in slab),max(p['z'] for p in slab)] if slab else None}
print(json.dumps(report,indent=2))
args.report.write_text(json.dumps(report,indent=2))
