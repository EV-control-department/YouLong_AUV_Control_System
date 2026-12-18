#!/usr/bin/env python3
"""Deterministic Stonefish assets. Python standard library only; Blender is NOT needed."""
import argparse, collections, copy, hashlib, json, math, os, random, struct, zlib
from pathlib import Path
import xml.etree.ElementTree as ET
BASE=Path(__file__).resolve().parents[1]
PALETTE=[('white',(222,232,231)),('black',(12,17,22)),('red',(220,26,30)),('green',(15,225,43)),('blue',(21,80,218)),('yellow',(252,205,14)),('orange',(255,105,9)),('steel',(157,179,190)),('teal',(14,139,145)),('navy',(12,49,75)),('wall',(196,204,198)),('pinger',(61,65,69))]
COLORS=dict(PALETTE)

def vec(a,b):return tuple(x+y for x,y in zip(a,b))
def sub(a,b):return tuple(x-y for x,y in zip(a,b))
def cross(a,b):return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0])
def dot(a,b):return sum(x*y for x,y in zip(a,b))
def norm(a):
 l=math.sqrt(dot(a,a));return tuple(x/l for x in a) if l else (0,0,1)
def ned(p):return (p[0],-p[1],-p[2])
def depth(cfg,x):
 p=cfg['pool'];return p['end_depth']+(p['center_depth']-p['end_depth'])*(1-abs(2*x/p['length']-1))
def slope(cfg,x):
 p=cfg['pool'];return (1 if x>p['length']/2 else -1)*2*(p['center_depth']-p['end_depth'])/p['length']
def uvcolor(color):return ((list(COLORS).index(color)+.5)/len(COLORS),.5)

class Mesh:
 def __init__(self):self.v=[];self.f=[];self.uv=[]
 def face(self,ids,color='white',uv=None):
  self.f.append(tuple(ids));self.uv.append(uv if uv is not None else [uvcolor(color)]*len(ids))
 def add(self,m,offset=(0,0,0),ry=0):
  start=len(self.v);c,s=math.cos(ry),math.sin(ry)
  self.v.extend([(offset[0]+c*x+s*z,offset[1]+y,offset[2]-s*x+c*z) for x,y,z in m.v]);self.f.extend([tuple(start+i for i in f) for f in m.f]);self.uv.extend(copy.deepcopy(m.uv));return self
 def triangles(self):
  for f,uv in zip(self.f,self.uv):
   for i in range(1,len(f)-1):yield (f[0],f[i],f[i+1]),(uv[0],uv[i],uv[i+1])

def box(size,color='white',tops=None):
 x,y,z=[a/2 for a in size];m=Mesh();m.v=[(-x,-y,-z),(x,-y,-z),(x,y,-z),(-x,y,-z),(-x,-y,z),(x,-y,z),(x,y,z),(-x,y,z)]
 if tops:
  for i,h in enumerate(tops):m.v[4+i]=(m.v[4+i][0],m.v[4+i][1],h)
 for f in [(3,2,1,0),(4,5,6,7),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7)]:m.face(f,color)
 return m

def lathe(profile,n=48,color='white'):
 m=Mesh();rings=[]
 for r,z in profile:
  if r==0:rings.append([len(m.v)]);m.v.append((0,0,z))
  else:
   rings.append(list(range(len(m.v),len(m.v)+n)));m.v.extend([(r*math.cos(i*2*math.pi/n),r*math.sin(i*2*math.pi/n),z) for i in range(n)])
 for a,b in zip(rings,rings[1:]):
  if len(a)==len(b)==1:continue
  for i in range(n):
   j=(i+1)%n
   if len(a)==1:m.face((a[0],b[j],b[i]),color)
   elif len(b)==1:m.face((a[i],a[j],b[0]),color)
   else:m.face((a[i],a[j],b[j],b[i]),color)
 return m

def cylinder(r,h,color='white',n=48):return lathe([(0,-h/2),(r,-h/2),(r,h/2),(0,h/2)],n,color)
def sphere(r,color='white',n=48,rings=24):return lathe([(0,-r)]+[(r*math.sin(math.pi*i/rings),-r*math.cos(math.pi*i/rings)) for i in range(1,rings)]+[(0,r)],n,color)
def beam(a,b,r,color='steel'):
 # Map local cylinder +Z onto segment direction with an orthonormal basis.
 delta=sub(b,a);h=math.sqrt(dot(delta,delta));axis=norm(delta);u=norm(cross((0,1,0),axis));v=cross(axis,u);m=cylinder(r,h,color,24);mid=tuple((x+y)/2 for x,y in zip(a,b));m.v=[vec(mid,tuple(u[k]*x+v[k]*y+axis[k]*z for k in range(3))) for x,y,z in m.v];return m

def png(path,w,h,rows):
 def chunk(t,d):return struct.pack('!I',len(d))+t+d+struct.pack('!I',zlib.crc32(t+d)&0xffffffff)
 compressor=zlib.compressobj(6);parts=[]
 for row in rows:parts.append(compressor.compress(b'\0'+bytes(row)))
 parts.append(compressor.flush());path.write_bytes(b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',struct.pack('!2I5B',w,h,8,2,0,0,0))+chunk(b'IDAT',b''.join(parts))+chunk(b'IEND',b''))

def textures(cfg):
 p=BASE/'data/textures';p.mkdir(parents=True,exist_ok=True)
 row=b''.join(bytes(rgb)*32 for _,rgb in PALETTE);png(p/'palette.png',len(COLORS)*32,32,(row for _ in range(32)))
 # Deterministic 1m repeat texture for walls. 100mm tiles with ~3mm grout.
 def mosaic_rows(w,h,L,W,lanes=False):
  for iy in range(h):
   y=W*(h-iy-.5)/h-W/2;row=bytearray()
   for ix in range(w):
    x=L*(ix+.5)/w;tx,ty=math.floor(x*10),math.floor((y+W/2)*10);g=(x*10)%1<.03 or ((y+W/2)*10)%1<.03
    s=((tx*73+ty*151+tx*ty*17)%31)-15
    rgb=(159,203,211) if g else (max(0,57+s),max(0,151+s),max(0,183+s))
    if lanes and cfg['pool']['lane_markings']:
     for lane in (-6,-3,0,3,6):
      if (abs(y-lane)<.10 and .7<x<L-.7) or ((abs(x-.7)<.08 or abs(x-(L-.7))<.08) and abs(y-lane)<.5):rgb=COLORS['navy'];break
    row.extend(rgb)
   yield row
 png(p/'pool_floor.png',4000,2560,mosaic_rows(4000,2560,cfg['pool']['length'],cfg['pool']['width'],True))
 png(p/'pool_tile.png',256,256,mosaic_rows(256,256,1,1))

class Body:
 def __init__(self,name,anchor,visual,physical=None,material='PVC',texture='palette',convex=False,semantic=0,scenes=('finals','qualification'),dynamic=False,radius=None,mass=None):
  self.name=name;self.anchor=tuple(anchor);self.visual=visual;self.physical=physical or visual;self.material=material;self.texture=texture;self.convex=convex;self.semantic=semantic;self.scenes=scenes;self.dynamic=dynamic;self.radius=radius;self.mass=mass

def build(cfg):
 bodies=[];p=cfg['pool'];L,W=p['length'],p['width'];half=L/2;th=p['wall_thickness'];bottom=-p['center_depth']-p['floor_thickness_min']
 def add(*a,**kw):b=Body(*a,**kw);bodies.append(b);return b
 # Two closed convex wedges, with upper surfaces meeting exactly at x=L/2.
 for j,(xa,xb) in enumerate(((0,half),(half,L))):
  anchor=((xa+xb)/2,0,bottom);za=-depth(cfg,xa)-bottom;zb=-depth(cfg,xb)-bottom
  m=box((xb-xa,W,0),tops=[za,zb,zb,za]);v=copy.deepcopy(m)
  for f,uv in zip(v.f,v.uv):
   uv[:]=[((v.v[i][0]+anchor[0])/L,(v.v[i][1]+W/2)/W) for i in f]
  add('pool_floor_'+str(j),anchor,v,m,'Concrete','pool_floor',True,1)
 for name,anc,size in [('north',(L/2,W/2+th/2,(-p['center_depth']+.18)/2),(L,th,p['center_depth']+.18)),('south',(L/2,-W/2-th/2,(-p['center_depth']+.18)/2),(L,th,p['center_depth']+.18)),('start',(-th/2,0,(-p['center_depth']+.18)/2),(th,W+2*th,p['center_depth']+.18)),('target',(L+th/2,0,(-p['center_depth']+.18)/2),(th,W+2*th,p['center_depth']+.18))]:
  v=box(size);ph=copy.deepcopy(v)
  for face,uv in zip(v.f,v.uv):
   coords=[v.v[i] for i in face];rangex=max(q[0] for q in coords)-min(q[0] for q in coords);uv[:]=[(q[0]+anc[0] if rangex>1e-6 else q[1]+anc[1],q[2]+anc[2]) for q in coords]
  add('pool_wall_'+name,anc,v,ph,'Concrete','pool_tile',True,2)
 # Decks cover the ocean outside pool close to arena; decorative features never cover the water.
 for name,anc,size in [('south',(L/2,-W/2-1.2,.03),(L+4,1.9,.14)),('north',(L/2,W/2+1.2,.03),(L+4,1.9,.14)),('start',(-1.2,0,.03),(1.9,W+.5,.14)),('target',(L+1.2,0,.03),(1.9,W+.5,.14))]:
  add('deck_'+name,anc,box(size,'teal'),material='Concrete',convex=True,semantic=3)
 # White coping boundaries (no faces overlap at corners).
 for name,anc,size in [('north',(L/2,W/2+.06,.17),(L-.36,.42,.14)),('south',(L/2,-W/2-.06,.17),(L-.36,.42,.14)),('start',(-.06,0,.17),(.42,W+.54,.14)),('target',(L+.06,0,.17),(.42,W+.54,.14))]:add('coping_'+name,anc,box(size,'white'),material='Concrete',convex=True,semantic=3)
 # Gate 1.5 x 1m clear opening. Stripe colors live in UVs, never layered coplanar solids.
 g=cfg['gate'];gx,gy=g['x'],g['y'];z=-depth(cfg,gx);w,h,t=g['clear_width'],g['clear_height'],g['post_thickness'];vis,phy=Mesh(),Mesh()
 for sign,color in [(1,'red'),(-1,'green')]:
  yy=sign*(w/2+t/2);phy.add(box((t,t,h+t)),(0,yy,(h+t)/2))
  for k in range(math.ceil((h+t)/.1)):
   lo=k*.1;hi=min((k+1)*.1,h+t)
   if hi>lo:vis.add(box((t,t,hi-lo),color if k%3 in (0,1) else 'black'),(0,yy,(lo+hi)/2))
  # Foot is levelled to the actual sloping floor, no buried/floating support.
  foot=box((.32,.18,.018),'black');foot.v=[(x,y,zz+slope(cfg,gx)*x) for x,y,zz in foot.v];vis.add(foot,(0,yy,.009));phy.add(foot,(0,yy,.009))
 vis.add(box((t,w,t),'black'),(0,0,h+t/2));phy.add(box((t,w,t)),(0,0,h+t/2))
 add('navigation_gate',(gx,gy,z),vis,phy,semantic=10,scenes=('finals',))
 o=cfg['orange'];x,y=o['x'],o['y'];h=depth(cfg,x);v=cylinder(o['diameter']/2,h,'orange',96);ph=cylinder(o['diameter']/2,h,'orange',32)
 add('orange_obstacle',(x,y,-h/2),v,ph,semantic=20,convex=True,scenes=('finals',))
 # Surface start frame. Modelled as static anchored ropes; not a buoyancy prediction.
 v=Mesh()
 for yy in (-.675,.675):v.add(beam((.025,yy,.025),(1.375,yy,.025),.025,'white'))
 for xx in (.025,1.375):v.add(beam((xx,-.675,.025),(xx,.675,.025),.025,'white'))
 add('start_frame',(0,0,0),v,semantic=11,scenes=('finals',))
 # Vertical flexible rods approximated as fixed rigid cylinders. Ball is a separate dynamic sphere.
 for i,f in enumerate(cfg['flares']):
  x,y,c=f['x'],f['y'],f['color'];z=-depth(cfg,x);height=cfg['flare_height'];v=Mesh();ph=Mesh()
  for mesh,n in ((v,64),(ph,24)):
   foot=cylinder(.055,.02,c,n);foot.v=[(xx,yy,zz+slope(cfg,x)*xx) for xx,yy,zz in foot.v];mesh.add(foot,(0,0,.01));mesh.add(cylinder(cfg['flare_diameter']/2,height-.02,c,n),(0,0,(height+.02)/2))
  add('flare_'+c,(x,y,z),v,ph,semantic=30+i,scenes=('finals',))
  r=cfg['golf_ball_radius'];add('golf_ball_'+c,(x,y,z+height+r+.0001),sphere(r,'white'),material='GolfBall',semantic=40+i,scenes=('finals',),dynamic=cfg['simulation']['dynamic_golf_balls'],radius=r,mass=cfg['golf_ball_mass'])
 # Hollow watertight bowl shells: outer bottom, outer wall, rim, inner wall, inner floor.
 d=cfg['drum'];r=d['diameter']/2;ri=r-d['wall_thickness'];h=d['depth'];bt=d['bottom_thickness']
 for i,dpos in enumerate(cfg['drums']):
  x,y,c=dpos['x'],dpos['y'],dpos['color'];angle=-math.atan(slope(cfg,x));v=Mesh();ph=Mesh()
  v.add(lathe([(0,0),(r,0),(r,h-.012),(r,h-.006),(r-.002,h),(ri,h),(ri-.002,h-.006),(ri,h-.012),(ri,bt),(0,bt)],96,c),ry=angle)
  ph.add(lathe([(0,0),(r,0),(r,h),(ri,h),(ri,bt),(0,bt)],48,c),ry=angle)
  add('drum_%02d_%s'%(i+1,c),(x,y,-depth(cfg,x)),v,ph,semantic=50+i,scenes=('finals',))
  if dpos.get('pinger'):
   pv=Mesh();pv.add(cylinder(.022,.075,'pinger',32),(0,0,.055),ry=angle);add('pinger_housing',(x,y,-depth(cfg,x)),pv,material='Steel',convex=True,semantic=60,scenes=('finals',))
 # Alternate qualifier scene, no finals props.
 q=cfg['qualification']
 for i,y in enumerate(q['gate_y']):
  x=q['gate_x'];dep=depth(cfg,x);v,ph=Mesh(),Mesh();w=q['clear_width'];t=.04
  for sign in (-1,1):
   yy=sign*(w/2+t/2);v.add(box((t,t,dep-.3),'white'),(0,yy,-dep/2));v.add(box((t,t,.15),'orange'),(0,yy,-.075));v.add(box((t,t,.15),'orange'),(0,yy,-dep+.075));ph.add(box((t,t,dep)),(0,yy,-dep/2))
  v.add(box((t,w+2*t,t),'white'),(0,0,.02));ph.add(box((t,w+2*t,t)),(0,0,.02))
  add('qualification_gate_'+str(i),(x,y,0),v,ph,semantic=70+i,scenes=('qualification',))
  add('qualification_start_'+str(i),(0,y,-.12),box((.012,1,.24),'yellow'),semantic=72+i,convex=True,scenes=('qualification',))
 # Optional above-water context with explicit collision, no roof to hide pool in authoring view.
 room=Mesh()
 room.add(box((L+4,.18,3.8),'wall'),(L/2,W/2+2.3,1.9))
 for x in (0,5,10,15,20,25):room.add(box((.25,.22,3.8),'white'),(x,W/2+2.12,1.9))
 for i in range(9):
  x=1.2+i*2.8;y=W/2+1.3;room.add(box((.6,.6,.07),'blue'),(x,y,.42));room.add(box((.6,.07,.55),'blue'),(x,y+.26,.72))
  for dx in (-.23,.23):
   for dy in (-.23,.23):room.add(cylinder(.015,.38,'steel',12),(x+dx,y+dy,.19))
 add('venue_context',(0,0,0),room,material='Concrete',semantic=4)
 # Ladders intrude into pool, so they retain physical collision too.
 for j,x in enumerate((2.4,21.4)):
  ladder=Mesh()
  for dx in (-.25,.25):
   pts=[(dx,-W/2-.65,.12),(dx,-W/2-.5,.6),(dx,-W/2-.25,.72),(dx,-W/2+.03,.6),(dx,-W/2+.22,.3),(dx,-W/2+.22,-.95)]
   for a,b in zip(pts,pts[1:]):ladder.add(beam(a,b,.025))
  for zz in (-.25,-.55,-.85):ladder.add(beam((-.25,-W/2+.22,zz),(.25,-W/2+.22,zz),.023))
  add('ladder_'+str(j),(x,0,0),ladder,material='Steel',semantic=5)
 return bodies

def export_obj(path,m):
 # Proper rotation Rx(pi), determinant +1: winding remains outward.
 with path.open('w') as f:
  f.write('# SAUVC mesh, local metres, NED frame; no MTL dependency\n')
  for v in m.v:f.write('v %.9f %.9f %.9f\n'%ned(v))
  triangles=list(m.triangles())
  for ids,uv in triangles:
   for u,v in uv:f.write('vt %.9f %.9f\n'%(u,v))
  for ids,_ in triangles:
   a,b,c=[ned(m.v[i]) for i in ids];n=norm(cross(sub(b,a),sub(c,a)));f.write('vn %.9f %.9f %.9f\n'%n)
  for k,(ids,_) in enumerate(triangles):f.write('f '+' '.join('%d/%d/%d'%(i+1,k*3+j+1,k+1) for j,i in enumerate(ids))+'\n')

def svec(v):return ' '.join('%.9g'%x for x in v)
def child(p,tag,**a):return ET.SubElement(p,tag,{k:str(v) for k,v in a.items()})
def write_xml(path,root):ET.indent(root,space='  ');ET.ElementTree(root).write(path,encoding='utf-8',xml_declaration=True)
def static_xml(root,b):
 e=child(root,'dynamic' if b.dynamic else 'static',name=b.name,type='sphere' if b.dynamic else 'model')
 if b.dynamic:
  e.set('physics','submerged');e.set('buoyant','true');child(e,'dimensions',radius=b.radius);child(e,'origin',xyz='0 0 0',rpy='0 0 0');child(e,'mass',value=b.mass)
 else:
  for tag,suffix in [('physical','collision'),('visual','visual')]:
   part=child(e,tag);attrs=dict(filename='meshes/%s_%s.obj'%(b.name,suffix),scale='1')
   if tag=='physical':attrs['convex']=str(b.convex).lower()
   child(part,'mesh',**attrs);child(part,'origin',xyz='0 0 0',rpy='0 0 0')
 child(e,'material',name='sauvc_'+b.material);child(e,'look',name='sauvc_'+('white' if b.dynamic else b.texture));child(e,'world_transform',xyz=svec(ned(b.anchor)),rpy='0 0 0')
 return e

def write_scenarios(cfg,bodies):
 target=BASE/'data/scenarios'
 for scene in ('finals','qualification'):
  for kind in ('environment','assets'):
   root=ET.Element('scenario')
   if kind=='environment':
    env=child(root,'environment');child(env,'ned',latitude='0',longitude='0');oc=child(env,'ocean');
    water=cfg['water'];child(oc,'water',density=water['density'],temperature=water['temperature'],jerlov=water['jerlov']);child(oc,'waves',height='0');child(oc,'particles',enabled=str(water['particles']).lower());cur=child(oc,'current',type='uniform');child(cur,'velocity',xyz=svec(water['current_ned']))
    atm=child(env,'atmosphere');child(atm,'sun',azimuth='30',elevation='65');child(atm,'conditions',temperature='25',pressure='101300',humidity='.5')
    mats=child(root,'materials')
    for name,density,restitution in [('Concrete',2400,.05),('PVC',1400,.1),('Steel',7850,.1),('GolfBall',1127,.2)]:child(mats,'material',name='sauvc_'+name,density=density,restitution=restitution)
    ft=child(mats,'friction_table')
    names=['Concrete','PVC','Steel','GolfBall']
    for i,a in enumerate(names):
     for b in names[i:]:child(ft,'friction',material1='sauvc_'+a,material2='sauvc_'+b,static='.5',dynamic='.35')
    child(root,'include',file='scenarios/%s_assets.scn'%scene)
    # Approximate indoor pool lighting, not photometric calibration.
    for ix,x in enumerate((3,9,16,23)):
     for iy,y in enumerate((-5,5)):
      li=child(root,'light',name='ceiling_%d_%d'%(ix,iy));child(li,'specs',radius='.15',illuminance='1200');child(li,'color',rgb='1 .97 .91');child(li,'world_transform',xyz=svec(ned((x,y,3.6))),rpy='0 0 0')
   else:
    looks=child(root,'looks')
    for name,filename,rough,metal in [('palette','palette.png',.38,0),('pool_floor','pool_floor.png',.3,0),('pool_tile','pool_tile.png',.3,0)]:child(looks,'look',name='sauvc_'+name,rgb='1 1 1',roughness=rough,metalness=metal,texture='textures/'+filename)
    child(looks,'look',name='sauvc_white',rgb='0.91 0.94 0.94',roughness='.32')
    for b in bodies:
     if scene in b.scenes:static_xml(root,b)
   write_xml(target/('%s_%s.scn'%(scene,kind)),root)
  # Tiny entry file: can also be replaced with your own scenario containing robot include.
  root=ET.Element('scenario');child(root,'include',file='scenarios/%s_environment.scn'%scene);write_xml(target/(scene+'.scn'),root)
 # Dynamic drop validation: a 40mm team ball starts above blue drum, useful on Linux.
 root=ET.Element('scenario');child(root,'include',file='scenarios/finals_environment.scn');d=next(d for d in cfg['drums'] if d['color']=='blue');r=.02
 b=Body('drop_test_ball',(d['x'],d['y'],-depth(cfg,d['x'])+.70),sphere(r),material='GolfBall',dynamic=True,radius=r,mass=.05)
 static_xml(root,b);write_xml(target/'drop_test.scn',root)

def validate_config(cfg):
 p=cfg['pool'];assert p['length']==25 and p['width']==16, 'Rulebook pool footprint must remain 25x16m'
 for a in cfg['flares']+cfg['drums']+[cfg['orange'],cfg['gate']]:assert 0<a['x']<p['length'] and abs(a['y'])<p['width']/2
 assert 4<=cfg['orange']['x']<=8
 assert sum(d['color']=='blue' for d in cfg['drums'])==1 and len(cfg['drums'])==4
 assert sum(d.get('pinger',False) for d in cfg['drums'])==1
 assert {f['color'] for f in cfg['flares']}=={'red','yellow','blue'}
 assert cfg['gate']['clear_width']>0 and cfg['drum']['wall_thickness']>0
 assert 0<cfg['drum']['bottom_thickness']<cfg['drum']['depth']

def manifest(cfg,bodies):
 arr=[]
 for b in bodies:
  mn=[min(v[i] for v in b.physical.v) for i in range(3)];mx=[max(v[i] for v in b.physical.v) for i in range(3)]
  arr.append({'name':b.name,'semantic_id':b.semantic,'scenes':b.scenes,'dynamic':b.dynamic,'material':'sauvc_'+b.material,'texture':b.texture,'convex':b.convex,'anchor_blender':b.anchor,'pose_ned':ned(b.anchor),'collision_local_aabb_blender':[mn,mx],'visual_triangles':sum(1 for _ in b.visual.triangles()),'collision_triangles':sum(1 for _ in b.physical.triangles()),'visual':'meshes/'+b.name+'_visual.obj','collision':'meshes/'+b.name+'_collision.obj'})
 return {'schema_version':1,'units':'metres','frame_conversion':{'matrix':[[1,0,0],[0,-1,0],[0,0,-1]],'water_z':0},'spawn_recommendation_ned':{'xyz':[.7,0,.45],'rpy':[0,0,0],'note':'Vehicle centre. Verify your vehicle extents against the starting zone and pool depth.'},'assumptions':['NED geographic origin 0,0 is a placeholder, not the venue geolocation.','Water is an infinite Stonefish ocean with physical pool walls, not a bounded CFD fluid.','Thin rods are rigid fixed obstacles; golf balls are separate submerged dynamic spheres by default.','No AUV, robot sensor, communication modem, pinger waveform, scorekeeper or gripper is supplied.','Pinger housing is geometric only; nominal 45kHz marker is metadata, not an acoustic signal.','Material, friction, lighting, Jerlov and ball-mass defaults are uncalibrated.'], 'pinger':{'body':'pinger_housing','nominal_frequency_hz':45000,'simulation':'geometry_only'},'bodies':arr}

def generate(config=None,make_textures=True):
 cfg=json.loads(Path(config or BASE/'config/arena.json').read_text());validate_config(cfg)
 for d in ['data/meshes','data/textures','data/scenarios']: (BASE/d).mkdir(parents=True,exist_ok=True)
 if make_textures:textures(cfg)
 bodies=build(cfg)
 for b in bodies:
  export_obj(BASE/'data/meshes'/(b.name+'_visual.obj'),b.visual);export_obj(BASE/'data/meshes'/(b.name+'_collision.obj'),b.physical)
 write_scenarios(cfg,bodies);(BASE/'data/manifest.json').write_text(json.dumps(manifest(cfg,bodies),indent=2)+'\n')
 return cfg,bodies

if __name__=='__main__':
 parser=argparse.ArgumentParser();parser.add_argument('--config');parser.add_argument('--skip-textures',action='store_true');args=parser.parse_args();cfg,bodies=generate(args.config,not args.skip_textures);print('Generated',len(bodies),'bodies in',BASE/'data')
