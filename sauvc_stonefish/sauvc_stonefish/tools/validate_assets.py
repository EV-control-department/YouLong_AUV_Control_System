#!/usr/bin/env python3
"""Offline checks only, not a replacement for the Stonefish parser/runtime."""
from pathlib import Path
import argparse, collections, json, math, sys, xml.etree.ElementTree as ET
BASE=Path(__file__).resolve().parents[1]

def parse_obj(path):
    vertices=[];faces=[];uv=[];normals=[]
    for line in path.read_text().splitlines():
        a=line.split()
        if not a:continue
        if a[0]=='v':vertices.append(tuple(map(float,a[1:4])))
        elif a[0]=='vt':uv.append(tuple(map(float,a[1:3])))
        elif a[0]=='vn':normals.append(tuple(map(float,a[1:4])))
        elif a[0]=='f':
            assert len(a)==4, (path,'non-triangle')
            ids=[]
            for token in a[1:]:
                v,t,n=map(int,token.split('/'));assert 0<v<=len(vertices) and 0<t<=len(uv) and 0<n<=len(normals);ids.append(v-1)
            faces.append(tuple(ids))
    assert all(math.isfinite(c) for v in vertices+uv+normals for c in v)
    return vertices,faces

def sub(a,b):return tuple(x-y for x,y in zip(a,b))
def cross(a,b):return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0])
def dot(a,b):return sum(x*y for x,y in zip(a,b))
def closed_outward(v,f):
    edges=collections.defaultdict(list)
    for face in f:
        a,b,c=[v[i] for i in face];assert dot(cross(sub(b,a),sub(c,a)),cross(sub(b,a),sub(c,a)))>1e-22,'degenerate triangle'
        for x,y in zip(face,face[1:]+face[:1]):edges[tuple(sorted((x,y)))].append((x,y))
    assert all(len(a)==2 and a[0]==a[1][::-1] for a in edges.values()), 'open or inconsistently oriented collision mesh'
    # Check each connected closed component; a negative-volume component could hide in a larger positive one.
    adj=collections.defaultdict(set)
    for a,b in edges:adj[a].add(b);adj[b].add(a)
    seen=set();volumes=[]
    for start in range(len(v)):
        if start in seen:continue
        todo=[start];component=set()
        while todo:
            i=todo.pop()
            if i in component:continue
            component.add(i);todo.extend(adj[i]-component)
        seen|=component
        vol=sum(dot(v[a],cross(v[b],v[c]))/6 for a,b,c in f if a in component)
        assert vol>1e-12,('non-positive component volume',vol)
        volumes.append(vol)
    return len(volumes)

def ray_hits(v,faces,origin,direction):
    hits=[]
    for ids in faces:
        a,b,c=[v[i] for i in ids];e1,e2=sub(b,a),sub(c,a);p=cross(direction,e2);det=dot(e1,p)
        if abs(det)<1e-12:continue
        inv=1/det;tvec=sub(origin,a);u=dot(tvec,p)*inv
        if u<0 or u>1:continue
        q=cross(tvec,e1);w=dot(direction,q)*inv
        if w<0 or u+w>1:continue
        t=dot(e2,q)*inv
        if t>1e-8:hits.append(t)
    return sorted(hits)

def validate():
    manifest=json.loads((BASE/'data/manifest.json').read_text());data=BASE/'data';checks=[];physical={};total=0
    for b in manifest['bodies']:
        v,f=parse_obj(data/b['collision']);closed_outward(v,f);physical[b['name']]=(v,f);total+=len(f)
        parse_obj(data/b['visual'])
        # Inverse NED rotation must preserve exported local bounds exactly.
        inv=[(x,-y,-z) for x,y,z in v]
        mn=[min(q[i] for q in inv) for i in range(3)];mx=[max(q[i] for q in inv) for i in range(3)]
        for a,c in zip(mn+mx,sum(b['collision_local_aabb_blender'],[])):assert abs(a-c)<2e-8
    checks.append('Every physical mesh: closed, oriented, positive-volume components, finite coordinates and triangular faces')
    # Portal must have no cross-plane surface closing its centre. Cast along local +X.
    for name in ['navigation_gate','qualification_gate_0','qualification_gate_1']:
        v,f=physical[name];z=-.5 if name=='navigation_gate' else .75
        assert not ray_hits(v,f,(-2,0,z),(1,0,0)),name+' portal is blocked'
    checks.append('Navigation and qualification portal centre rays remain open')
    # Downward rays through target centres must hit internal floors below their rims, never a convex-hull lid.
    for b in manifest['bodies']:
        if b['name'].startswith('drum_'):
            assert not b['convex'];v,f=physical[b['name']];hits=ray_hits(v,f,(0,0,-.8),(0,0,1));assert hits and .75<hits[0]<.82,(b['name'],hits)
    checks.append('Four concave drum colliders: open mouths, rays hit internal bottom surfaces')
    # Static/dynamic body XML grammar and every data path, with recursive include expansion.
    def expand(path,stack=()):
        assert path not in stack,'recursive include';root=ET.parse(path).getroot();assert root.tag=='scenario'
        out=[]
        for e in root:
            if e.tag=='include':out.extend(expand(data/e.attrib['file'],stack+(path,)))
            else:out.append(e)
        return out
    for scene in ['finals','qualification','drop_test']:
        elements=expand(data/'scenarios'/(scene+'.scn'));names=[];materials=set();looks=set()
        for e in elements:
            if e.tag=='materials':materials.update(c.attrib['name'] for c in e.findall('material'))
            if e.tag=='looks':looks.update(c.attrib['name'] for c in e.findall('look'))
        assert len([e for e in elements if e.tag=='environment'])==1
        for e in elements:
            if e.tag not in ('static','dynamic'):continue
            names.append(e.attrib['name']);assert e.find('material').attrib['name'] in materials;assert e.find('look').attrib['name'] in looks
            tr=e.find('world_transform');assert len(tr.attrib['xyz'].split())==len(tr.attrib['rpy'].split())==3
            if e.attrib['type']=='model':
                for tag in ('physical','visual'):
                    node=e.find(tag);assert node is not None and node.find('origin') is not None
                    assert (data/node.find('mesh').attrib['filename']).is_file()
            elif e.tag=='dynamic':
                assert e.attrib['type']=='sphere' and e.find('dimensions') is not None and e.find('origin') is not None
                # Drop-test and golf balls must sink, rather than being accidentally buoyant.
                radius=float(e.find('dimensions').attrib['radius']);mass=float(e.find('mass').attrib['value'])
                density=float(next(x for x in elements if x.tag=='environment').find('ocean/water').attrib['density'])
                assert mass>density*(4/3)*math.pi*radius**3,(e.attrib['name'],'ball would float')
        assert len(names)==len(set(names)),('duplicate entity names',scene)
        if scene=='qualification':assert not any(x.startswith(('drum_','golf_ball','flare_','orange_','navigation_')) for x in names)
        for e in elements:
            for look in e.findall('look') if e.tag=='looks' else []:
                if 'texture' in look.attrib:assert (data/look.attrib['texture']).is_file()
    checks.append('Entry XMLs: recursive includes, unique names, material/look references, mesh and texture paths, scene separation')
    cfg=json.loads((BASE/'config/arena.json').read_text());g=cfg['gate'];v,f=physical['navigation_gate']
    # A lateral ray at mid-height must hit the two uprights at +/-clear_width/2.
    hits=ray_hits(v,f,(0,-2,-.5),(0,1,0));assert hits and abs(hits[0]-(2-g['clear_width']/2-g['post_thickness']))<1e-7
    checks.append('Gate clear width maintained at collision boundary; dynamic ball masses exceed displaced-water mass')
    report={'status':'offline_checks_passed','stonefish_runtime_tested':False,'body_count':len(manifest['bodies']),'collision_triangles':total,'checks':checks,'runtime_checks_required':['Load finals and qualification with your installed matching Stonefish/stonefish_ros2 version on Linux.','Drop-test ball must fall through blue drum opening and settle at internal floor.','Verify rod-ball stability, AUV contacts, optical appearance and camera/sonar feeds at selected timestep.']}
    print(json.dumps(report,indent=2));return report

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--write-report',action='store_true');args=parser.parse_args()
    try:
        report=validate()
        if args.write_report:(BASE/'data/validation_report.json').write_text(json.dumps(report,indent=2)+'\n')
    except (AssertionError,KeyError,FileNotFoundError,ET.ParseError) as e:print('VALIDATION FAILED:',e,file=sys.stderr);sys.exit(1)
