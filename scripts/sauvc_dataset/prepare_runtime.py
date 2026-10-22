#!/usr/bin/env python3
"""Compose the detailed arena with the existing AUV and unobstructed down cameras."""
import copy
import os
from pathlib import Path
import xml.etree.ElementTree as ET

REPO=Path(__file__).resolve().parents[2]
ARENA=REPO/'sauvc_stonefish/sauvc_stonefish/data'
DATA=REPO/'workspace_sim/src/stonefish_ros2/Data'


def expand(path,base):
    result=[]
    for element in ET.parse(path).getroot():
        if element.tag=='include':
            result.extend(expand(base/element.get('file'),base))
        else:
            element=copy.deepcopy(element)
            for item in element.iter():
                for key in ('filename','texture','normal_map'):
                    value=item.get(key)
                    if value and not Path(value).is_absolute():item.set(key,str(base/value))
            result.append(element)
    return result


def main():
    root=ET.Element('scenario')
    for item in expand(ARENA/'scenarios/finals.scn',ARENA):root.append(item)
    materials=root.find('materials')
    for name,density in [('Neutral','1000'),('Fiberglass','1600')]:
        ET.SubElement(materials,'material',name=name,density=density,restitution='.1')
    friction=materials.find('friction_table')
    names=[m.get('name') for m in materials.findall('material')]
    existing={(f.get('material1'),f.get('material2')) for f in friction}
    for i,a in enumerate(names):
        for b in names[i:]:
            if (a,b) not in existing and (b,a) not in existing:
                ET.SubElement(friction,'friction',material1=a,material2=b,static='.4',dynamic='.25')
    looks=ET.SubElement(root,'looks')
    for name,rgb in [('white','.9 .9 .9'),('yellow','.9 .8 .1'),('duct','.3 .3 .3'),('propeller','.2 .2 .2')]:
        ET.SubElement(looks,'look',name=name,rgb=rgb,roughness='.4')
    include=ET.SubElement(root,'include',file=str(DATA/'xunyun_down_clearance_indicator.scn'))
    for name,value in [('robot_name','GIRONA500'),('robot_position',os.environ.get('YOULONG_SIM_START_POSITION','.7 0 .45')),('robot_orientation',os.environ.get('YOULONG_SIM_START_ORIENTATION','0 0 0'))]:
        ET.SubElement(include,'arg',name=name,value=value)
    # Contacts are real collision feedback. No object truth positions are published to the agent.
    for color in ('blue','red','yellow','orange'):
        for body in (('pole','ball') if color!='orange' else ('pole',)):
            entity=('orange_obstacle' if color=='orange' else 'flare_'+color) if body=='pole' else ('golf_ball_'+color)
            contact=ET.SubElement(root,'contact',name='auv_'+color+'_'+body)
            ET.SubElement(contact,'first_body',name='GIRONA500/Vehicle')
            ET.SubElement(contact,'second_body',name=entity)
            ET.SubElement(contact,'history',points='1')
            ET.SubElement(contact,'ros_publisher',topic='/sim/contact/'+color+'/'+body)
    destination=REPO/'datasets/sauvc_segment_v1/runtime/auv.scn'
    destination.parent.mkdir(parents=True,exist_ok=True)
    ET.indent(root,space='  ')
    ET.ElementTree(root).write(destination,encoding='utf-8',xml_declaration=True)
    print(destination)

if __name__=='__main__':main()
