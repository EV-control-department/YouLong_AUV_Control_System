#!/usr/bin/env python3
"""Capture matched Stonefish RGB/instance images and export YOLO instance polygons."""
import argparse
from collections import Counter, deque
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from labels import polygons

REPO = Path(__file__).resolve().parents[2]
BIN = REPO/'workspace_sim/install/stonefish_ros2/lib/stonefish_ros2/stonefish_simulator'


def image_array(msg):
    if msg.encoding not in ('rgb8', 'bgr8', 'mono16', '16UC1'):
        raise ValueError('Unsupported image encoding: '+msg.encoding)
    is_mask = msg.encoding in ('mono16', '16UC1')
    dtype = np.dtype('>u2' if msg.is_bigendian else '<u2') if is_mask else np.uint8
    channels = 1 if is_mask else 3
    itemsize = np.dtype(dtype).itemsize
    rows = np.frombuffer(msg.data, dtype=dtype).reshape(msg.height, msg.step//itemsize)
    array = rows[:, :msg.width*channels].reshape((msg.height,msg.width) if is_mask else (msg.height,msg.width,3)).copy()
    return cv2.cvtColor(array,cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else array


def stamp(msg):
    return msg.header.stamp.sec+msg.header.stamp.nanosec/1e9


class Camera(Node):
    def __init__(self):
        super().__init__('sauvc_dataset_capture')
        self.rgb, self.masks = deque(maxlen=8), deque(maxlen=8)
        self.publisher = self.create_publisher(Odometry, '/dataset/pose', 10)
        self.create_subscription(Image, '/dataset/rgb/image_color', lambda m:self.rgb.append((time.monotonic(),m)), qos_profile_sensor_data)
        self.create_subscription(Image, '/dataset/instance/image_raw', lambda m:self.masks.append((time.monotonic(),m)), qos_profile_sensor_data)

    def move(self, eye, target, rng):
        forward = np.array(target)-eye
        forward /= np.linalg.norm(forward)
        right = np.cross(forward, [0,0,-1.])
        if np.linalg.norm(right) < .01:
            right = np.array([1.,0,0])
        right /= np.linalg.norm(right)
        down = np.cross(forward, right)
        rotation = Rotation.from_matrix(np.column_stack([right,down,forward]))
        rotation = rotation * Rotation.from_euler('z', rng.uniform(-.12,.12))
        q = rotation.as_quat()
        msg = Odometry()
        msg.header.frame_id = 'world_ned'
        msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = map(float,eye)
        msg.pose.pose.orientation.x, msg.pose.pose.orientation.y, msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = map(float,q)
        start=time.monotonic()
        # Repeat pose, then accept only messages rendered well after the last move.
        while time.monotonic()-start < .13:
            self.publisher.publish(msg)
            rclpy.spin_once(self,timeout_sec=.01)
        after=time.monotonic()
        deadline=after+5
        while time.monotonic()<deadline:
            rclpy.spin_once(self,timeout_sec=.02)
            candidates=[(a,b) for ta,a in self.rgb for tb,b in self.masks
                        if ta>after and tb>after and abs(stamp(a)-stamp(b))<.025]
            if candidates:
                rgb, mask=candidates[-1]
                return image_array(rgb), image_array(mask), rotation.as_matrix(), [stamp(rgb),stamp(mask)]
        raise TimeoutError('No synchronized RGB/instance camera pair within 5 s')




def sample_view(inst,rng):
    target=np.array(inst['center'])
    cid=inst['class_id']
    if cid in (0,4,10):
        # Both oblique and downward inspection, while remaining inside pool bounds.
        angle=rng.uniform(0,2*math.pi)
        distance=rng.uniform(.15,1.9) if cid!=10 else rng.uniform(.12,.5)
        eye=target+[distance*math.cos(angle),distance*math.sin(angle),-rng.uniform(.3,1.0)]
    elif cid==8:
        angle=rng.uniform(0,2*math.pi)
        distance=rng.uniform(.15,1.1)
        eye=target+[distance*math.cos(angle),distance*math.sin(angle),rng.uniform(-.3,.15)]
    elif cid==9:
        eye=target+[rng.uniform(-1.2,1.2),rng.uniform(-1.2,1.2),rng.uniform(.2,1.)]
    else:
        angle=rng.uniform(0,2*math.pi)
        distance=rng.uniform(.5,4.0) if cid in (2,3,6) else rng.uniform(.3,2.8)
        eye=target+[distance*math.cos(angle),distance*math.sin(angle),rng.uniform(-.45,.4)]
    eye=np.clip(eye,[.25,-7.6,.12],[24.7,7.6,1.15])
    floor=1.2+.4*(1-abs(2*eye[0]/25-1))
    eye[2]=min(eye[2],floor-.16)
    # Move the target off image centre, so training is not biased to centred objects.
    target+=rng.normal(0, max(.015,np.linalg.norm(eye-target)*.12),3)
    return eye,target


def calibrate(mask,instances,eye,rotation):
    """Verify engine IDs independently from spatial projection of object centres."""
    f=640/(2*math.tan(math.radians(40)))
    matches=[]
    for inst in instances:
        p=rotation.T@(np.array(inst['center'])-eye)
        if p[2]<=.03:
            continue
        x,y=f*p[0]/p[2]+320,f*p[1]/p[2]+240
        if not (5<x<635 and 5<y<475):
            continue
        patch=mask[max(0,int(y)-5):int(y)+6,max(0,int(x)-5):int(x)+6]
        if np.any(patch==inst['render_id']):
            matches.append(inst['name'])
    return matches


def stop(process):
    if process and process.poll() is None:
        os.killpg(process.pid, signal.SIGTERM)
        try:process.wait(timeout=8)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid,signal.SIGKILL)
            process.wait()


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--dataset',type=Path,default=REPO/'datasets/sauvc_segment_v1')
    parser.add_argument('--per-layout',type=int,default=220)
    parser.add_argument('--layouts',type=int,nargs='*')
    args=parser.parse_args()
    out=args.dataset.resolve()
    layouts=sorted((out/'scenes').glob('layout_*'))
    if args.layouts is not None:layouts=[p for p in layouts if int(p.name.split('_')[1]) in args.layouts]
    rclpy.init()
    node=Camera()
    process=None
    totals=Counter()
    try:
        for folder in layouts:
            info=json.loads((folder/'instances.json').read_text())
            layout=info['layout'];split=info['split']
            rng=np.random.default_rng(info['seed'])
            for sub in ['images','labels','masks','metadata','previews']:(out/sub/split).mkdir(parents=True,exist_ok=True)
            logfile=open(folder/'runtime.log','w')
            process=subprocess.Popen([str(BIN),str(folder)+'/',str(folder/'capture.scn'),'120','960','640','low'],
                                     stdout=logfile,stderr=subprocess.STDOUT,start_new_session=True)
            deadline=time.monotonic()+60
            node.rgb.clear();node.masks.clear()
            while not(node.rgb and node.masks):
                if process.poll() is not None:raise RuntimeError(f'Stonefish failed: {folder}/runtime.log')
                if time.monotonic()>deadline:raise TimeoutError(f'Camera startup timeout: {folder}/runtime.log')
                rclpy.spin_once(node,timeout_sec=.1)
            accepted=0;attempt=0;calibration=set();counts=Counter()
            while accepted<args.per_layout and attempt<args.per_layout*5:
                inst=info['instances'][attempt%len(info['instances'])]
                eye,target=sample_view(inst,rng)
                rgb,mask,rotation,stamps=node.move(eye,target,rng)
                attempt+=1
                if attempt<=3:
                    cv2.imwrite(str(folder/f'diagnostic_{attempt}_rgb.jpg'),rgb)
                    cv2.imwrite(str(folder/f'diagnostic_{attempt}_mask.png'),mask)
                    ids,n=np.unique(mask,return_counts=True)
                    print('DIAGNOSTIC '+json.dumps({'target':inst['name'],'eye':eye.tolist(),'ids':dict(zip(map(int,ids),map(int,n)))}),flush=True)
                calibration.update(calibrate(mask,info['instances'],eye,rotation))
                labels,annotations=polygons(mask,info['instances'])
                # Include limited genuine background images, without hiding visible labels.
                if not labels and attempt%12!=0:continue
                if accepted==0 and not calibration:
                    if attempt>20:raise RuntimeError('Render ID calibration failed; refusing incorrect labels')
                    continue
                name=f'l{layout:02d}_{accepted:05d}'
                cv2.imwrite(str(out/'images'/split/(name+'.jpg')),rgb,[cv2.IMWRITE_JPEG_QUALITY,94])
                cv2.imwrite(str(out/'masks'/split/(name+'.png')),mask)
                (out/'labels'/split/(name+'.txt')).write_text('\n'.join(labels)+ ('\n' if labels else ''))
                metadata={'layout':layout,'seed':info['seed'],'target':inst['name'],'eye':eye.tolist(),
                          'rotation_camera_to_ned':rotation.tolist(),'rgb_mask_stamps':stamps,'instances':annotations}
                (out/'metadata'/split/(name+'.json')).write_text(json.dumps(metadata)+'\n')
                if accepted%35==0:
                    preview=rgb.copy()
                    for a in annotations:
                        x1,y1,x2,y2=a['bbox'];cv2.rectangle(preview,(x1,y1),(x2,y2),(0,255,0),1)
                        cv2.putText(preview,a['name'],(x1,max(12,y1)),cv2.FONT_HERSHEY_SIMPLEX,.35,(0,255,255),1)
                    cv2.imwrite(str(out/'previews'/split/(name+'.jpg')),preview)
                counts.update(a['class_id'] for a in annotations)
                accepted+=1
                if accepted%25==0:print(json.dumps({'layout':layout,'split':split,'images':accepted,'attempts':attempt,'counts':dict(counts)}),flush=True)
            stop(process);process=None;logfile.close()
            if accepted<args.per_layout:raise RuntimeError('Unable to capture requested sample count')
            # Verify all observed target IDs against geometric projections, not only global ID presence.
            report={'layout':layout,'images':accepted,'attempts':attempt,'class_instances':dict(counts),
                    'geometric_id_checks':sorted(calibration),'engine':'Stonefish 1.6','split':split}
            (folder/'capture_report.json').write_text(json.dumps(report,indent=2)+'\n')
            totals.update(counts)
            print('LAYOUT COMPLETE '+json.dumps(report),flush=True)
        print('CAPTURE COMPLETE '+json.dumps(dict(totals)),flush=True)
    finally:
        stop(process)
        node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
