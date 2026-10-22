#!/usr/bin/env python3
"""Check trained segmentation through real AUV cameras and the deployed ROS node.

Requires run_sim.sh in the same ROS domain. Respawns the simulated AUV only;
this is a perception probe, not an autonomous navigation test.
"""
import json
import os
from pathlib import Path
import time
import urllib.request

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from uv_msgs.msg import DetectionArray, PoseInfo
from stonefish_ros2.srv import Respawn

REPO=Path(__file__).resolve().parents[2]
OUT=REPO/'datasets/sauvc_segment_v1/runtime'


class Observer(Node):
    def __init__(self):
        super().__init__('segment_live_verification')
        self.detections=[];self.geometry=[]
        self.pose_messages=0
        self.create_subscription(PoseInfo,'/basic_motion/pose_info',
            lambda _:setattr(self,'pose_messages',self.pose_messages+1),10)
        self.create_subscription(String,'/perception/instance_geometry',lambda m:self.geometry.append((time.monotonic(),json.loads(m.data))),10)
        for camera in ['front_left','front_right','down_left','down_right']:
            self.create_subscription(DetectionArray,'/perception/detection/'+camera,
                lambda m:self.detections.append((time.monotonic(),m)),10)
        self.client=self.create_client(Respawn,'/stonefish_ros2/respawn_robot')

    def spin(self,seconds):
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:rclpy.spin_once(self,timeout_sec=.05)

    def pose(self,xyz):
        request=Respawn.Request();request.name='GIRONA500'
        request.origin.position.x,request.origin.position.y,request.origin.position.z=map(float,xyz)
        request.origin.orientation.w=1.
        future=self.client.call_async(request)
        rclpy.spin_until_future_complete(self,future,timeout_sec=10)
        if not future.done() or not future.result().success:raise RuntimeError('Simulated AUV respawn failed')
        self.spin(6)
        self.detections.clear();self.geometry.clear()
        self.spin(4)
        counts={};channels=set();geometry_counts={};by_camera={};gate_pair_frames=0
        for _,message in self.detections:
            channels.add(message.camera_name)
            for d in message.detections:counts[str(d.class_id)]=counts.get(str(d.class_id),0)+1
        for _,message in self.geometry:
            camera=message['camera']
            camera_counts=by_camera.setdefault(camera,{})
            for instance in message['instances']:
                name=instance['class'];geometry_counts[name]=geometry_counts.get(name,0)+1
                camera_counts[name]=camera_counts.get(name,0)+1
            names={item['class'] for item in message['instances']}
            if camera.startswith('front') and {'gate_red_stick','gate_green_stick'}<=names:
                gate_pair_frames+=1
        return {'pose_ned':list(xyz),'channels':sorted(channels),'detection_messages':len(self.detections),
                'detections_by_class':counts,'mask_geometry_by_class':geometry_counts,
                'mask_geometry_by_camera':by_camera,'front_gate_pair_frames':gate_pair_frames}


def save_stream(camera,name):
    port=os.environ.get('YOULONG_MJPEG_PORT','8091')
    with urllib.request.urlopen('http://127.0.0.1:'+port+'/'+camera+'_annotated',timeout=15) as response:
        buffer=b''
        while len(buffer)<8_000_000:
            buffer+=response.read(8192)
            start=buffer.find(b'\xff\xd8');end=buffer.find(b'\xff\xd9',max(0,start))
            if start>=0 and end>start:
                (OUT/name).write_bytes(buffer[start:end+2]);return
    raise RuntimeError('No annotated JPEG received')


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    rclpy.init();node=Observer()
    try:
        if not node.client.wait_for_service(timeout_sec=90):raise TimeoutError('Simulator respawn service unavailable')
        node.spin(5)
        gate=node.pose((13.2,0,.85))
        save_stream('front','live_gate_seg.jpg')
        blue=node.pose((24.1,-4.8,.2))
        save_stream('down','live_blue_drum_seg.jpg')
        report={'gate':gate,'blue_drum':blue,
                'gate_both_post_masks':gate['front_gate_pair_frames']>0,
                'blue_drum_mask':any(counts.get('blue_drump',0)>0 for camera,counts in blue['mask_geometry_by_camera'].items() if camera.startswith('down')),
                'four_camera_channels':len(set(gate['channels'])|set(blue['channels']))==4,
                'valid_pose_received':node.pose_messages>0,
                'scope':'real Stonefish AUV cameras -> camera_relay -> vision -> ROS detections and mask geometry; scripted respawn, no autonomous task'}
        (OUT/'live_verification.json').write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps(report,indent=2),flush=True)
        node.pose((13.2,0,.85))
        if not all(report[k] for k in ['gate_both_post_masks','blue_drum_mask','four_camera_channels','valid_pose_received']):
            raise RuntimeError('Live perception checks incomplete; inspect report and images')
    finally:
        node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
