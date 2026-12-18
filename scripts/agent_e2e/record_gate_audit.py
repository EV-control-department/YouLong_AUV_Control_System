"""Read-only telemetry audit, kept separate from all agent inputs."""
import argparse,json,math,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from uv_msgs.msg import PoseInfo

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--output',type=Path,required=True)
parser.add_argument('--duration',type=float,default=1000)
args=parser.parse_args()
args.output.parent.mkdir(parents=True,exist_ok=True)
rclpy.init()
node=Node('gate_verification_audit')
out=args.output.open('x',buffering=1)
last=0.0

def received(m):
 global last
 now=time.monotonic()
 if now-last < .15:return
 last=now
 a=math.radians(m.origin_yaw)
 row={'t':time.time(),'x':m.origin_x+math.cos(a)*m.robot_x-math.sin(a)*m.robot_y,
      'y':m.origin_y+math.sin(a)*m.robot_x+math.cos(a)*m.robot_y,
      'z':m.origin_z+m.robot_z,'yaw':(m.origin_yaw+m.robot_yaw+180)%360-180,
      'roll':m.robot_roll,'pitch':m.robot_pitch}
 out.write(json.dumps(row)+'\n')
node.create_subscription(PoseInfo,'/basic_motion/pose_info',received,10)
try:
 end=time.monotonic()+args.duration
 while rclpy.ok() and time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.1)
finally:
 out.close();node.destroy_node()
 if rclpy.ok():rclpy.shutdown()
