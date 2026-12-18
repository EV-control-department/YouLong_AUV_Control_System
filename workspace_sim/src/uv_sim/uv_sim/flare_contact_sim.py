"""Relay actual Stonefish contact markers as coordinate-free ordered contact events."""
import json
import math
import time
import uuid
from collections import deque
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker


class FlareContactSim(Node):
    def __init__(self):
        super().__init__('flare_contact_sim')
        self.session=uuid.uuid4().hex;self.events=deque(maxlen=128);self.last={};self.count=0
        self.pub=self.create_publisher(String,'/sim/flare_contacts',10)
        for color in ('blue','red','yellow','orange'):
            for body in ('pole','ball') if color!='orange' else ('pole',):
                self.create_subscription(Marker,f'/sim/contact/{color}/{body}',
                                         lambda msg,c=color,b=body:self.contact(msg,c,b),10)
        self.create_timer(.2,self.publish)

    def contact(self,msg,color,body):
        if len(msg.points)!=2 or msg.action!=Marker.ADD:return
        force=math.dist((msg.points[0].x,msg.points[0].y,msg.points[0].z),
                        (msg.points[1].x,msg.points[1].y,msg.points[1].z))
        if not math.isfinite(force) or force<=1e-6:return
        now=time.time()
        # Continuous resting contact is one event; a new event needs a contact-free gap.
        previous=self.last.get(color,0);self.last[color]=now
        if now-previous<1.:return
        self.count+=1
        self.events.append({'id':self.count,'t':now,'color':color,'body':body,'force_n':round(force,3)})
        self.publish()

    def publish(self):
        self.pub.publish(String(data=json.dumps({'session':self.session,'stamp':time.time(),
                                                'events':list(self.events)})))


def main(args=None):
    rclpy.init(args=args);node=FlareContactSim()
    try:rclpy.spin(node)
    finally:node.destroy_node();rclpy.shutdown()
