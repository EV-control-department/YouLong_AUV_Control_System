"""Relay the MCU light byte to three Stonefish light switches (one RGB beacon)."""
import json
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import UInt8,String
from std_srvs.srv import SetBool

COLORS={1:'red',2:'green',3:'yellow'}


class IndicatorSim(Node):
    def __init__(self):
        super().__init__('indicator_sim')
        self.desired=0;self.applied={n:None for n in COLORS};self.pending={}
        self._retry_after={n:0. for n in COLORS}
        self._light_clients={n:self.create_client(SetBool,f'/auv/indicator/{name}') for n,name in COLORS.items()}
        self.status=self.create_publisher(String,'/sim/indicator_status',10)
        self.create_subscription(UInt8,'/zit6/cmd/light',self._command,10)
        self.create_timer(.05,self._tick)
        self._warned=False;self._last_status=0.;self._error=''

    def _command(self,msg):
        if msg.data not in (0,1,2,3):
            self.get_logger().warning(f'Invalid light byte: {msg.data}');return
        self.desired=int(msg.data)
        self._pump()

    def _send(self,color,on):
        if time.monotonic()<self._retry_after[color]:return
        if not self._light_clients[color].service_is_ready():return
        future=self._light_clients[color].call_async(SetBool.Request(data=on))
        self.pending[color]=(future,time.monotonic())
        future.add_done_callback(lambda f,c=color,value=on:self._done(c,value,f))

    def _done(self,color,on,future):
        if color not in self.pending or self.pending[color][0] is not future:return
        self.pending.pop(color,None)
        try:
            result=future.result()
            if result and result.success:self.applied[color]=on;self._error=''
            else:self.applied[color]=None;self._error='light service rejected'
        except Exception:self.applied[color]=None;self._error='light service failed'
        if self.applied[color] is None:self._retry_after[color]=time.monotonic()+.5
        self._pump()

    def _pump(self):
        # Coalesce rapid changes. A previous ON must finish before switching
        # it off, and all old colours must be OFF before the new one is ON.
        if self.pending:return
        off=[n for n in COLORS if n!=self.desired and self.applied[n] is not False]
        if self.desired==0:off=[n for n in COLORS if self.applied[n] is not False]
        if off:
            for n in off:self._send(n,False)
            return
        if self.desired and self.applied[self.desired] is not True:self._send(self.desired,True)

    def _tick(self):
        now=time.monotonic()
        for color,(future,sent) in list(self.pending.items()):
            if now-sent>2.:
                self.pending.pop(color,None);future.cancel();self.applied[color]=None
                self._retry_after[color]=now+.5
                self._error='light service timeout'
        self._pump()
        if not self._warned and not all(c.service_is_ready() for c in self._light_clients.values()):
            self.get_logger().info('Waiting for Stonefish indicator services (graphical indicator AUV required).')
            self._warned=True
        if now-self._last_status>=.5:
            active=[n for n,v in self.applied.items() if v is True]
            code=(active[0] if len(active)==1 else 0 if not active and all(v is False for v in self.applied.values()) else None)
            self.status.publish(String(data=json.dumps(dict(command=self.desired,applied=code,
                connected=all(c.service_is_ready() for c in self._light_clients.values()),error=self._error))))
            self._last_status=now


def main(args=None):
    rclpy.init(args=args);node=IndicatorSim()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        # Leave the graphical beacon off on a normal stop when possible.
        for c in node._light_clients.values():
            if c.service_is_ready():c.call_async(SetBool.Request(data=False))
        node.destroy_node();rclpy.try_shutdown()
