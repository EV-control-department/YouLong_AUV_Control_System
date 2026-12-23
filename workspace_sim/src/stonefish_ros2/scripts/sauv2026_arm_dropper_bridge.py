#!/usr/bin/env python3
"""ROS 2 linkage & permanent-magnet bridge for 2026SAUV Stonefish test scene.

What it does:
  1. Keeps the end-effector SuctionCup ALWAYS ON to emulate the permanent
     neodymium magnet (not an electromagnet).
  2. Couples a single servo command (/sauv2026/cmd/mechanism_servo, Float64 in [0, 1])
     to the four-bar arm linkage AND the dropper baffle/pushrod:
       - 0.0: arm stowed, dropper baffle closed
       - 1.0: arm swung down (magnet stays level), dropper baffle open
  3. Smoothly ramps commands at 50 Hz AND uses live feedback from /sauv2026/servos
     as a "virtual pin joint" so ArmLink1 and ArmLink2 stay tightly locked to
     ArmLink3's actual angle throughout the entire stroke (no link drift/split!).
  4. Forwards /sauv2026/cmd/indicator_light (Bool) to Stonefish's LightService.
"""

import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64
from std_srvs.srv import SetBool


class Sauv2026ArmDropperBridge(Node):
    def __init__(self):
        super().__init__("sauv2026_arm_dropper_bridge")

        # Coupled joint stroke parameters (match sauv2026_robot.scn limits)
        self.declare_parameter("arm_swing_rad", -1.45)        # ArmLink3 & ArmLink1 angle at cmd=1.0
        self.declare_parameter("baffle_open_rad", 1.35)       # DropperBaffle angle at cmd=1.0
        self.declare_parameter("pushrod_stroke_m", 0.035)     # DropperPushrod slide at cmd=1.0
        self.declare_parameter("servo_speed_per_sec", 0.65)   # Full stroke in ~1.5 s (keeps all links synced)

        self.arm_swing = float(self.get_parameter("arm_swing_rad").value)
        self.baffle_open = float(self.get_parameter("baffle_open_rad").value)
        self.pushrod_stroke = float(self.get_parameter("pushrod_stroke_m").value)
        self.servo_speed = max(0.05, float(self.get_parameter("servo_speed_per_sec").value))

        # Smooth ramp state
        self._target_u = 0.0
        self._current_u = 0.0
        self._arm3_actual = None

        # Publishers to Stonefish joint subscribers
        self.pub_arm3 = self.create_publisher(Float64, "/sauv2026/joint/arm_link3", 10)
        self.pub_arm2 = self.create_publisher(Float64, "/sauv2026/joint/arm_link2", 10)
        self.pub_arm1 = self.create_publisher(Float64, "/sauv2026/joint/arm_link1", 10)
        self.pub_baffle = self.create_publisher(Float64, "/sauv2026/joint/dropper_baffle", 10)
        self.pub_pushrod = self.create_publisher(Float64, "/sauv2026/joint/dropper_pushrod", 10)

        # Subscribe to Stonefish servo feedback for virtual-pin synchronization
        self.create_subscription(JointState, "/sauv2026/servos", self._on_servo_state, 10)

        # Unified single-servo command input (0.0 = stowed/closed, 1.0 = deployed/open)
        self.create_subscription(Float64, "/sauv2026/cmd/mechanism_servo", self._on_servo_cmd, 10)

        # Indicator light convenience topic -> Stonefish SetBool service
        self.light_cli = self.create_client(SetBool, "/sauv2026/indicator_light/set_enabled")
        self.create_subscription(Bool, "/sauv2026/cmd/indicator_light", self._on_light_cmd, 10)

        # Permanent magnet emulation: keep SuctionCup enabled automatically
        self.magnet_cli = self.create_client(SetBool, "/sauv2026/magnet/set_enabled")
        self._magnet_enabled_once = False
        self._magnet_timer = self.create_timer(1.0, self._ensure_permanent_magnet_on)

        # 50 Hz synchronized ramp & virtual-pin loop
        self._dt = 0.02
        self._control_timer = self.create_timer(self._dt, self._control_step)

        self.get_logger().info(
            "2026SAUV bridge ready (50 Hz ramp + virtual-pin lock). "
            "Publish Float64 [0..1] to /sauv2026/cmd/mechanism_servo "
            "and Bool to /sauv2026/cmd/indicator_light. Permanent magnet will auto-enable."
        )

    def _ensure_permanent_magnet_on(self):
        if self._magnet_enabled_once:
            return
        if not self.magnet_cli.service_is_ready():
            return
        req = SetBool.Request()
        req.data = True
        future = self.magnet_cli.call_async(req)
        future.add_done_callback(self._on_magnet_response)

    def _on_magnet_response(self, future):
        try:
            res = future.result()
            if res.success:
                self._magnet_enabled_once = True
                self.get_logger().info("Permanent magnet emulation enabled (SuctionCup ON).")
        except Exception as exc:
            self.get_logger().warn(f"Failed to enable permanent magnet: {exc}")

    def _on_servo_state(self, msg: JointState):
        for name, pos in zip(msg.name, msg.position):
            if name.endswith("ArmLink3Joint"):
                self._arm3_actual = float(pos)
                break

    def _on_servo_cmd(self, msg: Float64):
        self._target_u = max(0.0, min(1.0, float(msg.data)))
        self.get_logger().info(
            f"target servo={self._target_u:.2f} -> arm={math.degrees(self._target_u * self.arm_swing):+.1f} deg, "
            f"baffle={math.degrees(self._target_u * self.baffle_open):+.1f} deg"
        )

    def _control_step(self):
        # Smooth rate-limited ramp so heavy ArmLink3 and light ArmLink1 never race apart
        max_step = self.servo_speed * self._dt
        err = self._target_u - self._current_u
        if abs(err) <= max_step:
            self._current_u = self._target_u
        else:
            self._current_u += math.copysign(max_step, err)

        arm3_target = self._current_u * self.arm_swing
        # Virtual-pin lock: slave ArmLink1 & ArmLink2 to ArmLink3's live measured angle if available
        arm_ref = self._arm3_actual if self._arm3_actual is not None else arm3_target
        # Blend slightly toward target so there's zero steady-state offset
        arm_slave = 0.7 * arm_ref + 0.3 * arm3_target

        self.pub_arm3.publish(Float64(data=arm3_target))
        self.pub_arm1.publish(Float64(data=arm_slave))
        self.pub_arm2.publish(Float64(data=-arm_slave))
        self.pub_baffle.publish(Float64(data=self._current_u * self.baffle_open))
        self.pub_pushrod.publish(Float64(data=self._current_u * self.pushrod_stroke))

    def _on_light_cmd(self, msg: Bool):
        if not self.light_cli.service_is_ready():
            self.get_logger().warn("Indicator light service not ready yet.")
            return
        req = SetBool.Request()
        req.data = bool(msg.data)
        self.light_cli.call_async(req)


def main():
    rclpy.init()
    node = Sauv2026ArmDropperBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
