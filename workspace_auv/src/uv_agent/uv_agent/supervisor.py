"""Agent supervisor (MVP): independent watchdog for the agent process.

It is the ROS-level second line of defence (the first is hw_manager watching
``/basic_motion/heartbeat`` and the MCU's 1 s heartbeat timeout).  Two things can
go wrong and both are covered here:

1. **Process/node death** -- ``/agent/heartbeat`` stops.  After
   ``heartbeat_timeout_s`` the supervisor calls ``/basic_motion/hold``,
   ``/basic_motion/estop`` and ``/task/stop``.
2. **Mission thread hang / deadline overrun** (round-2 review finding 4) -- the
   node keeps heart-beating (it is an executor timer) but the mission thread is
   stuck in an LLM call, a skill wait, or past its own hard deadline.  So the
   supervisor also consumes ``/agent/status`` and trips FAILSAFE when the
   agent's **self-reported deadline or loop phase** is overdue.  The agent has
   an internal watchdog too; this is the independent, cross-process check.

It never writes ``/zit6/cmd/setpoint`` (single-writer rule).
"""

from __future__ import annotations

import json
import time
from dataclasses import dataclass
from typing import Mapping, Optional

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String, UInt32
from std_srvs.srv import Trigger


@dataclass
class SupervisorConfig:
    """Thresholds for :func:`evaluate_agent_status` (all seconds)."""

    mission_grace_s: float = 5.0
    skill_grace_s: float = 5.0
    thinking_stall_s: float = 40.0
    reviewing_stall_s: float = 135.0
    acting_stall_s: float = 200.0


def evaluate_agent_status(payload, config: Optional[SupervisorConfig] = None) -> Optional[str]:
    """Return a failsafe reason for a parsed ``/agent/status`` payload, or None.

    Pure function so the policy is unit-testable without ROS/spin.
    """
    cfg = config or SupervisorConfig()
    if not isinstance(payload, Mapping):
        return None
    mission = payload.get('mission')
    if not isinstance(mission, Mapping) or not mission.get('running'):
        return None
    deadline_in = mission.get('deadline_in_s')
    if deadline_in is not None and float(deadline_in) < -float(cfg.mission_grace_s):
        return (f'mission deadline exceeded by {-float(deadline_in):.1f}s '
                f'(agent still reports running)')
    active = mission.get('active_skill')
    if isinstance(active, Mapping):
        skill_deadline = active.get('deadline_in_s')
        if skill_deadline is not None and float(skill_deadline) < -float(cfg.skill_grace_s):
            name = str(active.get('name') or 'skill')
            return (f'active skill {name!r} overran its client deadline by '
                    f'{-float(skill_deadline):.1f}s')
    phase = str(mission.get('phase') or '')
    phase_age = mission.get('phase_age_s')
    if phase_age is not None:
        age = float(phase_age)
        if phase == 'thinking' and age > float(cfg.thinking_stall_s):
            return f'agent stuck in inference for {age:.1f}s'
        if phase == 'reviewing' and age > float(cfg.reviewing_stall_s):
            return f'agent stuck in visual gate review for {age:.1f}s'
        if phase == 'acting' and age > float(cfg.acting_stall_s):
            return f'agent stuck in acting phase for {age:.1f}s'
    return None


class AgentSupervisorNode(Node):
    def __init__(self):
        super().__init__('agent_supervisor')
        self.declare_parameter('heartbeat_timeout_s', 1.5)
        self.declare_parameter('recover_s', 2.0)
        self.declare_parameter('hold_service', '/basic_motion/hold')
        self.declare_parameter('estop_service', '/basic_motion/estop')
        self.declare_parameter('task_stop_service', '/task/stop')
        self.declare_parameter('mission_grace_s', 5.0)
        self.declare_parameter('skill_grace_s', 5.0)
        self.declare_parameter('thinking_stall_s', 40.0)
        self.declare_parameter('reviewing_stall_s', 135.0)
        self.declare_parameter('acting_stall_s', 200.0)

        self._last_hb = None
        self._failsafe_latched = False
        self._seen_agent = False
        self._agent_status = None
        self._agent_status_at = None
        self._trigger_clients = {}

        self.create_subscription(UInt32, '/agent/heartbeat', self._hb_cb, 10)
        self.create_subscription(String, '/agent/status', self._status_cb, 10)
        self.pub_status = self.create_publisher(String, '/supervisor/status', 10)
        self.create_timer(0.1, self._tick)

        for name in (self.get_parameter('hold_service').value,
                     self.get_parameter('estop_service').value,
                     'basic_motion/clear_estop',
                     self.get_parameter('task_stop_service').value):
            self._trigger_clients[name] = self.create_client(Trigger, name)

        self.create_service(Trigger, '/agent/estop', self._estop_cb)
        self.create_service(Trigger, '/agent/resume', self._resume_cb)
        self.get_logger().info(
            f'agent_supervisor ready (heartbeat_timeout='
            f'{self.get_parameter("heartbeat_timeout_s").value}s, '
            f'mission_grace={self.get_parameter("mission_grace_s").value}s)')

    def _hb_cb(self, _msg: UInt32):
        if not self._seen_agent:
            self.get_logger().info('agent heartbeat seen')
            self._seen_agent = True
        self._last_hb = time.monotonic()

    def _status_cb(self, msg: String):
        try:
            self._agent_status = json.loads(msg.data) if msg.data else None
        except Exception:  # noqa: BLE001 - malformed status must not kill failsafe
            self._agent_status = None
            return
        self._agent_status_at = time.monotonic()

    def _call(self, name: str, label: str):
        client = self._trigger_clients.get(name)
        if client is None:
            self.get_logger().error(f'{label}: no client for {name}')
            return
        if not client.service_is_ready():
            self.get_logger().error(f'{label}: service {name} not ready')
            return
        future = client.call_async(Trigger.Request())
        future.add_done_callback(
            lambda fut, n=name: self.get_logger().warning(
                f'{n} -> {fut.result().success if fut.result() else "no response"}'))

    def _config(self) -> SupervisorConfig:
        return SupervisorConfig(
            mission_grace_s=float(self.get_parameter('mission_grace_s').value),
            skill_grace_s=float(self.get_parameter('skill_grace_s').value),
            thinking_stall_s=float(self.get_parameter('thinking_stall_s').value),
            reviewing_stall_s=float(self.get_parameter('reviewing_stall_s').value),
            acting_stall_s=float(self.get_parameter('acting_stall_s').value),
        )

    def _failsafe(self, reason: str, age: Optional[float] = None):
        if self._failsafe_latched:
            return
        self._failsafe_latched = True
        self.get_logger().error(
            f'{reason} -> FAILSAFE (hold/estop/task stop)')
        self._call(self.get_parameter('hold_service').value, 'failsafe-hold')
        self._call(self.get_parameter('estop_service').value, 'failsafe-estop')
        self._call(self.get_parameter('task_stop_service').value, 'failsafe-task-stop')
        msg = String()
        payload = {'failsafe': True, 'reason': reason}
        if age is not None:
            payload['heartbeat_age_s'] = age
        msg.data = json.dumps(payload)
        self.pub_status.publish(msg)

    def _tick(self):
        heartbeat_age = None
        if self._seen_agent and self._last_hb is not None:
            heartbeat_age = time.monotonic() - self._last_hb
            timeout = float(self.get_parameter('heartbeat_timeout_s').value)
            if heartbeat_age > timeout:
                self._failsafe(f'agent heartbeat lost for {heartbeat_age:.1f}s',
                               heartbeat_age)
                return
        if self._failsafe_latched:
            return
        if self._agent_status is None:
            return
        reason = evaluate_agent_status(self._agent_status, self._config())
        if reason:
            self._failsafe(reason)

    def _estop_cb(self, _req, resp):
        self._failsafe_latched = True
        self._call(self.get_parameter('estop_service').value, 'operator-estop')
        self._call(self.get_parameter('task_stop_service').value, 'operator-task-stop')
        resp.success = True
        resp.message = 'estop latched'
        self.get_logger().warning('/agent/estop called by operator')
        return resp

    def _resume_cb(self, _req, resp):
        self._failsafe_latched = False
        self._last_hb = time.monotonic()
        self._agent_status = None
        self._agent_status_at = None
        self._call('basic_motion/clear_estop', 'operator-resume')
        self.pub_status.publish(String(data=json.dumps({'failsafe':False,'reason':'operator resume'})))
        resp.success = True
        resp.message = 'resume requested (clear_estop called)'
        self.get_logger().warning('/agent/resume called by operator')
        return resp


def main(args=None):
    rclpy.init(args=args)
    node = AgentSupervisorNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
