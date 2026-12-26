"""
basic_motion.py — 运动控制节点（合并 ZIT6 底层 + 高级运动 API）

分层架构（从底到顶）：

  Layer 5: 对外高级 API (SET / WMOVE / BMOVE / TRAVEL)
  Layer 4: 步进坐标系 (运动方向 along/lateral 分解 + 动态步长)
  Layer 3: 机器人坐标系 (body frame — set_body / set_step)
  Layer 2: 世界坐标系 (odom — start / set_world / get_state)
  Layer 1: ZIT6 底层 (odom 坐标系 — _send_setpoint)

坐标系说明：
  map 系 — SetOrigin 回执中的原始导航坐标系
  odom 系 — 以 AUV 启动位置为原点的世界坐标系（start() 时初始化）
  body 系 — 以 AUV 当前位置为原点的机体坐标系

指令路径（保证 single source of truth）：
  高级 API → set_world → _send_setpoint → /zit6/cmd/setpoint
  set_body/set_step → Coordinate 变换 → set_world → …
  MCU 统一管理原点，位置指令直接使用 odom 坐标

================================================================================
系统架构
================================================================================

  ┌─────────────────────────────────────────────────────┐
  │  uv_task (任务层)                                    │
  │  JSON 任务加载 → 顺序执行 → 调用导航/运动              │
  ├─────────────────────────────────────────────────────┤
  │  uv_nav (导航层)                                     │
  │  A* 路径规划 → 避障 → 调用 basic_motion 执行           │
  ├─────────────────────────────────────────────────────┤
  │  uv_control (控制层)  ← 本文件所在层                   │
  │  basic_motion (本节点)                                │
  │    → set_world / set_body / set_step                 │
  │    → _send_setpoint → /zit6/cmd/setpoint             │
  ├─────────────────────────────────────────────────────┤
  │  uv_hm (硬件管理层)                                   │
  │  sim_bridge (仿真) / hw_manager (实车)                │
  │  级联PID + 推力混合 → 6推进器                          │
  ├─────────────────────────────────────────────────────┤
  │  Stonefish / MCU                                     │
  │  物理仿真引擎 / STM32 微控制器                         │
  └─────────────────────────────────────────────────────┘

================================================================================
三类运动函数
================================================================================

1. SET 系列 (绝对定位)
   - 直接发送 odom 系绝对坐标 + 等到达
   - 适用于已知精确目标位置的场景

2. WMOVE / BMOVE 系列 (步进移动)
   - WMOVE: 世界系步进，参数为世界系偏移量
   - BMOVE: 机体系步进，参数为机体系偏移量，内部转世界系
   - 使用动态步进算法：把长距离拆成小段逐段发送
   - 步长根据当前误差动态调整

3. TRAVEL 系列 (直线移动)
   - WTRAVEL: 世界系直线移动
   - BTRAVEL: 机体系直线移动
   - 先转向目标方向，再沿 body-X 轴前进
   - 适用于需要直线轨迹的任务（过门、巡线等）
"""

import math
import os
import signal
import threading
import time

import rclpy
import rclpy.signals
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import UInt32
from std_srvs.srv import Trigger

from zit6_interfaces.msg import ZitSetpoint, ZitStatus, ZitOdom
from zit6_interfaces.srv import SetOrigin
from uv_msgs.action import BasicMotion
from uv_msgs.msg import PoseInfo
from uv_control.coordinate import Coordinate, wrap_deg

# ═════════════════════════════════════════════════════════════════════════════
# ZIT6 control_key 常量
# ═════════════════════════════════════════════════════════════════════════════
# control_key 位域：低 2 位 = 模式（0=位置 1=速度 2=推力），0x10 = 机体系。
# 世界系/机体系的转换**不由这里做**：固件与仿真都在 MCU 侧按 frame 位转换
# （SetpointRouter 的 applyRotationToBody / applyWrenchToBody，见 mcu_control
# 的 world_to_body_vector），所以这里只要把 frame 位填对即可。
#
# 位置类沿用 0x00（世界系）+ 上层自己把 body 偏移转成 world（BMOVE/BTRAVEL），
# 这是历史行为，不改。
CK_POS = 0x00            # 位置 + 世界系
CK_VEL_WORLD = 0x01      # 速度 + 世界系
CK_VEL_BODY = 0x11       # 速度 + 机体系
CK_FORCE_WORLD = 0x02    # 推力 + 世界系
CK_FORCE_BODY = 0x12     # 推力 + 机体系

#: 速度/推力命令在 duration 与 timeout 都没给时的默认保持时长 [s]。
#: 速度命令**必须**有界：MCU 会一直执行最后一条速度目标，不设上限就等于
#: "一旦发出去就永远往前走"。
DEFAULT_DURATION = 10.0

# ═════════════════════════════════════════════════════════════════════════════
# MVP 超时 / 安全（接口冻结见 docs/agent/mvp_interfaces.md §2）
# ═════════════════════════════════════════════════════════════════════════════
#: ``timeout`` ≤ 0 时的默认到位等待上限 [s]（ROS 参数 ``default_timeout_s``）。
DEFAULT_TIMEOUT_S = 60.0
#: 生效 timeout 的硬上限 [s]（ROS 参数 ``max_timeout_s``）。防 LLM/任务传离谱值。
MAX_TIMEOUT_S = 180.0
#: 生效 timeout 的硬下限 [s]：太短会在起步加速阶段就误杀。
MIN_TIMEOUT_S = 1.0
#: 心跳周期 [s]（10 Hz）。hw_manager 用它判断 basic_motion 是否还活着。
HEARTBEAT_PERIOD = 0.1
#: ``hold``/``estop`` 服务等 ``_exec_lock`` 的上限 [s]。
SAFETY_LOCK_TIMEOUT = 2.0
#: ``eta_s`` 认为"速度太小、无法估计"的阈值 [m/s]。
ETA_MIN_SPEED = 0.01


def effective_timeout(requested: float,
                      default_s: float = DEFAULT_TIMEOUT_S,
                      max_s: float = MAX_TIMEOUT_S) -> float:
    """把请求的 timeout 变成生效值：``<=0`` 用默认值，再钳制到 ``[1.0, max_s]``。

    Exposed as a module-level pure function so the clamp policy can be tested
    without a node; :meth:`BasicMotionNode.effective_timeout` only fills in the
    node's ROS parameters.
    """
    raw = float(requested) if requested > 0 else float(default_s)
    return float(min(max(raw, MIN_TIMEOUT_S), float(max_s)))


def estimate_eta_s(distance_remaining: float, speed_mps: float) -> float:
    """用 ``剩余距离 / 实测合速度`` 估 ETA；未知给 -1（见 action Feedback 注释）。

    ``speed_mps`` 低于 :data:`ETA_MIN_SPEED` 时距离/速度会爆炸成一个无意义的
    大数，直接按"未知"处理。
    """
    if distance_remaining is None or distance_remaining < 0:
        return -1.0
    if speed_mps is None or speed_mps < ETA_MIN_SPEED:
        return -1.0
    return float(distance_remaining) / float(speed_mps)


def cmd_type_names() -> dict:
    """``cmd_type`` 值 -> 名字，**从 action 定义自动反查**。

    The mapping used to be hand-written here *and* again in ``uv_task``'s
    ``task_runner.py`` (plus once in the docs), kept in sync by memory -- adding
    a ``cmd_type`` meant editing three places or silently getting
    ``UNKNOWN(7)`` in the logs.  ``uv_task`` cannot import from ``uv_control``
    (they are sibling packages; see ``docs/architecture/node_dependency.md``),
    so the shared truth is the generated action class itself: every
    ``uint8 NAME = value`` constant in the ``.action`` file becomes an ``int``
    attribute of ``BasicMotion.Goal``.  Derived here, so a new command appears
    in the logs of both packages for free.

    ``SLOT_TYPES`` (a tuple of field descriptors) is skipped by the ``int``
    filter.
    """
    return {
        value: name
        for name in dir(BasicMotion.Goal)
        if name.isupper() and isinstance((value := getattr(BasicMotion.Goal, name)), int)
    }


def fuse_target_axes(axes: str, value, previous) -> tuple:
    """``axes`` 里列出的轴取 ``value``，其余轴沿用 ``previous``（目标融合）。

    This is the whole meaning of the ``axes`` field for SET / WMOVE / WTRAVEL,
    and it was copy-pasted three times in the dispatch -- three chances to fix
    one and forget the others.  ``previous`` is the *last commanded target*, not
    the current pose: with ``axes="x"`` a command is "move x to the new value and
    leave the other axes where they were already going", which is what makes
    single-axis nudges composable.

    ``'z' in axes.replace('rz', '')`` because ``"rz"`` contains a ``z``; without
    the strip, ``axes="rz"`` would also (wrongly) set the depth.
    """
    ax = axes or 'xyzrz'
    out = [float(previous[0]), float(previous[1]),
           float(previous[2]), float(previous[3])]
    if 'x' in ax:
        out[0] = float(value[0])
    if 'y' in ax:
        out[1] = float(value[1])
    if 'z' in ax.replace('rz', ''):
        out[2] = float(value[2])
    if 'rz' in ax:
        out[3] = float(value[3])
    return tuple(out)

# ═════════════════════════════════════════════════════════════════════════════
# 默认容差
# ═════════════════════════════════════════════════════════════════════════════
TOL_X = 0.20    # X 轴容差 (米)
TOL_Y = 0.20    # Y 轴容差 (米)
TOL_Z = 0.06    # Z 轴容差 (米；适配实机慢动力学与投球后浮力变化，6cm 内判定到位)
TOL_RZ = 7.0    # Yaw 轴容差 (度)


def resolve_tolerances(raw_tol):
    """解析可选 4 元到位容差 [tol_x, tol_y, tol_z, tol_rz]；空列表返回默认严格容差。"""
    defaults = (TOL_X, TOL_Y, TOL_Z, TOL_RZ)
    if raw_tol is None or len(raw_tol) == 0:
        return defaults
    if len(raw_tol) != 4:
        raise ValueError('tolerance must be empty or 4 floats [x, y, z, rz]')
    vals = [float(v) for v in raw_tol]
    if any((not math.isfinite(v)) or v < 0.0 for v in vals):
        raise ValueError('tolerance values must be finite and >= 0')
    return tuple(v if v > 0.0 else d for v, d in zip(vals, defaults))

# ═════════════════════════════════════════════════════════════════════════════
# 步进控制参数
# ═════════════════════════════════════════════════════════════════════════════
STEP_X = 0.6             # X 方向步长 (椭圆半轴，米)
STEP_Y = 0.4             # Y 方向步长 (椭圆半轴，米)
STEP_PERIOD = 0.2        # 目标步进间隔/收敛时间阈值 (秒)
LATERAL_LAMBDA = 2.0     # 横向误差指数衰减系数


class BasicMotionNode(Node):
    """运动控制节点：ZIT6 协议接口 + 高级运动 API，single source of truth。"""

    def __init__(self):
        super().__init__('basic_motion')

        # ── 状态 ───────────────────────────────────────────────
        self.status = ZitStatus()
        self.pose = Coordinate()        # 当前位置 (odom 系)
        self._target = Coordinate()     # 当前目标 (odom 系)
        self._origin_generation = 0
        self._initialized = False
        self._sample = None
        self._sample_at = 0.0
        self._status_at = 0.0
        self._origin = None             # odom 原点 (map 系 Coordinate)，start() 时设置
        self._state_lock = threading.Lock()
        self.vel_body = {'x': 0.0, 'y': 0.0, 'z': 0.0,
                         'rx': 0.0, 'ry': 0.0, 'rz': 0.0}   # 机体速度 (m/s, 角速度 rad/s)
        self._pose_stamp = self.get_clock().now().to_msg()            # 位姿测量时间（_odom_cb 接收时刻）
        #: 是否已收到过至少一帧有效 /zit6/state/odom。GPU/SIL 启动时 MCU/nav_sim
        #: 可能比 basic_motion 晚就绪；若在首帧之前 START，会把原点钉在默认
        #: (0,0,0)，之后所有 odom 坐标都变成 map 坐标（GPU 实测踩过）。
        self._pose_received = False

        # ── MVP 参数：timeout 默认值 / 上限（docs/agent/mvp_interfaces.md §2）──
        # 以前硬编码 60 s、没有上限；现在把"客户端能传多大的 timeout"变成
        # 可由 launch/参数服务器控制的事，钳制规则见 effective_timeout()。
        self.declare_parameter('default_timeout_s', DEFAULT_TIMEOUT_S)
        self.declare_parameter('max_timeout_s', MAX_TIMEOUT_S)
        self.default_timeout_s = float(self.get_parameter('default_timeout_s').value)
        self.max_timeout_s = float(self.get_parameter('max_timeout_s').value)

        # ── MVP 安全状态：锁存急停 / 命令起始时刻（Result.elapsed_s、Feedback）──
        self._estop_latched = False
        self._action_start_time = None

        # ─────────────────────────────────────────────────────────
        # Layer 1: ZIT6 协议发布/订阅
        # ─────────────────────────────────────────────────────────
        self.pub_setpoint = self.create_publisher(
            ZitSetpoint, '/zit6/cmd/setpoint', 10)
        self._nav_group = MutuallyExclusiveCallbackGroup()
        self.create_subscription(ZitStatus, '/zit6/state/status', self._status_cb,
                                 10, callback_group=self._nav_group)
        self.create_subscription(ZitOdom, '/zit6/state/odom', self._odom_cb,
                                 10, callback_group=self._nav_group)
        self._origin_client = self.create_client(
            SetOrigin, '/zit6/cmd/setorigin', callback_group=self._nav_group)
        self._origin_pub = self.create_publisher(UInt32, '/basic_motion/origin_generation', 10)

        # ── Action Server ────────────────────────────────────────
        self._action_server = ActionServer(
            self, BasicMotion, 'basic_motion',
            goal_callback=self._action_goal_cb,
            cancel_callback=self._action_cancel_cb,
            execute_callback=self._action_execute_cb,
        )
        self._action_goal_handle = None
        self._action_target = None       # 绝对目标 {x, y, z, yaw}，用于反馈
        # 速度/推力命令的"上一目标"，供 `axes` 目标融合使用（与位置类的
        # self._target 同理，但两者量纲不同，不能共用）。也用于反馈里的
        # velocity_target。
        self._velocity_target = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'rz': 0.0}
        self._force_target = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'rz': 0.0}
        self._action_continuous = False  # 当前命令是否速度/推力类（反馈用）
        self.create_timer(0.5, self._action_feedback_cb)

        # ── 命令串行化 + 抢占 ───────────────────────────────────
        # 2026-10-12 实测：ActionServer 的 execute_callback 由 executor.create_task
        # 驱动，**并发 goal 会真的同时执行** —— 长 SET 执行中再发一条 SET，后者
        # 0.02 s 内被接受并开始执行，于是两条命令同写 /zit6/cmd/setpoint，
        # 且 _action_goal_handle / _action_target 被覆盖（前者失去取消与反馈能力）。
        # 这与 B19 是同一类错误：一个话题两个写者。
        #
        # `_exec_lock` 把命令串行化：一次只有一个 execute_callback 在跑，也就只有
        # 一个写者。
        #
        # 用**单调递增的代号**而不是布尔标志表示抢占：正在执行的命令记住自己是第几
        # 代，来一条新 goal 就把代号 +1，于是它在下一次 poll 看到代号变了并让位。
        # 布尔标志在三代同堂时会丢抢占（A 在跑、B/C 同时到，B 拿到锁后把标志清掉，
        # C 的抢占就没了，只能排队等 B 跑完）——代号不会。
        self._exec_lock = threading.RLock()
        self._goal_lock = threading.RLock()
        self._goal_generation = 0        # 每来一个 goal +1
        self._my_generation = None       # 正在执行的命令是第几代（None = 无命令）

        # ── PoseInfo Publisher ─────────────────────────────────
        self.pub_pose = self.create_publisher(PoseInfo, '/basic_motion/pose_info', 10)
        # 这个定时器用自己的回调组（B20 调查的一部分）。默认回调组是互斥的，
        # PoseInfo 定时发布与 MCU 快照接收使用独立回调组。
        self._pose_pub_group = MutuallyExclusiveCallbackGroup()
        self.create_timer(1.0 / 30.0, self._publish_pose_info,
                          callback_group=self._pose_pub_group)

        # ── MVP 安全：心跳 + 服务端收船（docs/agent/auv_agent_plan.md §9.2）──
        # 第一道防线：10 Hz 心跳。hw_manager（实机）/mcu_sim（SIL 可选）订阅它，
        # **超时即停发/失效**,让 MCU 自动 disarm。不能用 /zit6/cmd/setpoint 的
        # 活跃度代替 —— basic_motion 只在命令时发 setpoint，悬停期间完全静默。
        self.pub_heartbeat = self.create_publisher(
            UInt32, '/basic_motion/heartbeat', 10)
        self._heartbeat_seq = 0
        self._heartbeat_stop = threading.Event()
        self._heartbeat_thread = threading.Thread(
            target=self._heartbeat_loop, daemon=True, name='basic_motion_hbt')
        self._heartbeat_thread.start()

        # 第三道防线：把"停船"从"客户端 cancel"提升为服务端能力，任何上层
        # 崩溃都能被兜底（Trigger 服务，幂等）。锁存 estop 期间新 goal 被 REJECT。
        self.create_service(Trigger, '/basic_motion/hold', self._hold_srv_cb)
        self.create_service(Trigger, '/basic_motion/estop', self._estop_srv_cb)
        self.create_service(Trigger, '/basic_motion/clear_estop',
                            self._clear_estop_srv_cb)

        self.get_logger().info('BasicMotion node started')

    # ═════════════════════════════════════════════════════════════════════════
    # Layer 1: ZIT6 底层 (odom 坐标系)
    # ═════════════════════════════════════════════════════════════════════════

    def _encode_setpoint(self, control_key: int, type_mask: int,
                         x: float, y: float, z: float, yaw: float) -> ZitSetpoint:
        """组一条 ZitSetpoint（唯一构造点，四个出口共用）。"""
        msg = ZitSetpoint()
        msg.control_key = control_key
        msg.type_mask = type_mask
        msg.x = float(x)
        msg.y = float(y)
        msg.z = float(z)
        msg.yaw = float(yaw)
        msg.roll = 0.0         # roll/pitch 未使用，控制栈保持 4-DOF
        msg.pitch = 0.0
        msg.seq = 0
        return msg

    def _send_setpoint(self, control_key: int, type_mask: int,
                       x: float, y: float, z: float, yaw_rad: float):
        """位置 setpoint 出口。坐标是 odom 系，yaw 是弧度。

        只有这条出口会更新 ``self._target`` —— 它是"位置目标"，被 ``PoseInfo``
        与 ``_wait_reached`` 使用。速度/推力命令没有位置目标，走别的出口，
        绝不碰 ``_target``（否则地图上的目标点会跳到速度值上）。
        """
        msg = self._encode_setpoint(control_key, type_mask, x, y, z, yaw_rad)
        self.pub_setpoint.publish(msg)
        self._target = Coordinate(x=x, y=y, z=z, rz=math.degrees(yaw_rad))

    def _send_velocity(self, world: bool, vx: float, vy: float, vz: float,
                       vyaw_rate_deg: float):
        """速度出口。``target`` 是 m/s 与**度/秒**；协议里 yaw 是弧度/秒。

        世界系/机体系由控制字的 frame 位表达，转换在 MCU 侧按当前姿态做
        （B21：仿真与固件都支持，见 ``mcu_control.world_to_body_vector``）。
        """
        control_key = CK_VEL_WORLD if world else CK_VEL_BODY
        msg = self._encode_setpoint(
            control_key, 0, vx, vy, vz, math.radians(vyaw_rate_deg))
        self.pub_setpoint.publish(msg)
        self.get_logger().info(
            f'发往ZIT6[{"世界系" if world else "机体系"}速度]: '
            f'v=({vx:.3f}, {vy:.3f}, {vz:.3f}) m/s, '
            f'vyaw={vyaw_rate_deg:.1f}°/s')

    def _send_force(self, world: bool, fx: float, fy: float, fz: float, mz: float):
        """推力出口。四轴均为 [-1, 1] 的归一化值。"""
        control_key = CK_FORCE_WORLD if world else CK_FORCE_BODY
        msg = self._encode_setpoint(control_key, 0, fx, fy, fz, mz)
        self.pub_setpoint.publish(msg)
        self.get_logger().info(
            f'发往ZIT6[{"世界系" if world else "机体系"}推力]: '
            f'F=({fx:.1f}, {fy:.1f}, {fz:.1f}), Mz={mz:.1f}')

    def request_shutdown(self, timeout: float = 3.0) -> bool:
        """让正在执行的命令立刻让位，并等它退出。返回是否已确认让位。

        **为什么必须在 ``executor.shutdown()`` 之前调用**：``executor.shutdown()``
        会等正在跑的回调返回，而一条速度命令的 ``_wait_duration`` 最多会等满
        ``duration``（默认上限 10 s，客户端还可能给 60 s）。不打断它，Ctrl+C 之后
        进程要等命令自己跑完才退 —— 2026-10-12 实测：带一条 60 s 速度命令时，收到
        信号后 15 s 仍未退出，最后被 SIGKILL（``exit code=-9``）。

        做法是把代号 +1（正在执行的命令下一次轮询即看到 ``_is_interrupted()``），
        再抢一下 ``_exec_lock``：抢到就说明对方已经收尾并让出写权。
        """
        with self._goal_lock:
            self._goal_generation += 1
        acquired = self._exec_lock.acquire(timeout=timeout)
        if acquired:
            self._exec_lock.release()
            return True
        self.get_logger().warning(
            f'退出时仍有命令在执行，{timeout:.1f}s 内未让位；仍继续收尾')
        return False

    def _zero_thrust(self, reason: str = '退出收尾'):
        """推力归零（``control_key=0x12`` 全 0）。

        节点退出时调用（Ctrl+C / SIGTERM），也是锁存 estop 的物理动作。
        为什么是**推力归零**而不是"原地保持"：进程马上要消失/已不可信，此刻
        发一条位置目标要靠 MCU 之后继续闭环，而推力归零是一个明确的"停止驱动"
        状态；而且这也是唯一不依赖任何后续输入的动作。

        注意语义：推力 0 = **漂航**（无主动控制，靠正浮力上浮），不是"原地不动"。
        多打几遍：DDS 上偶发丢包不值得赌。
        """
        try:
            msg = self._encode_setpoint(CK_FORCE_BODY, 0, 0.0, 0.0, 0.0, 0.0)
            for _ in range(3):          # 多打两遍：DDS 上偶发丢包不值得赌
                self.pub_setpoint.publish(msg)
                time.sleep(0.02)
            self.get_logger().warning(
                f'{reason}: 已发推力归零 (control_key=0x12)')
        except Exception as exc:        # 退出/安全路径不能再抛
            self.get_logger().error(f'{reason}失败: {exc}')

    def _heartbeat_loop(self):
        """Dedicated 10 Hz heartbeat thread immune to rclpy executor contention."""
        while not self._heartbeat_stop.is_set() and rclpy.ok() and not getattr(self, '_shutting_down', False):
            try:
                self._heartbeat_cb()
            except Exception:
                pass
            self._heartbeat_stop.wait(HEARTBEAT_PERIOD)

    def emergency_stop(self):
        """节点退出收尾：推力归零（Ctrl+C / SIGTERM 时由 ``main()`` 调用）。"""
        self._heartbeat_stop.set()
        self._zero_thrust('退出收尾')

    # ── MVP 安全接口：心跳 / hold / estop / clear_estop ─────────────────────

    def _heartbeat_cb(self):
        """10 Hz 心跳：``std_msgs/UInt32`` 自增序号。

        序号而不是常量，是为了让订阅端能区分"重复收到同一条缓存消息"与
        "新心跳"（hw_manager 用接收时刻算 age，序号让现场排查更容易）。
        """
        self._heartbeat_seq += 1
        msg = UInt32()
        msg.data = int(self._heartbeat_seq)
        self.pub_heartbeat.publish(msg)
        generation = self._origin_generation if self._fresh_pose() else 0
        self._origin_pub.publish(UInt32(data=generation))

    def _bump_generation(self, reason: str) -> int:
        """代号 +1：让正在执行的命令在下一次轮询让位（抢占/收船的统一手段）。"""
        with self._goal_lock:
            self._goal_generation += 1
            generation = self._goal_generation
        self.get_logger().info(f'generation → {generation} ({reason})')
        return generation

    def _wait_for_command_yield(self, reason: str) -> bool:
        """等正在执行的命令让出 ``_exec_lock``（≤ :data:`SAFETY_LOCK_TIMEOUT`）。

        Returns: True = 已确认命令收尾；False = 超时（调用方仍应继续安全动作）。
        """
        acquired = self._exec_lock.acquire(timeout=SAFETY_LOCK_TIMEOUT)
        if acquired:
            self._exec_lock.release()
            self.get_logger().info(
                f'{reason}: 当前命令已让位（≤{SAFETY_LOCK_TIMEOUT:.1f}s）')
        else:
            self.get_logger().warning(
                f'{reason}: {SAFETY_LOCK_TIMEOUT:.1f}s 内命令未让位，仍继续收船')
        return acquired

    def _hold_srv_cb(self, _request, response):
        """``/basic_motion/hold``：取消当前命令并原地保持（幂等）。

        顺序：代号 +1（当前命令下一次轮询让位）→ 等 ``_exec_lock`` ≤2 s →
        发「目标=当前位姿」setpoint。等锁是为了让 hold 落在让位命令自己的
        收尾 hold **之后**，否则可能被它覆盖；等不到也照发（安全动作优先）。

        锁存 estop 期间**不**发 hold：位置 setpoint 会重新接通位置环、抵消
        推力归零。服务仍返回成功（幂等；系统已在更安全状态），message 说明。
        """
        self.get_logger().info('/basic_motion/hold: 收到停船请求')
        if self._estop_latched:
            # 锁存急停优先级更高：此刻发「目标=当前位姿」会重新接通位置环，
            # 把刚才的推力归零抵消掉。服务本身仍然"成功"（幂等，系统已在
            # 更安全的状态），但明确告诉调用方要先把 estop 解除。
            self.get_logger().warning(
                '/basic_motion/hold: 锁存急停期间忽略 hold（推力已是 0；'
                '先 /basic_motion/clear_estop 再恢复运动）')
            response.success = True
            response.message = ('estop latched; hold ignored '
                                '(thrust already zeroed)')
            return response
        self._bump_generation('hold service')
        acquired = self._exec_lock.acquire(timeout=SAFETY_LOCK_TIMEOUT)
        try:
            self._hold_current_position()
        finally:
            if acquired:
                self._exec_lock.release()
        with self._state_lock:
            if self._origin is None:
                response.success = False
                response.message = "MCU origin not confirmed"
                return response
            p = Coordinate(x=self.pose.x, y=self.pose.y, z=self.pose.z,
                           rz=self.pose.rz)
        response.success = True
        response.message = (f'holding at ({p.x:.2f}, {p.y:.2f}, '
                            f'{p.z:.2f}, {p.rz:.1f})')
        self.get_logger().info(f'/basic_motion/hold: {response.message}')
        return response

    def _estop_srv_cb(self, _request, response):
        """``/basic_motion/estop``：锁存急停 + 推力归零（幂等）。

        - 锁存期间 :meth:`_action_goal_cb` 返回 ``REJECT``（新运动被拒）；
        - 代号 +1 让当前命令让位，等它收尾后再发 ``CK_FORCE_BODY`` 全 0，
          保证"最后的 setpoint 是推力 0"而不被让位命令的位置 hold 覆盖；
        - 不自动解除：必须显式调 ``/basic_motion/clear_estop``。
        """
        if self._estop_latched:
            self.get_logger().info(
                '/basic_motion/estop: 已处于锁存急停（幂等，重复置位）')
        else:
            self._estop_latched = True
            self.get_logger().error(
                '/basic_motion/estop: 锁存急停已置位，新 goal 将被 REJECT')
        self._bump_generation('estop service')
        self._wait_for_command_yield('estop service')
        self._zero_thrust('锁存急停')
        response.success = True
        response.message = 'estop latched; thrust zeroed'
        self.get_logger().warning(f'/basic_motion/estop: {response.message}')
        return response

    def _clear_estop_srv_cb(self, _request, response):
        """``/basic_motion/clear_estop``：清锁存（幂等，未锁存时也返回成功）。"""
        if self._estop_latched:
            self._estop_latched = False
            self.get_logger().info(
                '/basic_motion/clear_estop: 锁存急停已清除，新 goal 可被接受')
        else:
            self.get_logger().info(
                '/basic_motion/clear_estop: 未处于锁存急停（幂等，无操作）')
        response.success = True
        response.message = 'estop cleared'
        return response


    def _status_cb(self, msg: ZitStatus):
        with self._state_lock:
            self.status = msg
            self._status_at = time.monotonic()

    def _fresh_pose(self):
        return self._pose_received and time.monotonic() - self._sample_at < 0.5

    def _odom_cb(self, msg: ZitOdom):
        with self._state_lock:
            if self._origin_generation and (
                    not msg.origin_initialized or msg.origin_generation != self._origin_generation):
                # Invalidate active commands before accepting a different frame.
                with self._goal_lock:
                    self._goal_generation += 1
                self._origin = None
                self._origin_generation = 0
                self._target = Coordinate()
            if not msg.nav_valid or not all(map(math.isfinite, (*msg.pose_odom, *msg.twist_body))):
                self._pose_received = False
                return
            sample = (msg.origin_generation, msg.nav_timestamp_ms)
            if sample == self._sample:
                return  # Repeated MCU publications do not refresh a frozen sensor.
            self._sample = sample
            self._sample_at = time.monotonic()
            self._pose_stamp = self.get_clock().now().to_msg()
            self._pose_received = True
            p = msg.pose_odom
            self.pose = Coordinate(x=p[0], y=p[1], z=p[2], rx=math.degrees(p[3]),
                                   ry=math.degrees(p[4]), rz=math.degrees(p[5]))
            self.vel_body = dict(zip(('x','y','z','rx','ry','rz'), msg.twist_body))
            self._initialized = msg.origin_initialized

    def set_map(self, x: float, y: float, z: float, yaw_deg: float):
        """Convert an explicitly map-referenced target to MCU odom exactly once."""
        p = self._map_to_odom(Coordinate(x=x, y=y, z=z, rz=yaw_deg))
        self.set_world(p.x, p.y, p.z, p.rz)

    def start(self):
        """Commit the MCU origin and wait for the matching navigation snapshot."""
        if not self._fresh_pose():
            return False
        if self.status.is_armed or not self._origin_client.wait_for_service(timeout_sec=1.0):
            return False
        done = threading.Event()
        future = self._origin_client.call_async(SetOrigin.Request())
        future.add_done_callback(lambda _: done.set())
        if not done.wait(2.0):
            future.cancel()
            return False
        if future.exception() is not None:
            return False
        reply = future.result()
        if not reply.success or not reply.origin_generation or not all(map(math.isfinite, reply.origin_nav)):
            self.get_logger().error(f'setorigin rejected: {reply.message}')
            return False
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline and not self._is_interrupted():
            with self._state_lock:
                if (self._fresh_pose() and self._initialized
                        and self._sample[0] == reply.origin_generation
                        and (self._sample[1] - reply.nav_timestamp_ms) % 2**32 < 2**31):
                    p = reply.origin_nav
                    self._origin = Coordinate(x=p[0], y=p[1], z=p[2], rz=math.degrees(p[5]))
                    self._origin_generation = reply.origin_generation
                    self._target = Coordinate()
                    self._velocity_target = dict.fromkeys(('x', 'y', 'z', 'rz'), 0.0)
                    self._force_target = self._velocity_target.copy()
                    return True
            time.sleep(0.01)
        return False

    def _odom_to_map(self, pos: Coordinate) -> Coordinate:
        """odom 坐标 → map 坐标（x/y/z/rz 全做偏移）。

        Returns: (map_x, map_y, map_z, map_yaw_deg)
        """
        if self._origin is None:
            return pos
        return self._origin.to_world_frame(pos)
    def _map_to_odom(self, pos: Coordinate) -> Coordinate:
        """map 坐标字典 → odom 坐标字典（x/y/z/rz 全做偏移）。"""
        if self._origin is None:
            return pos
        return self._origin.to_local_frame(pos)
    
    def _map_to_body(self, pos: Coordinate) -> Coordinate:
        """map 坐标 → body 坐标（以当前 pose 为原点）。"""
        return self._odom_to_body(self._map_to_odom(pos))
    
    def _body_to_map(self, pos: Coordinate) -> Coordinate:
        """body 坐标 → map 坐标（以当前 pose 为原点）。"""
        return self._odom_to_map(self._body_to_odom(pos))
    
    def _body_to_odom(self, pos: Coordinate) -> Coordinate:
        """body 坐标 → odom 坐标（2D 旋转 + 平移）。"""
        p, _, _ = self.get_state()
        return p.body_to_world(pos.x, pos.y, pos.z)

    def _odom_to_body(self, pos: Coordinate) -> Coordinate:
        """odom 绝对坐标 → body 相对坐标（先算位移差, 再 2D 旋转）。"""
        p, _, _ = self.get_state()
        dx = pos.x - p.x
        dy = pos.y - p.y
        dz = pos.z - p.z
        r = p.world_to_body(dx, dy, dz)
        r.rz = wrap_deg(pos.rz - p.rz) if pos.rz is not None else 0.0
        return r


    def set_world(self, x: float, y: float, z: float, yaw_deg: float):
        """设置 odom 系绝对位置。yaw 单位为度。"""
        self._send_setpoint(CK_POS, 0, x, y, z, math.radians(yaw_deg))

    def get_state(self):
        """获取 AUV 当前状态（odom 系，线程安全）。

        Returns:
            (pose: Coordinate, target: Coordinate, status: ZitStatus)
        """
        with self._state_lock:
            return self.pose, self._target, self.status

    # ═════════════════════════════════════════════════════════════════════════
    # Layer 3: 机器人坐标系 (body frame)
    # ═════════════════════════════════════════════════════════════════════════

    def set_body(self, x: float, y: float, z: float, yaw_deg: float):
        """设置机体系绝对位置。yaw 单位为度。"""
        _, t, _ = self.get_state()
        body_target = Coordinate(x=x, y=y, z=z, rz=yaw_deg)
        new_target = t.to_world_frame(body_target)
        self.get_logger().info(
            f'set_body: body目标=({x:.2f}, {y:.2f}, {z:.2f}, {yaw_deg:.1f}°) '
            f'→ world目标=({new_target.x:.2f}, {new_target.y:.2f}, {new_target.z:.2f}, {new_target.rz:.1f}°)')
        self.set_world(new_target.x, new_target.y, new_target.z, new_target.rz)

    def set_step(self, dx: float, dy: float, dz: float, dyaw_deg: float):
        """设置机体系增量步进。dyaw 单位为度。"""
        _, t, _ = self.get_state()
        target_step = Coordinate(x=dx, y=dy, z=dz, rz=dyaw_deg)
        map_target = t.to_world_frame(target_step)

        self.get_logger().info(
            f'set_step: 增量=({dx:.3f}, {dy:.3f}, {dz:.3f}, {dyaw_deg:.2f}°) '
            f'→ world目标=({map_target.x:.2f}, {map_target.y:.2f}, {map_target.z:.2f}, {map_target.rz:.1f}°)')
        self.set_world(map_target.x, map_target.y, map_target.z, map_target.rz)

    # ═════════════════════════════════════════════════════════════════════════
    # 内部工具： 等待到达
    # ═════════════════════════════════════════════════════════════════════════

    def _is_interrupted(self) -> bool:
        """当前命令是否应当让位：被 cancel（客户端）或被抢占（更新的 goal 到来）。

        Both must be checked.  ``is_cancel_requested`` only covers an explicit
        ``cancel_goal``; requirement "watch while moving, then act on what you
        saw" sends a *new* goal instead, which has to stop the old one.

        Preemption is detected by generation: ``_goal_callback`` bumps
        ``_goal_generation`` and the running command remembers the generation it
        started in.  Comparing generations (rather than a boolean flag) is what
        keeps the *newest* goal winning when several arrive while one is still
        winding down.
        """
        with self._goal_lock:
            my_gen = self._my_generation
            if my_gen is not None and self._goal_generation != my_gen:
                return True
            gh = self._action_goal_handle
        return gh is not None and gh.is_cancel_requested

    def _hold_current_position(self) -> None:
        """把目标设成**当前位姿**并下发（打断收尾，也是 STAY 的基础）。

        Requirement: "when an action is interrupted it should use position".
        A velocity or force command that is merely *stopped* would leave whatever
        the MCU was last told to do still in force; a position setpoint at the
        current pose actively brakes and holds instead.

        Call only while holding :attr:`_exec_lock` -- this is an ordinary
        setpoint write and relies on that lock for single-writer ordering, so it
        lands *before* the winning command's own target (the new command cannot
        take the lock until this one returns).

        The only best-effort exception is the ``/basic_motion/hold`` service:
        it *tries* the lock (≤2 s) and publishes anyway when the running command
        somehow refuses to yield, because "stop the boat" outranks the
        single-writer nicety.
        """
        with self._state_lock:
            if self._origin is None:
                return
            p = Coordinate(x=self.pose.x, y=self.pose.y, z=self.pose.z,
                           rz=self.pose.rz)
        self.get_logger().info(
            f'打断收尾: 目标设为当前位置 '
            f'({p.x:.2f}, {p.y:.2f}, {p.z:.2f}, {p.rz:.1f}°)')
        self.set_world(p.x, p.y, p.z, p.rz)

    def effective_duration(self, duration: float, timeout: float) -> float:
        """速度/推力命令的保持时长：``duration`` > ``timeout`` > ``DEFAULT_DURATION``。

        ``duration`` is the field this feature adds; ``timeout`` is accepted as a
        fallback so an existing client that only knows ``timeout`` still gets a
        bounded command.  Both <= 0 falls back to :data:`DEFAULT_DURATION` --
        a speed command **must** be bounded, because the MCU keeps executing the
        last velocity target indefinitely.

        Callers pass the **effective** (already clamped) timeout, so
        ``max_timeout_s`` also bounds the velocity/force fallback hold time.
        """
        if duration > 0:
            return float(duration)
        if timeout > 0:
            return float(timeout)
        return float(DEFAULT_DURATION)

    def effective_timeout(self, requested: float) -> float:
        """单条命令的生效 timeout（节点参数版 :func:`effective_timeout`）。"""
        return effective_timeout(requested, self.default_timeout_s,
                                 self.max_timeout_s)

    def _now_pose_list(self) -> list:
        """结束瞬间的 odom ``[x, y, z, yaw]``；原点未知 ⇒ 空数组。

        ``final_pose`` 的约定见 docs/agent/mvp_interfaces.md §2：odom 系。
        没有 START 时 ``self.pose`` 是 map 坐标而不是 odom，宁可按"未知"给
        空数组，也不要把一个错误的坐标系数值交给上层。
        """
        with self._state_lock:
            if self._origin is None:
                return []
            p = self.pose
            return [float(p.x), float(p.y), float(p.z), float(p.rz)]

    def _make_result(self, code: int, success: bool, message: str,
                     start_time: float = None) -> BasicMotion.Result:
        """统一构造 Result：旧字段 + 结构化 ``code``/``elapsed_s``/``final_pose``。

        所有返回路径都必须经过这里，否则漏填的 ``code`` 会默认成 ``OK=0``，
        上层会把超时/拒绝误读成成功。
        """
        result = BasicMotion.Result()
        result.success = bool(success)
        result.message = str(message)
        result.code = int(code)
        result.elapsed_s = (0.0 if start_time is None
                            else max(0.0, time.monotonic() - start_time))
        result.final_pose = self._now_pose_list()
        return result

    def _wait_duration(self, duration: float) -> bool:
        """限时保持：到时返回 True，被打断返回 False。

        Polls :meth:`_is_interrupted` on a 50 ms tick so preemption/cancel is
        noticed as quickly as in :meth:`_wait_reached` (which sleeps 100 ms).
        """
        start = time.monotonic()
        while rclpy.ok():
            if self._is_interrupted():
                return False
            if time.monotonic() - start >= duration:
                return True
            time.sleep(0.05)
        return False

    def _cmd_and_wait(self, target_x, target_y, target_z, target_yaw_degree,
                      timeout, axes: str = 'xyzrz', tolerance=None):
        """完成步进移动的最后一步，等待到达目标位置。"""
        p, _, _ = self.get_state()
        dist = math.sqrt((target_x-p.x)**2 + (target_y-p.y)**2 + (target_z-p.z)**2)
        self.get_logger().info(
            f'最终定位: 目标=({target_x:.2f}, {target_y:.2f}, {target_z:.2f}, {target_yaw_degree:.1f}°), '
            f'当前位置=({p.x:.2f}, {p.y:.2f}, {p.z:.2f}, {p.rz:.1f}°), '
            f'距离={dist:.2f}m')
        self.set_world(target_x, target_y, target_z, target_yaw_degree)
        tol_x, tol_y, tol_z, tol_rz = (
            tolerance if tolerance is not None else (TOL_X, TOL_Y, TOL_Z, TOL_RZ)
        )
        return self._wait_reached(
            tol_x=tol_x, tol_y=tol_y, tol_z=tol_z, tol_rz=tol_rz,
            timeout=timeout, axes=axes)
    
    
    def _wait_reached(self,
                      tol_x: float = TOL_X, tol_y: float = TOL_Y,
                      tol_z: float = TOL_Z, tol_rz: float = TOL_RZ,
                      timeout: float = 60.0,
                      axes: str = 'xyzrz') -> bool:
        """阻塞等待 AUV 到达目标位置（仅校验 axes 指定的受控轴）。"""
        start = time.monotonic()
        self._wait_count = 0
        ax = axes or 'xyzrz'
        check_x = 'x' in ax
        check_y = 'y' in ax
        check_rz = 'rz' in ax
        check_z = 'z' in ax.replace('rz', '')

        while rclpy.ok():
            if self._is_interrupted():
                self.get_logger().info('等待到达: 被让位（cancel 或新 goal 抢占）')
                return False
            elapsed = time.monotonic() - start
            if elapsed > timeout:
                self.get_logger().warning(f'等待到达超时 ({timeout:.0f}s)')
                return False

            body_target = self._odom_to_body(self._target)

            err_x = abs(body_target.x)
            err_y = abs(body_target.y)
            err_z = abs(body_target.z)
            err_yaw = abs(wrap_deg(body_target.rz))

            reached = True
            if check_x and err_x > tol_x:
                reached = False
            if check_y and err_y > tol_y:
                reached = False
            if check_z and err_z > tol_z:
                reached = False
            if check_rz and err_yaw > tol_rz:
                reached = False

            # 每秒打印一次误差
            self._wait_count += 1
            if self._wait_count % 10 == 0:
                self.get_logger().info(
                    f'等待到达[{ax}]: err=({err_x:.3f}, {err_y:.3f}, {err_z:.3f}, {err_yaw:.2f}°), '
                    f'容差=({tol_x}, {tol_y}, {tol_z}, {tol_rz}), '
                    f'已用{elapsed:.0f}s/{timeout:.0f}s')

            if reached:
                self.get_logger().info(f'到达目标, 共耗时{elapsed:.1f}s')
                return True
            time.sleep(0.1)

        return False

    # ═════════════════════════════════════════════════════════════════════════
    # Layer 4: 步进坐标系 (运动方向 along/lateral 分解 + 动态步长)
    # ═════════════════════════════════════════════════════════════════════════

    def _calc_step_size(self, move_angle_rad: float) -> float:
        """根据运动方向计算基础步进距离（椭圆模型）。

        r(θ) = 1 / sqrt((cosθ/a)² + (sinθ/b)²)
        纯 X (θ=0°): a = STEP_X, 纯 Y (θ=90°): b = STEP_Y。
        """
        ca = math.cos(move_angle_rad)
        sa = math.sin(move_angle_rad)
        return 1.0 / math.sqrt((ca / STEP_X) ** 2 + (sa / STEP_Y) ** 2)

    def _wait_step_convergence(self, move_angle: float = 0.0,
                               timeout: float = 10.0) -> bool:
        """等待步进收敛（在运动方向坐标系中判断）。

        将误差投影到运动方向坐标系（along/lateral），
        估算以当前速度消除前向误差的时间，≤ STEP_PERIOD 则判为收敛。

        Args:
            move_angle: 运动方向角 (弧度)
            timeout: 超时秒数

        Returns:
            True = 收敛, False = 超时
        """
        start = time.monotonic()
        min_wait = STEP_PERIOD * 0.5
        ca = math.cos(move_angle)
        sa = math.sin(move_angle)

        while rclpy.ok():
            if self._is_interrupted():
                self.get_logger().info('_wait_step_convergence: action cancelled')
                return False
            elapsed = time.monotonic() - start
            if elapsed > timeout:
                return False
            if elapsed < min_wait:
                time.sleep(0.05)
                continue


            body_target = self._odom_to_body(self._target)


            # 机体坐标系误差 → 运动方向坐标系
            e_along = ca * body_target.x + sa * body_target.y      # 前向剩余距离
            e_lateral = -sa * body_target.x + ca * body_target.y   # 横向偏差

            # 机体坐标系速度投影到运动方向坐标系
            with self._state_lock:
                vx_body = self.vel_body['x']
                vy_body = self.vel_body['y']
            v_along = ca * vx_body + sa * vy_body

            # 方向一致性：朝目标前进（速度 > 0）且还有路要走，或已非常近
            converging = (e_along > 0 and v_along > 0) or e_along < 0.01

            # 指数衰减：横向偏差越大，有效前向速度越小
            v_eff = v_along * math.exp(-LATERAL_LAMBDA * abs(e_lateral))

            if v_eff > 0.01:
                t_remaining = e_along / v_eff
            else:
                t_remaining = float('inf')

            step_thresh = self._calc_step_size(move_angle) * 0.3
            if converging and (t_remaining <= STEP_PERIOD * 2  or e_along < step_thresh):
                return True

            time.sleep(0.1)

        return False

    def _step_move_world(self, target_x: float, target_y: float,
                         target_z: float, target_yaw_degree: float,
                         timeout: float = 60.0,
                         tolerance=None) -> bool:
        """步进移动：odom 系目标，拆成小段逐段发送。"""
        step_no = 0
        start = time.monotonic()
        self.get_logger().info(
            f'步进开始: 目标=({target_x:.2f}, {target_y:.2f}, {target_z:.2f}, {target_yaw_degree:.1f}°), '
            f'总超时={timeout:.0f}s')
        while rclpy.ok():
            remaining = timeout - (time.monotonic() - start)
            if remaining <= 0:
                self.get_logger().warning(f'步进超时: 已用{time.monotonic()-start:.0f}s')
                return False
            if self._is_interrupted():
                self.get_logger().info('步进被让位（cancel 或新 goal 抢占）')
                return False

            target_world = Coordinate(x=target_x, y=target_y, z=target_z)
            target_body = self._odom_to_body(target_world)

            p, target_odom, _ = self.get_state()
            target_target = target_odom.to_local_frame(target_world)

            # 机体坐标系误差 → 运动方向坐标系
            ex_body = target_body.x
            ey_body = target_body.y
            dist_xy = math.sqrt(target_target.x**2 + target_target.y**2)
            dist_3d = math.sqrt(dist_xy**2 + (target_z - p.z)**2)

            move_angle = math.atan2(ey_body, ex_body)
            base_step = self._calc_step_size(move_angle)

            ca = math.cos(move_angle)
            sa = math.sin(move_angle)
            e_along = ca * target_body.x + sa * target_body.y
            e_lateral = -sa * target_body.x + ca * target_body.y

            if e_along < base_step:
                self.get_logger().info(
                    f'步进结束: 前向误差{e_along:.3f}m < 基步长{base_step:.3f}m, '
                    f'剩余距离={dist_3d:.2f}m')
                break

            # 动态步长：横向误差越大步长越小
            step_along = base_step * math.exp(-LATERAL_LAMBDA * abs(e_lateral))

            dz_total = target_z - p.z
            drz_total = wrap_deg(target_yaw_degree - p.rz)
            steps_remaining = max(1, math.ceil(dist_xy / base_step))

            step_z = dz_total / steps_remaining
            step_rz = drz_total / steps_remaining

            vector_body = Coordinate(x=ca * step_along, y=sa * step_along, z=step_z, rz=step_rz)

            step_no += 1
            self.get_logger().info(
                f'步进第{step_no}步: 步长={step_along:.3f}m, '
                f'前向误差={e_along:.2f}m, 横向误差={e_lateral:.2f}m, '
                f'剩余距离={dist_3d:.2f}m, '
                f'步进向量=({vector_body.x:.3f}, {vector_body.y:.3f}, {vector_body.z:.3f}, {vector_body.rz:.2f}°)')

            # 步进目标 = 当前 target + 步进增量
            self.set_step(dx=vector_body.x, dy=vector_body.y, dz=vector_body.z, dyaw_deg=vector_body.rz)

            # 每一步用剩余时间（至少 1 秒）
            step_timeout = max(1.0, remaining)
            if not self._wait_step_convergence(move_angle, timeout=step_timeout):
                self.get_logger().warning(f'步进第{step_no}步收敛超时')

        # 最终目标
        remaining = timeout - (time.monotonic() - start)
        if remaining <= 0:
            self.get_logger().warning('步进最终段超时')
            return False
        self.get_logger().info(f'步进完成, 共{step_no}步, 发送最终目标等待到达')
        return self._cmd_and_wait(
            target_x, target_y, target_z, target_yaw_degree,
            timeout=remaining, tolerance=tolerance)

    # ═════════════════════════════════════════════════════════════════════════
    # Layer 5: 对外高级 API
    # ═════════════════════════════════════════════════════════════════════════

    # --- SET 系列 (绝对定位) ------------------------------------------------

    def setxyzrz(self, x: float, y: float, z: float, rz: float,
                 timeout: float = 60.0, axes: str = 'xyzrz',
                 tolerance=None) -> bool:
        """odom 系绝对位置 + 偏航。rz 单位为度。"""
        kw = {'tolerance': tolerance} if tolerance is not None else {}
        return self._cmd_and_wait(x, y, z, rz,
                                  timeout=timeout, axes=axes, **kw)

    def setxyz(self, x: float, y: float, z: float,
               timeout: float = 60.0) -> bool:
        """odom 系绝对位置（不改变偏航）。"""
        p, _, _ = self.get_state()
        return self._cmd_and_wait(x, y, z, p.rz,
                                  timeout=timeout, axes='xyz')

    def setxy(self, x: float, y: float, timeout: float = 60.0) -> bool:
        p, _, _ = self.get_state()
        return self._cmd_and_wait(x, y, p.z, p.rz,
                                  timeout=timeout, axes='xy')

    def setxyrz(self, x: float, y: float, rz: float,
                timeout: float = 60.0) -> bool:
        p, _, _ = self.get_state()
        return self._cmd_and_wait(x, y, p.z, rz,
                                  timeout=timeout, axes='xyrz')

    def setz(self, z: float, timeout: float = 60.0) -> bool:
        p, _, _ = self.get_state()
        return self._cmd_and_wait(p.x, p.y, z, p.rz,
                                  timeout=timeout, axes='z')

    def setrz(self, rz: float, timeout: float = 60.0) -> bool:
        p, _, _ = self.get_state()
        return self._cmd_and_wait(p.x, p.y, p.z, rz,
                                  timeout=timeout, axes='rz')

    def setx(self, x: float, timeout: float = 60.0) -> bool:
        p, _, _ = self.get_state()
        return self._cmd_and_wait(x, p.y, p.z, p.rz,
                                  timeout=timeout, axes='x')

    def sety(self, y: float, timeout: float = 60.0) -> bool:
        p, _, _ = self.get_state()
        return self._cmd_and_wait(p.x, y, p.z, p.rz, timeout=timeout, axes='y')

    # --- WMOVE 系列 (世界系步进) --------------------------------------------

    def wmovexyzrz(self, x: float, y: float, z: float, rz: float,
                   timeout: float = 60.0, tolerance=None) -> bool:
        kw = {'tolerance': tolerance} if tolerance is not None else {}
        return self._step_move_world(x, y, z, rz, timeout, **kw)

    def wmovexyz(self, x: float, y: float, z: float,
                 timeout: float = 60.0) -> bool:
        _, t, _ = self.get_state()
        return self._step_move_world(x, y, z, t.rz, timeout)

    def wmovexy(self, x: float, y: float, timeout: float = 60.0) -> bool:
        _, t, _ = self.get_state()
        return self._step_move_world(x, y, t.z, t.rz, timeout)

    def wmovexyrz(self, x: float, y: float, rz: float,
                  timeout: float = 60.0) -> bool:
        _, t, _ = self.get_state()
        return self._step_move_world(x, y, t.z, rz, timeout)

    def wmovez(self, z: float, timeout: float = 60.0) -> bool:
        _, t, _ = self.get_state()
        return self._step_move_world(t.x, t.y, z, t.rz, timeout)

    def wmoverz(self, rz: float, timeout: float = 60.0) -> bool:
        _, t, _ = self.get_state()
        return self._step_move_world(t.x, t.y, t.z, rz, timeout)

    def wmovex(self, x: float, timeout: float = 60.0) -> bool:
        _, t, _ = self.get_state()
        return self._step_move_world(x, t.y, t.z, t.rz, timeout)

    def wmovey(self, y: float, timeout: float = 60.0) -> bool:
        _, t, _ = self.get_state()
        return self._step_move_world(t.x, y, t.z, t.rz, timeout)

    # --- BMOVE 系列 (机体系步进) --------------------------------------------

    def bmovexyzrz(self, dx: float, dy: float, dz: float, drz: float,
                   timeout: float = 60.0, tolerance=None) -> bool:
        # BMOVE is measured-pose relative, matching the action target and the
        # skill safety predictor. A previous target can be stale after START
        # or a partially completed action; accumulating from it is unsafe.
        p, _, _ = self.get_state()
        off = p.body_to_world(dx, dy)
        kw = {'tolerance': tolerance} if tolerance is not None else {}
        return self._step_move_world(
            p.x + off.x, p.y + off.y, p.z + dz,
            p.rz + drz, timeout, **kw)

    def bmovexyz(self, dx: float, dy: float, dz: float,
                 timeout: float = 60.0) -> bool:
        p, _, _ = self.get_state()
        off = p.body_to_world(dx, dy)
        return self._step_move_world(
            p.x + off.x, p.y + off.y, p.z + dz,
            p.rz, timeout)

    def bmovexy(self, dx: float, dy: float, timeout: float = 60.0) -> bool:
        p, _, _ = self.get_state()
        off = p.body_to_world(dx, dy)
        return self._step_move_world(
            p.x + off.x, p.y + off.y, p.z,
            p.rz, timeout)

    def bmovexyrz(self, dx: float, dy: float, drz: float,
                  timeout: float = 60.0) -> bool:
        p, _, _ = self.get_state()
        off = p.body_to_world(dx, dy)
        return self._step_move_world(
            p.x + off.x, p.y + off.y, p.z,
            p.rz + drz, timeout)

    def bmovez(self, dz: float, timeout: float = 60.0) -> bool:
        p, _, _ = self.get_state()
        return self._step_move_world(
            p.x, p.y, p.z + dz,
            p.rz, timeout)

    def bmoverz(self, drz: float, timeout: float = 60.0) -> bool:
        p, _, _ = self.get_state()
        return self._step_move_world(
            p.x, p.y, p.z,
            p.rz + drz, timeout)

    def bmovex(self, dx: float, timeout: float = 60.0) -> bool:
        return self.bmovexy(dx, 0.0, timeout=timeout)

    def bmovey(self, dy: float, timeout: float = 60.0) -> bool:
        return self.bmovexy(0.0, dy, timeout=timeout)

    # --- TRAVEL 系列 (直线移动) ---------------------------------------------

    def _travel_world(self, x_w: float, y_w: float, z: float = 0.0, rz: float = 0.0,
                      timeout: float = 60.0, tolerance=None) -> bool:
        """直线移动基础函数：先转向目标方向，再沿 body-X 步进前进。

        IMPORTANT: the heading must be computed from the CURRENT POSE, not from
        the previous commanded target.  Using the target made a pure vertical
        BTRAVEL (dx=dy=0, dz!=0) see a stale horizontal error and rotate 180°
        before diving; that was observed as an "unexplained large turn".
        """
        deadline = time.monotonic() + max(0.0, float(timeout))
        p, _, _ = self.get_state()
        target_x = x_w
        target_y = y_w
        target_z = z
        dx_w = target_x - p.x
        dy_w = target_y - p.y

        dist_xy = math.sqrt(dx_w**2 + dy_w**2)
        if dist_xy > 0.01:
            target_yaw = math.degrees(math.atan2(dy_w, dx_w))
            self.get_logger().info(
                f'直线移动 第一阶段(转向): 目标朝向{target_yaw:.1f}°, '
                f'当前朝向{p.rz:.1f}°')
            turned = self._step_move_world(p.x, p.y, p.z, target_yaw,
                                            timeout=timeout)
            remaining = deadline-time.monotonic()
            if not turned or remaining <= 0:
                return False
            self.get_logger().info(
                f'直线移动 第二阶段(前进): 目标=({target_x:.2f}, {target_y:.2f}), '
                f'距离={dist_xy:.2f}m')
            kw = {'tolerance': tolerance} if tolerance is not None else {}
            return self._step_move_world(
                target_x, target_y, target_z, target_yaw,
                timeout=remaining, **kw)
        else:
            self.get_logger().info(
                f'直线移动: 距离过短({dist_xy:.3f}m), 直发深度/偏航')
        self.get_logger().info(
            f'开始最终定位: 目标=({target_x:.2f}, {target_y:.2f}, {target_z:.2f}, {rz:.1f}°)')
        kw = {'tolerance': tolerance} if tolerance is not None else {}
        return self._step_move_world(
            target_x, target_y, target_z, rz,
            timeout=timeout, **kw)


    # ═════════════════════════════════════════════════════════════════════════
    # Action Server 回调
    # ═════════════════════════════════════════════════════════════════════════

    def _action_goal_cb(self, goal_request):
        # 锁存急停期间拒绝一切新运动 goal（第三道防线，见 /basic_motion/estop）。
        if self._estop_latched:
            self.get_logger().error(
                'Action goal REJECTED: estop latched; call '
                '/basic_motion/clear_estop before sending motion goals')
            return GoalResponse.REJECT
        # 代号 +1 => 正在执行的命令会在下一次 poll 看到并让位。这里**不**拒绝
        # 新 goal：需求是"新命令赢"（边走边看，看到目标就换命令），拒绝会让旧命令
        # 继续跑完。
        with self._goal_lock:
            self._goal_generation += 1
            generation = self._goal_generation
        self.get_logger().info(
            f'Action goal received (gen {generation}): '
            f'cmd_type={goal_request.cmd_type}, '
            f'axes="{goal_request.axes}", target={list(goal_request.target)}, '
            f'timeout={goal_request.timeout:.1f}s, '
            f'hold_on_timeout={goal_request.hold_on_timeout}')
        return GoalResponse.ACCEPT

    def _action_cancel_cb(self, _goal_handle):
        self.get_logger().info('Action cancel requested, accepting')
        return CancelResponse.ACCEPT

    def _action_execute_cb(self, goal_handle):
        """串行化入口：同一时刻只有一个命令在执行（= 只有一个 setpoint 写者）。

        拿锁的等待很短：正在执行的命令会在下一次 poll（``_wait_reached`` /
        ``_wait_step_convergence`` 里，≤100 ms）看到代号变了并收尾让位（见
        :meth:`_is_interrupted`）。因此新命令最多等一个 poll 周期，而不是等旧命令
        跑完 —— 这是"抢占"，不是"排队"。

        等待期间若又来了更新的 goal，本命令**直接让位**（不执行），保证最新命令赢。

        ``started`` 是 ``elapsed_s`` 的起点（"从 execute 开始"）。它是**局部变量**：
        等待锁的命令不能覆盖正在执行命令的起始时刻，所以共享的
        ``_action_start_time`` 只在真正执行时（拿到锁后）才写。
        """
        started = time.monotonic()
        with self._goal_lock:
            my_gen = self._goal_generation

        with self._exec_lock:
            with self._goal_lock:
                superseded_while_waiting = self._goal_generation != my_gen
                if not superseded_while_waiting:
                    self._my_generation = my_gen
                    self._action_goal_handle = goal_handle
                    self._action_start_time = started

            if superseded_while_waiting:
                # 等锁期间被更新：本命令一次都没执行过，不需要收尾（上一条命令
                # 在让位时已经 hold，抢占它的那条会下发自己的目标）。
                self.get_logger().info(
                    f'Action: SUPERSEDED while waiting for the executor lock '
                    f'(gen {my_gen} -> {self._goal_generation}); yielding without '
                    f'executing')
                goal_handle.abort()
                return self._make_result(
                    BasicMotion.Result.SUPERSEDED, False, "superseded", started)

            try:
                return self._execute_command(goal_handle, started)
            finally:
                # 退出前把共享状态清干净；持锁期间不会有别的命令读到这里
                with self._goal_lock:
                    self._my_generation = None
                    self._action_goal_handle = None
                    self._action_target = None
                    self._action_continuous = False
                    self._action_start_time = None

    def _execute_command(self, goal_handle, start_time: float = None):
        """执行一条命令（已持有 :attr:`_exec_lock`）。

        ``start_time`` 只用于 ``Result.elapsed_s``；缺省按"现在"算。
        """
        req = goal_handle.request
        if start_time is None:
            start_time = time.monotonic()

        # 锁存急停期间，即使 goal 是在 latch 之前被 accept 的（executor 竞态），
        # 也绝不执行。Result 用 REJECTED，message 说明怎么解除。
        if self._estop_latched:
            self.get_logger().error(
                'Action rejected: estop latched (clear_estop first)')
            goal_handle.abort()
            return self._make_result(
                BasicMotion.Result.REJECTED, False,
                "estop latched, call /basic_motion/clear_estop first", start_time)

        # START: 初始化 odom 原点。唯一的硬前置是**必须已经收到过一帧位姿**：
        # 没有它 start() 只能把原点钉在默认 (0,0,0)，之后 odom 就等于 map，
        # Agent 的目标/安全校验全部错位（GPU 有头模式启动比 nav_sim 慢时实测）。
        if req.cmd_type == BasicMotion.Goal.START:
            if not self._pose_received:
                self.get_logger().error(
                    'Action START rejected: no /zit6/state/odom received yet; '
                    'refusing to set the odom origin from an unknown pose')
                goal_handle.abort()
                return self._make_result(
                    BasicMotion.Result.NOT_READY, False,
                    "not_ready: no pose received yet, cannot set odom origin",
                    start_time)
            self.get_logger().info('Action START: initializing odom origin')
            if not self.start():
                goal_handle.abort()
                return self._make_result(BasicMotion.Result.NOT_READY, False,
                                         "MCU origin not confirmed", start_time)
            goal_handle.succeed()
            self.get_logger().info('Action START: done')
            return self._make_result(
                BasicMotion.Result.OK, True, "odom origin set", start_time)

        # ── 参数校验 ──────────────────────────────────────────
        if len(req.target) != 4:
            self.get_logger().error(
                f'Action rejected: target needs 4 values [x,y,z,yaw], '
                f'got {len(req.target)}')
            goal_handle.abort()
            return self._make_result(
                BasicMotion.Result.INVALID, False,
                f"target needs 4 values [x, y, z, yaw], got {len(req.target)}",
                start_time)

        if self._origin is None:
            self.get_logger().error(
                'Action rejected: odom origin not set, send START first')
            goal_handle.abort()
            return self._make_result(
                BasicMotion.Result.NOT_READY, False,
                "odom origin not set, call start() first", start_time)

        # Normal ARM needs ten new heartbeats after SetOrigin; also tolerate brief
        # sim/sensor odom pauses (< 1.5s) without immediately aborting as "not armed".
        deadline = time.monotonic() + 3.0
        while ((not self.status.is_armed or not self._fresh_pose())
               and time.monotonic() < deadline and not self._is_interrupted()):
            time.sleep(0.02)
        if self._is_interrupted():
            goal_handle.abort()
            return self._make_result(BasicMotion.Result.NOT_READY, False,
                                     "waiting for valid odom and ARM (interrupted)", start_time)
        if not self._origin_generation or not self.status.is_armed:
            goal_handle.abort()
            return self._make_result(BasicMotion.Result.NOT_READY, False,
                                     "waiting for valid odom and ARM (not armed)", start_time)
        if not self._fresh_pose():
            age = time.monotonic() - self._sample_at if self._pose_received else float('inf')
            goal_handle.abort()
            return self._make_result(BasicMotion.Result.NOT_READY, False,
                                     f"waiting for valid odom and ARM (odom stale {age:.2f}s)", start_time)
        if time.monotonic() - self._status_at > 1.0:
            age = time.monotonic() - self._status_at
            goal_handle.abort()
            return self._make_result(BasicMotion.Result.NOT_READY, False,
                                     f"waiting for valid odom and ARM (status stale {age:.2f}s)", start_time)
        if (not all(map(math.isfinite, req.target)) or
                (req.cmd_type in (BasicMotion.Goal.BFORCE, BasicMotion.Goal.WFORCE)
                 and any(abs(v) > 1.0 for v in req.target))):
            goal_handle.abort()
            return self._make_result(BasicMotion.Result.INVALID, False,
                                     "invalid target or force outside [-1, 1]", start_time)
        x, y, z, yaw = req.target
        if req.update_only and req.cmd_type != BasicMotion.Goal.SET:
            goal_handle.abort()
            return self._make_result(BasicMotion.Result.INVALID,False,
                                     'update_only requires SET',start_time)
        try:
            tols = resolve_tolerances(getattr(req, 'tolerance', ()))
        except ValueError as exc:
            goal_handle.abort()
            return self._make_result(BasicMotion.Result.INVALID, False,
                                     str(exc), start_time)
        timeout = self.effective_timeout(req.timeout)
        if req.timeout <= 0:
            self.get_logger().info(
                f'timeout: 请求={req.timeout:.1f}s (≤0) → 默认 '
                f'{self.default_timeout_s:.1f}s → 生效 {timeout:.1f}s')
        elif abs(timeout - req.timeout) > 1e-6:
            self.get_logger().warning(
                f'timeout: 请求={req.timeout:.1f}s 超范围 → 钳制到 '
                f'{timeout:.1f}s (允许区间 [{MIN_TIMEOUT_S:.1f}, '
                f'{self.max_timeout_s:.1f}]s)')
        p, t, _ = self.get_state()

        # 速度/推力类：到期需要"收尾为原地保持"，否则 MCU 会一直执行最后一条
        # 速度/推力目标；位置类没有这个概念。
        continuous = req.cmd_type in (
            BasicMotion.Goal.WVELOCITY, BasicMotion.Goal.BVELOCITY,
            BasicMotion.Goal.WFORCE, BasicMotion.Goal.BFORCE,
        )
        hold_on_success = False
        self._action_continuous = continuous
        if req.duration > 0 and not continuous:
            self.get_logger().warning(
                f'Action {cmd_type_names().get(req.cmd_type, req.cmd_type)}: '
                f'duration={req.duration:.1f}s 被忽略（只有速度/推力类使用；'
                f'位置类请用 timeout）')

        # ── 派发运动类型 ──────────────────────────────────────
        type_name = cmd_type_names().get(req.cmd_type, f'UNKNOWN({req.cmd_type})')
        self.get_logger().info("============================="f'动作 {type_name}: axes="{req.axes}"开始'"=============================")
        self.get_logger().info(
            f'Action {type_name}: axes="{req.axes}", '
            f'target=[{x:.2f}, {y:.2f}, {z:.2f}, {yaw:.1f}], '
            f'pose=[{p.x:.2f}, {p.y:.2f}, {p.z:.2f}, {p.rz:.1f}], '
            f'timeout={timeout:.1f}s')

        if req.cmd_type == BasicMotion.Goal.SET:
            tx, ty, tz, tyaw = fuse_target_axes(
                req.axes, (x, y, z, yaw), (t.x, t.y, t.z, t.rz))
            self._action_target = {'x': tx, 'y': ty, 'z': tz, 'yaw': tyaw}
            if req.update_only:
                self.set_world(tx,ty,tz,tyaw)
                success=True
            else:
                success = self.setxyzrz(tx, ty, tz, tyaw, timeout=timeout, axes=req.axes, tolerance=tols)

        elif req.cmd_type == BasicMotion.Goal.WMOVE:
            tx, ty, tz, trz = fuse_target_axes(
                req.axes, (x, y, z, yaw), (t.x, t.y, t.z, t.rz))
            self._action_target = {'x': tx, 'y': ty, 'z': tz, 'yaw': trz}
            success = self.wmovexyzrz(tx, ty, tz, trz, timeout=timeout, tolerance=tols)
        elif req.cmd_type == BasicMotion.Goal.BMOVE:
            off = p.body_to_world(x, y)
            self._action_target = {'x': p.x + off.x, 'y': p.y + off.y,
                                   'z': p.z + z, 'yaw': p.rz + yaw}
            self.get_logger().info(
                f'BMOVE坐标变换: body偏移=({x:.2f}, {y:.2f}) '
                f'→ world偏移=({off.x:.2f}, {off.y:.2f}) '
                f'当前yaw={p.rz:.1f}°')
            success = self.bmovexyzrz(x, y, z, yaw, timeout=timeout, tolerance=tols)
        elif req.cmd_type == BasicMotion.Goal.WTRAVEL:
            tx, ty, tz, trz = fuse_target_axes(
                req.axes, (x, y, z, yaw), (t.x, t.y, t.z, t.rz))
            self._action_target = {'x': tx, 'y': ty,
                                   'z': tz, 'yaw': trz}
            self.get_logger().info(
                f'WTRAVEL: 目标=({tx:.2f}, {ty:.2f}, {tz:.2f}), '
                f'方向角={math.degrees(math.atan2(ty - t.y, tx - t.x)):.1f}°')
            success = self._travel_world(tx, ty, tz, trz, timeout=timeout, tolerance=tols)
        elif req.cmd_type == BasicMotion.Goal.BTRAVEL:
            off = p.body_to_world(x, y)
            tx_w = p.x + off.x
            ty_w = p.y + off.y
            tz_w = p.z + z
            self._action_target = {'x': tx_w, 'y': ty_w,
                                   'z': tz_w, 'yaw': p.rz}
            self.get_logger().info(
                f'BTRAVEL: body偏移=({x:.2f}, {y:.2f}) '
                f'→ world偏移=({off.x:.2f}, {off.y:.2f})')
            success = self._travel_world(tx_w, ty_w, tz_w, p.rz, timeout=timeout, tolerance=tols)
        elif req.cmd_type in (BasicMotion.Goal.WVELOCITY,
                              BasicMotion.Goal.BVELOCITY):
            world = req.cmd_type == BasicMotion.Goal.WVELOCITY
            prev = (self._velocity_target['x'], self._velocity_target['y'],
                    self._velocity_target['z'], self._velocity_target['rz'])
            vx, vy, vz, vyaw_rate = fuse_target_axes(req.axes, (x, y, z, yaw), prev)
            self._velocity_target = {'x': vx, 'y': vy, 'z': vz, 'rz': vyaw_rate}
            duration = self.effective_duration(req.duration, timeout)
            self.get_logger().info(
                f'动作 {type_name}（{"世界系" if world else "机体系"}）: '
                f'v=({vx:.3f}, {vy:.3f}, {vz:.3f}) m/s, vyaw={vyaw_rate:.1f}°/s, '
                f'保持 {duration:.1f}s')
            if req.axes and req.axes != 'xyzrz':
                # D10=A（沿用上一目标）：没列出的轴会继续吃到上一条命令的值。
                # 静默沿用很容易让人以为"只改了 x"，这里把沿用的值打出来。
                self.get_logger().info(
                    f'  沿用上条速度目标: ({prev[0]:.3f}, {prev[1]:.3f}, '
                    f'{prev[2]:.3f}) m/s, vyaw={prev[3]:.1f}°/s')
            self._send_velocity(world, vx, vy, vz, vyaw_rate)
            success = self._wait_duration(duration)
            hold_on_success = success

        elif req.cmd_type in (BasicMotion.Goal.WFORCE, BasicMotion.Goal.BFORCE):
            world = req.cmd_type == BasicMotion.Goal.WFORCE
            prev = (self._force_target['x'], self._force_target['y'],
                    self._force_target['z'], self._force_target['rz'])
            fx, fy, fz, mz = fuse_target_axes(req.axes, (x, y, z, yaw), prev)
            self._force_target = {'x': fx, 'y': fy, 'z': fz, 'rz': mz}
            duration = self.effective_duration(req.duration, timeout)
            self.get_logger().info(
                f'动作 {type_name}（{"世界系" if world else "机体系"}）: '
                f'F=({fx:.1f}, {fy:.1f}, {fz:.1f}), Mz={mz:.1f}, '
                f'保持 {duration:.1f}s')
            self._send_force(world, fx, fy, fz, mz)
            success = self._wait_duration(duration)
            hold_on_success = success

        elif req.cmd_type == BasicMotion.Goal.STAY:
            # 纯 latch：把目标设成当前位姿后**立即**返回，不阻塞、不吃 duration。
            self._hold_current_position()
            p_now, _, _ = self.get_state()
            self._action_target = {'x': p_now.x, 'y': p_now.y,
                                   'z': p_now.z, 'yaw': p_now.rz}
            success = True
            self.get_logger().info(
                f'动作 STAY: 已在 ({p_now.x:.2f}, {p_now.y:.2f}, {p_now.z:.2f}, '
                f'{p_now.rz:.1f}°) 锁住')
        else:
            self.get_logger().error(f'Action rejected: unknown cmd_type={req.cmd_type}')
            goal_handle.abort()
            return self._make_result(
                BasicMotion.Result.INVALID, False,
                f"unknown cmd_type: {req.cmd_type}", start_time)

        if not self._origin_generation:
            goal_handle.abort()
            return self._make_result(BasicMotion.Result.NOT_READY, False,
                                     "MCU origin changed during motion", start_time)
        if success:
            if hold_on_success:
                # 速度/推力**正常到期**也要收尾：MCU 不会自己忘掉最后一条速度目标，
                # 不收尾就等于"命令结束了但船还在走"。
                self._hold_current_position()
                self.get_logger().info(
                    f'Action {type_name}: DONE (到时收尾为原地保持)')
                goal_handle.succeed()
                return self._make_result(
                    BasicMotion.Result.OK, True, "duration elapsed", start_time)
            self.get_logger().info(
                f'Action {type_name}: SUCCESS, '
                f'final_target=({self._action_target["x"]:.2f}, '
                f'{self._action_target["y"]:.2f}, '
                f'{self._action_target["z"]:.2f}, '
                f'{self._action_target["yaw"]:.1f})')
            goal_handle.succeed()
            return self._make_result(BasicMotion.Result.OK, True, "", start_time)

        if self._is_interrupted():
            # 被打断 —— 显式 cancel 或 被新 goal 抢占。需求："动作被打断的时候
            # 就应该用 position"：把目标设成当前位姿，主动刹住并在原地保持，
            # 而不是让 MCU 继续执行上一条（速度/推力命令下这尤其重要）。
            #
            # 这里仍在 _exec_lock 内，所以这条 hold 一定**先于**抢占它的新命令
            # 的目标下发（新命令拿不到锁），顺序是对的。
            self._hold_current_position()
            if goal_handle.is_cancel_requested:
                self.get_logger().info(
                    f'Action {type_name}: CANCELLED (已收尾为原地保持)')
                goal_handle.canceled()
                return self._make_result(
                    BasicMotion.Result.CANCELLED, False, "cancelled", start_time)
            self.get_logger().info(
                f'Action {type_name}: SUPERSEDED by a newer goal '
                f'(已收尾为原地保持)')
            goal_handle.abort()
            return self._make_result(
                BasicMotion.Result.SUPERSEDED, False, "superseded", start_time)

        # 超时。**默认（hold_on_timeout=false）不是"被打断"**：不主动 hold，
        # 沿用既有语义（MCU 会继续走向原目标）。改默认值会动到 task_runner 的
        # 既有超时行为，所以"超时即停"只能由客户端显式要求。
        if req.hold_on_timeout:
            self._hold_current_position()
            self.get_logger().warning(
                f'Action {type_name}: TIMEOUT '
                f'(hold_on_timeout=true → 已收尾为原地保持)')
        else:
            self.get_logger().error(f'Action {type_name}: TIMEOUT')
        goal_handle.abort()
        return self._make_result(
            BasicMotion.Result.TIMEOUT, False, "motion timeout", start_time)

    def _action_feedback_cb(self):
        # 一次持锁读这几个字段：`_execute_command` 退出时会一起清空，分开读可能拿到
        # "handle 非空但 target 已清" 的中间态。
        with self._goal_lock:
            gh = self._action_goal_handle
            t = self._action_target
            continuous = self._action_continuous
            vt = dict(self._velocity_target)
            started = self._action_start_time
        if gh is None:
            return
        feedback = BasicMotion.Feedback()
        # elapsed_s：与 Result.elapsed_s 同一起点（execute 开始）。
        feedback.elapsed_s = (0.0 if started is None
                              else max(0.0, time.monotonic() - started))
        with self._state_lock:
            if t is not None:
                dx = t['x'] - self.pose.x
                dy = t['y'] - self.pose.y
                dz = t['z'] - self.pose.z
                feedback.distance_remaining = float(
                    math.sqrt(dx**2 + dy**2 + dz**2))
            else:
                # 速度/推力命令没有位置目标，"剩余距离"无意义 —— 报 0 而不是
                # 拿上一次位置目标充数（那会让客户端以为还在跑定位）。
                feedback.distance_remaining = 0.0
            # 机体实测速度：linear 是 m/s，`vel_body['rz']` 是 **rad/s**，
            # 转成 **度/秒** 以与 target 的约定一致（见 action 文件里的单位说明）。
            vx = float(self.vel_body.get('x', 0.0))
            vy = float(self.vel_body.get('y', 0.0))
            vz = float(self.vel_body.get('z', 0.0))
            feedback.velocity_current = [
                vx, vy, vz,
                math.degrees(float(self.vel_body.get('rz', 0.0))),
            ]
            feedback.control_level = int(getattr(self.status, 'control_level', 0))
        # eta_s：剩余距离 / 实测合速度（机体线速度模长）；速度太小给 -1。
        # 速度/推力命令没有位置目标 ⇒ ETA 未知，同样 -1（"未知"不是"马上到"）。
        if t is not None:
            speed = math.sqrt(vx ** 2 + vy ** 2 + vz ** 2)
            feedback.eta_s = float(
                estimate_eta_s(feedback.distance_remaining, speed))
            feedback.target_active = [float(t['x']), float(t['y']),
                                      float(t['z']), float(t['yaw'])]
        else:
            feedback.eta_s = -1.0
            feedback.target_active = []
        # 速度目标只在速度命令下有意义；其它命令报全 0（不是"沿用"）。
        feedback.velocity_target = [
            float(vt['x']), float(vt['y']), float(vt['z']), float(vt['rz']),
        ] if continuous else [0.0, 0.0, 0.0, 0.0]
        gh.publish_feedback(feedback)


    def _publish_pose_info(self):
        """Publish origin, robot pose, and target pose at 30Hz.

        Before the first ``/zit6/state/odom`` arrives the internal pose is a
        default zero coordinate: publishing it would make upstream nodes treat
        it as a valid measurement (the agent then calls START and pins the odom
        origin to (0,0,0)).  Stay silent until a real pose exists.
        """
        if not self._fresh_pose():
            return
        msg = PoseInfo()
        with self._state_lock:
            msg.stamp = self._pose_stamp
            if self._origin is not None:
                msg.origin_x = float(self._origin.x)
                msg.origin_y = float(self._origin.y)
                msg.origin_z = float(self._origin.z)
                msg.origin_yaw = float(self._origin.rz)
            msg.robot_x = float(self.pose.x)
            msg.robot_y = float(self.pose.y)
            msg.robot_z = float(self.pose.z)
            msg.robot_roll = float(self.pose.rx)
            msg.robot_pitch = float(self.pose.ry)
            msg.robot_yaw = float(self.pose.rz)
            msg.target_x = float(self._target.x)
            msg.target_y = float(self._target.y)
            msg.target_z = float(self._target.z)
            msg.target_yaw = float(self._target.rz)
        self.pub_pose.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = BasicMotionNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    # ── 信号处理（为什么不能直接用 rclpy 默认的）────────────────────────────
    # `rclpy.init()` 默认会装它自己的 SIGINT 处理器，而那个处理器在 `spin()` 返回
    # **之前**就把上下文 shutdown 了。于是 `finally` 里的 `emergency_stop()` 面对
    # 的是一个已死的上下文：publish 直接抛异常。
    # 2026-10-12 实测就是这样：订阅 `/zit6/cmd/setpoint` 在退出期间收到 **0 条**
    # 新消息，进程 `exit code 1`。等于"以为发了推力归零，其实一条都没发出去"。
    #
    # 所以先撤掉 rclpy 的处理器，换成只抛 `KeyboardInterrupt` 的：shutdown 留给
    # `finally`，收尾就能在上下文还活着的时候完成。
    try:
        rclpy.signals.uninstall_signal_handlers()
    except Exception as exc:
        node.get_logger().warning(f'无法撤销 rclpy 信号处理器: {exc}')

    interrupt_count = [0]

    def _on_signal(signum, _frame):
        # 第二次信号 = 用户不耐烦了。恢复默认处置再发一次，让它硬退出 ——
        # 否则收尾卡住（例如 DDS 卡死）时连 Ctrl+C 都杀不掉。
        interrupt_count[0] += 1
        if interrupt_count[0] > 1:
            node.get_logger().warning('再次收到中断信号，强制退出')
            signal.signal(signum, signal.SIG_DFL)
            os.kill(os.getpid(), signum)
            return
        raise KeyboardInterrupt

    for _sig in (signal.SIGINT, signal.SIGTERM):
        try:
            signal.signal(_sig, _on_signal)
        except ValueError:
            pass          # 不在主线程时装不上，忽略（正常启动不会走到这里）

    try:
        executor.spin()
    except KeyboardInterrupt:
        node.get_logger().info('收到中断信号，开始收尾')
    finally:
        # 顺序很重要：先让正在执行的命令让位（否则 executor.shutdown() 要等它
        # 跑满 duration），再发推力归零，最后才关 executor。
        node.request_shutdown()
        node.emergency_stop()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
