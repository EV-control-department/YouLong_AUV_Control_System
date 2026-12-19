"""
箭头对准 + ArUco 读数 + 短暂出水子任务。

仅在 ``arrow_surface`` 任务执行期间存活。构造函数创建下视检测 + 前视
ArUco ID 订阅，``destroy()`` 清理所有资源，不会对其他任务产生副作用。
"""

import threading
import time

from uv_msgs.action import BasicMotion
from uv_msgs.msg import DetectionArray
from std_msgs.msg import Int32MultiArray


def _wrap_degrees(angle: float) -> float:
    """将角度归一化到 [-180, 180]。"""
    while angle > 180.0:
        angle -= 360.0
    while angle < -180.0:
        angle += 360.0
    return angle


class ArrowSurfacer:
    """箭头对准子任务 — 对准可见箭头，读取 ArUco，出水。"""

    def __init__(self, node, params: dict):
        self._node = node
        self._logger = node.get_logger()
        self._stopped = False

        # ── 箭头 class_id（可通过 tasks.json 参数覆盖）
        # 默认值为实机模型顺序: arrow=0, yellow=8, red=4, green=2
        self._arrow_cid = int(params.get('arrow_class_id', 0))

        # ── 扇区参数 ──
        self._sector_x = float(params.get('sector_x', 0.0))
        self._sector_y = float(params.get('sector_y', 0.0))
        self._yellow_cid = int(params.get('yellow_class_id', 8))
        self._red_cid    = int(params.get('red_class_id', 4))
        self._green_cid  = int(params.get('green_class_id', 2))
        self._view_yaw = float(params.get('view_yaw', 90.0))
        # 指定投掷扇区：'yellow' / 'green' / 'red'，空=ArUco 读取映射
        self._target_sector = str(params.get('target_sector', '')).strip().lower()
        # 对准后 BMOVE 位移（机体系 x/y）：让信号弹撒放器对准扇区中心
        self._drop_offset_x = float(params.get('drop_offset_x', 0.25))
        self._drop_offset_y = float(params.get('drop_offset_y', 0.15))
        # 完整流程参数
        self._surface_depth = float(params.get('surface_depth', -1.0))    # 出水深度偏移
        self._recover_depth = float(params.get('recover_depth', 0.4))     # 出水后恢复深度
        self._sector_travel_z = float(params.get('sector_travel_z', 0.4)) # 前往扇区深度
        self._servo_reset_delay = float(params.get('servo_reset_delay', 4.0))  # 投球后复位延时
        self._servo_reset_angle = float(params.get('servo_reset_angle',
                                                    getattr(node, 'ANGLE_INIT', 0.0)))
        # 投球前下潜/投球后回升量（NED z 正=下）与中间稳定延时
        self._dive_offset = float(params.get('dive_offset', 0.3))
        self._drop_settle = float(params.get('drop_settle', 3.0))

        # 前视 ArUco 搜索微步（非阻塞）
        self._aruco_rot_step = float(params.get('aruco_rot_step', 1.0))    # 旋转微步 (°/步)
        self._aruco_z_step = float(params.get('aruco_z_step', 0.01))       # 深度微步 (m/步)

        # ── 感知订阅 ──
        self._lock = threading.RLock()
        self._down_detections = {}   # camera_name → (monotonic, DetectionArray)
        self._aruco_ids = set()      # 累积收集的 ArUco marker ID
        self._subs = []

        for cam in ('down_left', 'down_right'):
            self._subs.append(node.create_subscription(
                DetectionArray, f'/perception/detection/{cam}',
                lambda msg, c=cam: self._det_cb(c, msg), 10))
        self._subs.append(node.create_subscription(
            Int32MultiArray, '/perception/aruco/ids', self._aruco_cb, 10))

        self._logger.info('ArrowSurfacer created')

    # ── 感知回调 ──────────────────────────────────────────────────────

    def _det_cb(self, camera_name: str, msg: DetectionArray):
        with self._lock:
            self._down_detections[camera_name] = (time.monotonic(), msg)

    def _aruco_cb(self, msg: Int32MultiArray):
        for mid in msg.data:
            if 1 <= mid <= 6:
                if mid not in self._aruco_ids:
                    self._aruco_ids.add(int(mid))
                    self._logger.info(
                        f'ArrowSurfacer: ArUco marker #{mid} detected '
                        f'(total: {sorted(self._aruco_ids)})')

    # ── 感知融合 ──────────────────────────────────────────────────────

    def _best_detection(self, class_ids=None):
        """返回指定 class_id 中置信度最高的 Detection，或 None。"""
        wanted = None if class_ids is None else set(class_ids)
        max_age = 0.60
        now = time.monotonic()
        candidates = []
        with self._lock:
            arrays = list(self._down_detections.items())
        for _camera_name, (received_at, array) in arrays:
            if now - received_at > max_age:
                continue
            for det in array.detections:
                if wanted is not None and det.class_id not in wanted:
                    continue
                candidates.append(det)
        if not candidates:
            return None
        return max(candidates, key=lambda d: d.confidence)

    def _search_sector(self, color_name: str, sector_cid: int) -> bool:
        """左右横移搜索扇区（世界 y 轴，非阻塞微步）。

        左（y+1m）→回中→右（y-1m）→回中，步间查扇区。
        找到返回 True；找不到按颜色兜底偏置（red→+1m/yellow→-1m/green→0）返回 False。
        """
        sweep = 1.0          # 横移幅度 (m)
        micro_step = 0.01    # 微步 (m)

        def _sweep(dy_total, label):
            n = max(1, round(abs(dy_total) / micro_step))
            step = dy_total / n
            for _ in range(n):
                if self._stopped:
                    return False
                ty = self._node._cmd_y + step
                self._node._send_action_goal(
                    BasicMotion.Goal.SET,
                    [self._node._cmd_x, ty, self._node._cmd_z,
                     self._node._cmd_yaw],
                    'y', timeout=0.01, quiet=True)
                self._node._cmd_y = ty
                if self._best_detection([sector_cid]) is not None:
                    self._logger.info(
                        f'ArrowSurfacer: {color_name} sector found '
                        f'during {label} sweep')
                    return True
            return False

        # 左（y+1）→回中→右（y-1）→回中
        for label, dy in (('left', sweep), ('return', -sweep),
                          ('right', -sweep), ('center', sweep)):
            if self._sweep(dy, label):
                return True

        # 找不到 → 按颜色兜底偏置（红左/黄右/绿原地）
        offset = {'red': sweep, 'yellow': -sweep}.get(color_name, 0.0)
        if offset != 0.0:
            self._logger.warn(
                f'ArrowSurfacer: {color_name} sector not found, '
                f'offset y{offset:+.1f}m')
            return self._sweep(offset, 'fallback')
        self._logger.warn(
            f'ArrowSurfacer: {color_name} sector not found, drop in place')
        return False

    # ── ArUco → 扇区映射 ───────────────────────────────────────────

    _ARUCO_SECTOR = {
        1: 'yellow', 2: 'yellow',
        3: 'green',  4: 'green',
        5: 'red',    6: 'red',
    }

    def _aruco_to_sector(self):
        """Return ``(color_name, class_id)`` or None if no ArUco ID detected."""
        if not self._aruco_ids:
            return None
        mid = min(self._aruco_ids)
        color = self._ARUCO_SECTOR.get(mid)
        if color is None:
            return None
        cid = {'yellow': self._yellow_cid,
               'red':    self._red_cid,
               'green':  self._green_cid}[color]
        return (color, cid)

    # ── 前视 ArUco 搜索 ────────────────────────────────────────────

    def _search_aruco_frontal(self):
        """前视搜索 ArUco tag（非阻塞微步）：旋转 ±15° + 下潜上升 0.2m，最多 2 轮。

        每步 SET/BMOVE + timeout 0.01s，步间检查 _aruco_ids，发现即返回。
        """
        if self._aruco_ids:
            return  # 已有数据，无需搜索

        self._logger.info(
            'ArrowSurfacer: no ArUco ID yet, starting frontal search')

        yaw_amp = 15.0                       # 旋转幅度 (°)
        z_amp = 0.2                          # 深度幅度 (m)
        rot_step = self._aruco_rot_step      # 旋转微步 (°/步)
        z_step = self._aruco_z_step          # 深度微步 (m/步)

        for rnd in range(2):
            if self._stopped or self._aruco_ids:
                return
            self._logger.info(f'ArrowSurfacer: ArUco search round {rnd + 1}/2')

            # ── 旋转扫描：view_yaw → +15° → -15° → view_yaw ──
            for target_yaw in (self._view_yaw + yaw_amp,
                               self._view_yaw - yaw_amp,
                               self._view_yaw):
                cur = self._node._cmd_yaw
                delta = _wrap_degrees(target_yaw - cur)
                n = max(1, round(abs(delta) / rot_step))
                step = delta / n
                for _ in range(n):
                    if self._stopped or self._aruco_ids:
                        return
                    cur = _wrap_degrees(cur + step)
                    self._node._send_action_goal(
                        BasicMotion.Goal.SET,
                        [self._node._cmd_x, self._node._cmd_y,
                         self._node._cmd_z, cur],
                        'rz', timeout=0.01, quiet=True)
                    self._node._cmd_yaw = cur
                if self._aruco_ids:
                    self._logger.info(
                        f'ArrowSurfacer: ArUco found at yaw≈{cur:.1f}°: '
                        f'{sorted(self._aruco_ids)}')
                    return

            # ── 深度扫描：下潜 0.2 → 上升 0.2 ──
            for dz_total in (z_amp, -z_amp):
                n = max(1, round(abs(dz_total) / z_step))
                step = dz_total / n
                for _ in range(n):
                    if self._stopped or self._aruco_ids:
                        return
                    self._node._send_action_goal(
                        BasicMotion.Goal.BMOVE,
                        [0.0, 0.0, step, 0.0], 'z', timeout=0.01, quiet=True)
                    self._node._cmd_z += step
                if self._aruco_ids:
                    self._logger.info(
                        f'ArrowSurfacer: ArUco found after '
                        f'{"dive" if dz_total > 0 else "rise"}: '
                        f'{sorted(self._aruco_ids)}')
                    return

        self._logger.warn('ArrowSurfacer: ArUco frontal search exhausted')

    # ── 主执行 ────────────────────────────────────────────────────────

    def execute(self) -> bool:
        """完整箭头对准 + ArUco 读数 + 出水 + 扇区投信标任务。"""

        # 1. 转向 view_yaw
        self._logger.info(f'ArrowSurfacer: rotating to yaw={self._view_yaw:.1f}°')
        success, msg = self._node._send_action_goal(
            BasicMotion.Goal.SET,
            [self._node._cmd_x, self._node._cmd_y,
             self._node._cmd_z, self._view_yaw],
            'rz', timeout=15.0)
        if not success:
            self._logger.error(f'ArrowSurfacer: setrz failed: {msg}')
            return False
        self._node._cmd_yaw = self._view_yaw
        self._logger.info(
            f'ArrowSurfacer: rotation complete, yaw={self._view_yaw:.1f}°')

        # 2. 看见箭头才搜索并对准；看不见则跳过搜索，直接上浮
        if self._best_detection([self._arrow_cid]) is not None:
            self._logger.info(
                f'ArrowSurfacer: align to arrow (class={self._arrow_cid})')
            if not self._node._align_to_class(self._arrow_cid, 'arrow'):
                self._logger.warn('ArrowSurfacer: arrow align failed')
                return False
        else:
            self._logger.warn(
                'ArrowSurfacer: arrow not visible, skipping search, '
                'surfacing directly')

        # 3. 短暂出水：读取水面 ArUco
        self._logger.info(
            f'ArrowSurfacer: surfacing (setz={self._surface_depth})... '
            f'ArUco IDs collected: {sorted(self._aruco_ids)}')
        self._node._send_action_goal(
            BasicMotion.Goal.WMOVE,
            [self._node._cmd_x, self._node._cmd_y, self._surface_depth,
             self._node._cmd_yaw],
            'z', timeout=10.0, quiet=True)

        # 4. 恢复深度
        self._logger.info(
            f'ArrowSurfacer: recovering depth to {self._recover_depth}')
        success, msg = self._node._send_action_goal(
            BasicMotion.Goal.WMOVE,
            [self._node._cmd_x, self._node._cmd_y, self._recover_depth,
             self._node._cmd_yaw],
            'z', timeout=15.0)
        if success:
            self._node._cmd_z = self._recover_depth

        # 5. 若未指定 target_sector 且无 ArUco ID，前视扫描找 tag
        if not self._target_sector:
            self._search_aruco_frontal()

        # 6. 扇区选择：target_sector 优先，否则 ArUco → 映射，默认绿色
        if self._target_sector:
            color_name = self._target_sector
            sector_cid = {'yellow': self._yellow_cid,
                          'green': self._green_cid,
                          'red': self._red_cid}.get(color_name)
            if sector_cid is None:
                self._logger.warn(
                    f'ArrowSurfacer: unknown target_sector {self._target_sector!r}, '
                    f'defaulting to green')
                color_name, sector_cid = 'green', self._green_cid
        else:
            sector = self._aruco_to_sector()
            if sector is None:
                self._logger.warn(
                    'ArrowSurfacer: no ArUco ID detected, defaulting to green')
                sector = ('green', self._green_cid)
            color_name, sector_cid = sector
        self._logger.info(
            f'ArrowSurfacer: sector selected = {color_name} '
            f'(class_id={sector_cid})')

        # 7. 亮对应颜色灯
        color_light = {
            'yellow': self._node.LIGHT_YELLOW,
            'red':    self._node.LIGHT_RED,
            'green':  self._node.LIGHT_GREEN,
        }.get(color_name, 0)
        if color_light:
            self._node.set_light(
                color_light, f'SECTOR {color_name.upper()}')
            self._logger.info(
                f'🏮 ArrowSurfacer: {color_name.upper()} LIGHT ON — '
                f'sector selected!')

        # 8. WTRAVEL to sector position
        
        self._logger.info(
            f'ArrowSurfacer: traveling to sector '
            f'({self._sector_x:.2f}, {self._sector_y:.2f}, '
            f'z={self._sector_travel_z:.2f})')
        success, msg = self._node._send_action_goal(
            BasicMotion.Goal.WTRAVEL,
            [self._sector_x, self._sector_y, self._sector_travel_z,
             self._view_yaw],
            timeout=60.0)
        if not success:
            self._logger.error(f'ArrowSurfacer: sector travel failed: {msg}')
            return False
        self._node._cmd_x = self._sector_x
        self._node._cmd_y = self._sector_y
        self._node._cmd_yaw = self._view_yaw

        # 9. 搜索扇区（左右横移，找不到按颜色兜底偏置）
        found = self._search_sector(color_name, sector_cid)

        if found:
            # 9.1 找到 → EMA 对准
            self._logger.info(
                f'ArrowSurfacer: aligning to {color_name} sector '
                f'(class={sector_cid})')
            self._node._align_to_class(sector_cid, f'{color_name} sector')

            # 9.5 对准后 BMOVE（机体系 x/y）：把信号弹撒放器挪到扇区中心正上方
            if self._drop_offset_x or self._drop_offset_y:
                self._logger.info(
                    f'ArrowSurfacer: BMOVE launcher over sector center '
                    f'(dx={self._drop_offset_x:.2f}, dy={self._drop_offset_y:.2f})')
                success, msg = self._node._send_action_goal(
                    BasicMotion.Goal.BMOVE,
                    [self._drop_offset_x, self._drop_offset_y, 0.0, 0.0],
                    'xy', timeout=10.0, quiet=True)
                if success:
                    self._node._cmd_x += self._drop_offset_x
                    self._node._cmd_y += self._drop_offset_y
                else:
                    self._logger.warn(
                        f'ArrowSurfacer: launcher BMOVE failed: {msg}')
        # 找不到 → 已在 _search_sector 内偏置，跳过对准和 drop_offset

        time.sleep(self._drop_settle)

        # 10. 投信标前下潜，让撒放器更靠近扇区中心；投后回升
        self._logger.info(
            f'ArrowSurfacer: diving {self._dive_offset:.2f}m before drop')
        self._node._send_action_goal(
            BasicMotion.Goal.BMOVE,
            [0.0, 0.0, self._dive_offset, 0.0], 'z',
            timeout=15.0, quiet=True)
        self._node._cmd_z += self._dive_offset


        time.sleep(self._drop_settle)

        self._node.set_servo(
            self._node.ANGLE_DROP_BEACON,
            f'drop beacon to {color_name} sector')
        self._logger.info(
            f'🔫 ArrowSurfacer: BEACON DROPPED to {color_name.upper()} sector!')
        self._node.light_off()


        time.sleep(self._servo_reset_delay)

        self._node._send_action_goal(
            BasicMotion.Goal.BMOVE,
            [0.0, 0.0, -self._dive_offset, 0.0], 'z',
            timeout=15.0, quiet=True)
        self._node._cmd_z -= self._dive_offset

        # 11. [保留用户修改] 延时后复位舵机
        self._node.set_servo(self._servo_reset_angle, 'reset servo')

        self._logger.info(
            f'ArrowSurfacer: complete. '
            f'ArUco IDs: {sorted(self._aruco_ids)}')
        return True

    # ── 资源清理 ──────────────────────────────────────────────────────

    def destroy(self):
        """销毁所有感知订阅，释放资源。"""
        for sub in self._subs:
            self._node.destroy_subscription(sub)
        self._subs.clear()
        self._logger.info('ArrowSurfacer destroyed')
