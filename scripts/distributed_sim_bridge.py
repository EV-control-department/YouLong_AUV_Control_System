#!/usr/bin/env python3
"""Distributed Simulation Bridge: Stonefish/uv_sim (Laptop Jazzy) <-> AUV Stack (AGX Foxy).

Bridges the exact hardware-equivalent boundary (MCU state/commands + SetOrigin
service + stereo stitched cameras) over two dedicated TCP connections:

  1. Control/Telemetry channel (--ctrl-port, default 19001, TCP_NODELAY):
     Tiny JSON frames for /zit6/state/*, /zit6/cmd/*, /zit6/cmd/setorigin,
     /sim/flare_contacts, and NTP-style clock offset synchronization.
  2. Camera channel (--cam-port, default 19002, TCP_NODELAY):
     Latest-only JPEG-compressed /auv/{front,down}_cam/stitched frames with
     exact timestamp transfer (shifted into AGX wall-clock via measured offset)
     so large images never head-of-line block control loops or saturate Wi-Fi.

Works identically on Python 3.12 / ROS 2 Jazzy (--role sim) and
Python 3.8 / ROS 2 Foxy (--role agx), eliminating cross-distro DDS issues.

Usage:
  # Laptop (Stonefish + uv_sim, ROS 2 Jazzy):
  python3 scripts/distributed_sim_bridge.py --role sim --bind 0.0.0.0

  # AGX (workspace_auv, ROS 2 Foxy):
  python3 scripts/distributed_sim_bridge.py --role agx --host 192.168.10.69
"""

from __future__ import annotations

import argparse
import array
import json
import socket
import struct
import threading
import time
from typing import Any, Optional

import cv2
import numpy as np
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray, String, UInt32, UInt8
from zit6_interfaces.msg import (
    ZitOdom,
    ZitPushrod,
    ZitServo,
    ZitServoState,
    ZitSetpoint,
    ZitStatus,
)
from zit6_interfaces.srv import SetOrigin

_CTRL_HDR = struct.Struct('!I')
_CAM_HDR = struct.Struct('!BqHHI')  # cam_id(1), stamp_ns(8), width(2), height(2), jpg_len(4)
_CAM_ID_FRONT = 0
_CAM_ID_DOWN = 1


def _recv_exact(sock: socket.socket, n: int) -> Optional[bytes]:
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            return None
        buf.extend(chunk)
    return bytes(buf)


def _send_all_locked(sock: socket.socket, lock: threading.Lock, data: bytes) -> bool:
    with lock:
        try:
            sock.sendall(data)
            return True
        except OSError:
            return False


def _configure_sock(sock: socket.socket) -> None:
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
    # Never allow sendall() to block forever if the peer hangs or drops off Wi-Fi.
    snd_timeout = struct.pack('ll', 1, 0)  # 1.0 s
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDTIMEO, snd_timeout)


def _imgmsg_to_bgr(msg: Image) -> Optional[np.ndarray]:
    if msg.height <= 0 or msg.width <= 0:
        return None
    enc = (msg.encoding or 'bgr8').lower()
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    if enc in ('bgr8', 'rgb8'):
        expected = msg.height * msg.step
        if raw.size < expected:
            return None
        arr = raw[:expected].reshape((msg.height, msg.step))[:, : msg.width * 3]
        img = arr.reshape((msg.height, msg.width, 3))
        if enc == 'rgb8':
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        return img
    if enc in ('bgra8', 'rgba8'):
        expected = msg.height * msg.step
        if raw.size < expected:
            return None
        arr = raw[:expected].reshape((msg.height, msg.step))[:, : msg.width * 4]
        img = arr.reshape((msg.height, msg.width, 4))
        code = cv2.COLOR_BGRA2BGR if enc == 'bgra8' else cv2.COLOR_RGBA2BGR
        return cv2.cvtColor(img, code)
    return None


def _bgr_to_imgmsg(img: np.ndarray, stamp_ns: int, frame_id: str) -> Image:
    msg = Image()
    if stamp_ns < 0:
        stamp_ns = 0
    msg.header.stamp.sec = int(stamp_ns // 1_000_000_000)
    msg.header.stamp.nanosec = int(stamp_ns % 1_000_000_000)
    msg.header.frame_id = frame_id
    msg.height = int(img.shape[0])
    msg.width = int(img.shape[1])
    msg.encoding = 'bgr8'
    msg.is_bigendian = 0
    msg.step = int(img.shape[1] * 3)
    # In ROS 2 Foxy Python 3.8, `msg.data = bytes` copies byte-by-byte in Python (~4.4s for 4K!).
    # Assigning array.array('B') directly to _data is ~280x faster (~15ms) and works in both Foxy & Jazzy.
    buf = array.array('B')
    buf.frombytes(img.tobytes())
    msg._data = buf
    return msg


# =============================================================================
# SIM SIDE (Laptop / ROS 2 Jazzy): TCP Server + uv_sim topic/service adapter
# =============================================================================


class SimBridgeNode(Node):
    def __init__(
        self,
        bind_host: str,
        ctrl_port: int,
        cam_port: int,
        jpeg_quality: int,
        max_cam_fps: float = 6.0,
        cam_only: bool = False,
    ):
        super().__init__('distributed_sim_bridge_host')
        self._bind_host = bind_host
        self._ctrl_port = ctrl_port
        self._cam_port = cam_port
        self._jpeg_quality = max(30, min(98, int(jpeg_quality)))
        self._min_cam_interval_s = (1.0 / max_cam_fps) if max_cam_fps > 0.0 else 0.0
        self._cam_only = bool(cam_only)
        self._cb_group = ReentrantCallbackGroup()
        self._running = True

        # Active client sockets
        self._ctrl_sock: Optional[socket.socket] = None
        self._ctrl_send_lock = threading.Lock()
        self._cam_sock: Optional[socket.socket] = None
        self._cam_send_lock = threading.Lock()

        # Latest-only 1-slot camera buffers (one per camera so front & down encode in parallel)
        self._cam_conds: dict[int, threading.Condition] = {
            _CAM_ID_FRONT: threading.Condition(threading.Lock()),
            _CAM_ID_DOWN: threading.Condition(threading.Lock()),
        }
        self._latest_cams: dict[int, Optional[tuple[int, np.ndarray]]] = {
            _CAM_ID_FRONT: None,
            _CAM_ID_DOWN: None,
        }

        # Stats
        self._stats_lock = threading.Lock()
        self._stats = {
            'odom_tx': 0,
            'setpoint_rx': 0,
            'front_tx': 0,
            'down_tx': 0,
            'cam_bytes': 0,
        }

        # Latest-only control queue (also serves clock_ping/pong in --cam-only mode)
        self._ctrl_q_cond = threading.Condition(threading.Lock())
        self._ctrl_q: list[bytes] = []
        self._ctrl_q_max = 64

        # Control/Telemetry publishers, service client & subscriptions (skipped in --cam-only mode
        # when both machines run the same ROS 2 distro and share native DDS directly).
        if not self._cam_only:
            self._pub_setpoint = self.create_publisher(ZitSetpoint, '/zit6/cmd/setpoint', 10)
            self._pub_servo = self.create_publisher(ZitServo, '/zit6/cmd/servo', 10)
            self._pub_light = self.create_publisher(UInt8, '/zit6/cmd/light', 10)
            self._pub_agxhbt = self.create_publisher(UInt32, '/zit6/cmd/agxhbt', 10)
            self._pub_pushrod = self.create_publisher(ZitPushrod, '/zit6/cmd/pushrod', 10)

            self._cli_setorigin = self.create_client(
                SetOrigin, '/zit6/cmd/setorigin', callback_group=self._cb_group
            )

            self.create_subscription(
                ZitOdom, '/zit6/state/odom', self._on_odom, 20, callback_group=self._cb_group
            )
            self.create_subscription(
                ZitStatus, '/zit6/state/status', self._on_status, 10, callback_group=self._cb_group
            )
            self.create_subscription(
                ZitServoState, '/zit6/state/servo', self._on_servo_state, 10, callback_group=self._cb_group
            )
            self.create_subscription(
                Float32MultiArray, '/zit6/state/thr', self._on_thr, 10, callback_group=self._cb_group
            )
            self.create_subscription(
                UInt32, '/zit6/state/zithbt', self._on_zithbt, 10, callback_group=self._cb_group
            )
            self.create_subscription(
                String, '/sim/flare_contacts', self._on_flare_contacts, 10, callback_group=self._cb_group
            )
        self.create_subscription(
            Image,
            '/auv/front_cam/stitched',
            lambda m: self._on_cam(_CAM_ID_FRONT, m),
            5,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            Image,
            '/auv/down_cam/stitched',
            lambda m: self._on_cam(_CAM_ID_DOWN, m),
            5,
            callback_group=self._cb_group,
        )

        # Background TCP servers & per-camera parallel encoder threads
        threading.Thread(target=self._ctrl_accept_loop, daemon=True).start()
        threading.Thread(target=self._ctrl_send_loop, daemon=True).start()
        threading.Thread(target=self._cam_accept_loop, daemon=True).start()
        threading.Thread(target=self._cam_send_loop, args=(_CAM_ID_FRONT,), daemon=True).start()
        threading.Thread(target=self._cam_send_loop, args=(_CAM_ID_DOWN,), daemon=True).start()
        self.create_timer(5.0, self._log_stats, callback_group=self._cb_group)

        self.get_logger().info(
            f'SimBridgeNode listening on {bind_host}: ctrl={ctrl_port}, cam={cam_port}, '
            f'jpeg_q={self._jpeg_quality}, cam_only={self._cam_only}, '
            f'max_cam_fps={1.0/self._min_cam_interval_s if self._min_cam_interval_s > 0 else 0.0:.1f}'
        )

    def _send_ctrl(self, obj: dict[str, Any]) -> None:
        if self._ctrl_sock is None:
            return
        raw = json.dumps(obj, separators=(',', ':')).encode('utf-8')
        pkt = _CTRL_HDR.pack(len(raw)) + raw
        with self._ctrl_q_cond:
            if len(self._ctrl_q) >= self._ctrl_q_max:
                self._ctrl_q.pop(0)
            self._ctrl_q.append(pkt)
            self._ctrl_q_cond.notify()

    def _ctrl_send_loop(self) -> None:
        while self._running:
            with self._ctrl_q_cond:
                while self._running and not self._ctrl_q:
                    self._ctrl_q_cond.wait(timeout=0.5)
                batch = self._ctrl_q
                self._ctrl_q = []
            sock = self._ctrl_sock
            if sock is None:
                continue
            for pkt in batch:
                if not _send_all_locked(sock, self._ctrl_send_lock, pkt):
                    self._close_ctrl(sock)
                    break

    def _close_ctrl(self, sock: socket.socket) -> None:
        if self._ctrl_sock is sock:
            self._ctrl_sock = None
        try:
            sock.close()
        except OSError:
            pass

    def _close_cam(self, sock: socket.socket) -> None:
        if self._cam_sock is sock:
            self._cam_sock = None
        try:
            sock.close()
        except OSError:
            pass

    # ── Sim -> AGX callbacks ───────────────────────────────────────────────

    def _on_odom(self, msg: ZitOdom) -> None:
        self._send_ctrl({
            't': 'odom',
            'p': [float(v) for v in msg.pose_odom],
            'v': [float(v) for v in msg.twist_body],
            'ms': int(msg.nav_timestamp_ms),
            'nv': bool(msg.nav_valid),
            'oi': bool(msg.origin_initialized),
            'og': int(msg.origin_generation),
        })
        with self._stats_lock:
            self._stats['odom_tx'] += 1

    def _on_status(self, msg: ZitStatus) -> None:
        self._send_ctrl({
            't': 'status',
            'armed': bool(msg.is_armed),
            'am': int(msg.arm_mode),
            'cl': int(msg.control_level),
            'ins': int(msg.ins_state),
            'nr': bool(msg.navigation_ready),
            'f': [float(v) for v in msg.forces],
            'ct': float(msg.cycle_time_ms),
            'co': int(msg.control_overrun_count),
            'tf': int(msg.thrust_tx_fail_count),
            'bv': float(msg.battery_voltage),
            'ef': int(msg.error_flags),
        })

    def _on_servo_state(self, msg: ZitServoState) -> None:
        self._send_ctrl({
            't': 'servo_state',
            's1': float(msg.servo1_angle),
            's2': float(msg.servo2_angle),
        })

    def _on_thr(self, msg: Float32MultiArray) -> None:
        self._send_ctrl({'t': 'thr', 'd': [float(v) for v in msg.data]})

    def _on_zithbt(self, msg: UInt32) -> None:
        self._send_ctrl({'t': 'zithbt', 'd': int(msg.data)})

    def _on_flare_contacts(self, msg: String) -> None:
        self._send_ctrl({'t': 'flare_contacts', 'd': str(msg.data)})

    def _on_cam(self, cam_id: int, msg: Image) -> None:
        if self._cam_sock is None:
            return
        bgr = _imgmsg_to_bgr(msg)
        if bgr is None:
            return
        stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        cond = self._cam_conds[cam_id]
        with cond:
            self._latest_cams[cam_id] = (stamp_ns, bgr)
            cond.notify()

    # ── TCP server loops ───────────────────────────────────────────────────

    def _ctrl_accept_loop(self) -> None:
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((self._bind_host, self._ctrl_port))
        srv.listen(2)
        while self._running:
            try:
                conn, addr = srv.accept()
            except OSError:
                break
            _configure_sock(conn)
            old = self._ctrl_sock
            self._ctrl_sock = conn
            if old is not None:
                try:
                    old.close()
                except OSError:
                    pass
            self.get_logger().info(f'Control client connected from {addr[0]}:{addr[1]}')
            threading.Thread(target=self._ctrl_rx_loop, args=(conn,), daemon=True).start()

    def _ctrl_rx_loop(self, conn: socket.socket) -> None:
        try:
            while self._running:
                hdr = _recv_exact(conn, _CTRL_HDR.size)
                if hdr is None:
                    break
                (length,) = _CTRL_HDR.unpack(hdr)
                if length <= 0 or length > 4 * 1024 * 1024:
                    break
                body = _recv_exact(conn, length)
                if body is None:
                    break
                obj = json.loads(body.decode('utf-8'))
                self._handle_agx_msg(obj)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'Control rx ended: {exc}')
        finally:
            self._close_ctrl(conn)
            self.get_logger().warn('Control client disconnected')

    def _handle_agx_msg(self, obj: dict[str, Any]) -> None:
        kind = obj.get('t')
        if kind == 'setpoint':
            m = ZitSetpoint()
            m.control_key = int(obj['ck'])
            m.type_mask = int(obj['tm'])
            m.x = float(obj['x'])
            m.y = float(obj['y'])
            m.z = float(obj['z'])
            m.roll = float(obj['r'])
            m.pitch = float(obj['p'])
            m.yaw = float(obj['yaw'])
            m.seq = int(obj['seq'])
            self._pub_setpoint.publish(m)
            with self._stats_lock:
                self._stats['setpoint_rx'] += 1
        elif kind == 'agxhbt':
            m = UInt32()
            m.data = int(obj['d'])
            self._pub_agxhbt.publish(m)
        elif kind == 'light':
            m = UInt8()
            m.data = int(obj['d'])
            self._pub_light.publish(m)
        elif kind == 'servo_cmd':
            m = ZitServo()
            m.servo_id = int(obj['id'])
            m.angle = float(obj['a'])
            self._pub_servo.publish(m)
        elif kind == 'pushrod':
            m = ZitPushrod()
            m.speed = float(obj['sp'])
            m.duration_ms = int(obj['dur'])
            self._pub_pushrod.publish(m)
        elif kind == 'clock_ping':
            self._send_ctrl({
                't': 'clock_pong',
                't0': float(obj['t0']),
                't_sim': time.time(),
            })
        elif kind == 'setorigin_req':
            req_id = int(obj['id'])
            threading.Thread(
                target=self._call_setorigin_async, args=(req_id,), daemon=True
            ).start()

    def _call_setorigin_async(self, req_id: int) -> None:
        if not self._cli_setorigin.wait_for_service(timeout_sec=3.0):
            self._send_ctrl({
                't': 'setorigin_resp',
                'id': req_id,
                'ok': False,
                'msg': 'sim /zit6/cmd/setorigin unavailable',
                'origin': [0.0] * 6,
                'ms': 0,
                'og': 0,
            })
            return
        fut = self._cli_setorigin.call_async(SetOrigin.Request())
        t0 = time.monotonic()
        while not fut.done() and (time.monotonic() - t0) < 5.0 and self._running:
            time.sleep(0.01)
        if not fut.done() or fut.result() is None:
            self._send_ctrl({
                't': 'setorigin_resp',
                'id': req_id,
                'ok': False,
                'msg': 'sim setorigin timeout',
                'origin': [0.0] * 6,
                'ms': 0,
                'og': 0,
            })
            return
        resp = fut.result()
        self._send_ctrl({
            't': 'setorigin_resp',
            'id': req_id,
            'ok': bool(resp.success),
            'msg': str(resp.message),
            'origin': [float(v) for v in resp.origin_nav],
            'ms': int(resp.nav_timestamp_ms),
            'og': int(resp.origin_generation),
        })
        self.get_logger().info(
            f'Forwarded /zit6/cmd/setorigin -> ok={resp.success}, og={resp.origin_generation}, '
            f'origin={[round(float(v), 2) for v in resp.origin_nav]}'
        )

    def _cam_accept_loop(self) -> None:
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((self._bind_host, self._cam_port))
        srv.listen(2)
        while self._running:
            try:
                conn, addr = srv.accept()
            except OSError:
                break
            _configure_sock(conn)
            old = self._cam_sock
            self._cam_sock = conn
            if old is not None:
                try:
                    old.close()
                except OSError:
                    pass
            self.get_logger().info(f'Camera client connected from {addr[0]}:{addr[1]}')

    def _cam_send_loop(self, cam_id: int) -> None:
        encode_params = [int(cv2.IMWRITE_JPEG_QUALITY), self._jpeg_quality]
        cond = self._cam_conds[cam_id]
        last_sent = 0.0
        while self._running:
            with cond:
                while self._running and self._latest_cams[cam_id] is None:
                    cond.wait(timeout=0.5)
                item = self._latest_cams[cam_id]
                self._latest_cams[cam_id] = None
            if item is None:
                continue
            if self._min_cam_interval_s > 0.0:
                wait_s = self._min_cam_interval_s - (time.monotonic() - last_sent)
                if wait_s > 0.0:
                    time.sleep(wait_s)
            sock = self._cam_sock
            if sock is None:
                continue
            stamp_ns, bgr = item
            ok, jpg = cv2.imencode('.jpg', bgr, encode_params)
            if not ok:
                continue
            jpg_bytes = jpg.tobytes()
            h, w = bgr.shape[:2]
            pkt = _CAM_HDR.pack(cam_id, stamp_ns, w, h, len(jpg_bytes)) + jpg_bytes
            if not _send_all_locked(sock, self._cam_send_lock, pkt):
                self._close_cam(sock)
                continue
            last_sent = time.monotonic()
            with self._stats_lock:
                if cam_id == _CAM_ID_FRONT:
                    self._stats['front_tx'] += 1
                else:
                    self._stats['down_tx'] += 1
                self._stats['cam_bytes'] += len(pkt)

    def _log_stats(self) -> None:
        with self._stats_lock:
            s = dict(self._stats)
            for k in self._stats:
                self._stats[k] = 0
        self.get_logger().info(
            f'[SimBridge 5s] ctrl={"UP" if self._ctrl_sock else "WAIT"} '
            f'cam={"UP" if self._cam_sock else "WAIT"} | '
            f'odom_tx={s["odom_tx"]/5.0:.1f}Hz setpoint_rx={s["setpoint_rx"]/5.0:.1f}Hz | '
            f'front_tx={s["front_tx"]/5.0:.1f}FPS down_tx={s["down_tx"]/5.0:.1f}FPS '
            f'({s["cam_bytes"] / 5.0 / 1e6:.2f} MB/s)'
        )


# =============================================================================
# AGX SIDE (Jetson AGX / ROS 2 Foxy): TCP Client + workspace_auv adapter
# =============================================================================


class AgxBridgeNode(Node):
    def __init__(self, sim_host: str, ctrl_port: int, cam_port: int, cam_only: bool = False):
        super().__init__('distributed_sim_bridge_agx')
        self._sim_host = sim_host
        self._ctrl_port = ctrl_port
        self._cam_port = cam_port
        self._cam_only = bool(cam_only)
        self._cb_group = ReentrantCallbackGroup()
        self._running = True

        self._ctrl_sock: Optional[socket.socket] = None
        self._ctrl_send_lock = threading.Lock()

        # Clock sync (offset = t_agx - t_sim)
        self._clock_lock = threading.Lock()
        self._clock_offset_s: float = 0.0
        self._clock_synced: bool = False
        self._last_rtt_ms: float = 0.0

        # Pending SetOrigin RPCs
        self._rpc_lock = threading.Lock()
        self._rpc_seq = 0
        self._rpc_events: dict[int, threading.Event] = {}
        self._rpc_results: dict[int, dict[str, Any]] = {}

        # Stats
        self._stats_lock = threading.Lock()
        self._stats = {'odom_rx': 0, 'setpoint_tx': 0, 'front_rx': 0, 'down_rx': 0}

        # Latest-only 1-slot JPEG decode buffers (so TCP rx never stalls on decode/publish)
        self._rx_cam_conds: dict[int, threading.Condition] = {
            _CAM_ID_FRONT: threading.Condition(threading.Lock()),
            _CAM_ID_DOWN: threading.Condition(threading.Lock()),
        }
        self._rx_cam_latest: dict[int, Optional[tuple[int, bytes]]] = {
            _CAM_ID_FRONT: None,
            _CAM_ID_DOWN: None,
        }

        # Publishers (Sim -> AGX); control topics skipped in --cam-only (native DDS) mode.
        if not self._cam_only:
            self._pub_odom = self.create_publisher(ZitOdom, '/zit6/state/odom', 20)
            self._pub_status = self.create_publisher(ZitStatus, '/zit6/state/status', 10)
            self._pub_servo_state = self.create_publisher(ZitServoState, '/zit6/state/servo', 10)
            self._pub_thr = self.create_publisher(Float32MultiArray, '/zit6/state/thr', 10)
            self._pub_zithbt = self.create_publisher(UInt32, '/zit6/state/zithbt', 10)
            self._pub_flare = self.create_publisher(String, '/sim/flare_contacts', 10)
            self.create_service(
                SetOrigin, '/zit6/cmd/setorigin', self._on_setorigin_srv, callback_group=self._cb_group
            )
            self.create_subscription(
                ZitSetpoint, '/zit6/cmd/setpoint', self._on_setpoint, 20, callback_group=self._cb_group
            )
            self.create_subscription(
                ZitServo, '/zit6/cmd/servo', self._on_servo_cmd, 10, callback_group=self._cb_group
            )
            self.create_subscription(
                UInt8, '/zit6/cmd/light', self._on_light, 10, callback_group=self._cb_group
            )
            self.create_subscription(
                UInt32, '/zit6/cmd/agxhbt', self._on_agxhbt, 10, callback_group=self._cb_group
            )
            self.create_subscription(
                ZitPushrod, '/zit6/cmd/pushrod', self._on_pushrod, 10, callback_group=self._cb_group
            )
        # RELIABLE QoS depth=10 serves both vision.py (RELIABLE) and task_runner.py (BEST_EFFORT)
        self._pub_front = self.create_publisher(Image, '/auv/front_cam/stitched', 10)
        self._pub_down = self.create_publisher(Image, '/auv/down_cam/stitched', 10)

        threading.Thread(target=self._ctrl_client_loop, daemon=True).start()
        threading.Thread(target=self._cam_client_loop, daemon=True).start()
        threading.Thread(target=self._cam_decode_loop, args=(_CAM_ID_FRONT,), daemon=True).start()
        threading.Thread(target=self._cam_decode_loop, args=(_CAM_ID_DOWN,), daemon=True).start()
        self.create_timer(3.0, self._send_clock_ping, callback_group=self._cb_group)
        self.create_timer(5.0, self._log_stats, callback_group=self._cb_group)

        self.get_logger().info(
            f'AgxBridgeNode connecting to {sim_host}: ctrl={ctrl_port}, cam={cam_port}, '
            f'cam_only={self._cam_only}'
        )

    def _send_ctrl(self, obj: dict[str, Any]) -> bool:
        sock = self._ctrl_sock
        if sock is None:
            return False
        raw = json.dumps(obj, separators=(',', ':')).encode('utf-8')
        pkt = _CTRL_HDR.pack(len(raw)) + raw
        if not _send_all_locked(sock, self._ctrl_send_lock, pkt):
            if self._ctrl_sock is sock:
                self._ctrl_sock = None
            try:
                sock.close()
            except OSError:
                pass
            return False
        return True

    def _send_clock_ping(self) -> None:
        if self._ctrl_sock is not None:
            self._send_ctrl({'t': 'clock_ping', 't0': time.time()})

    # ── AGX -> Sim callbacks ───────────────────────────────────────────────

    def _on_setpoint(self, msg: ZitSetpoint) -> None:
        if self._send_ctrl({
            't': 'setpoint',
            'ck': int(msg.control_key),
            'tm': int(msg.type_mask),
            'x': float(msg.x),
            'y': float(msg.y),
            'z': float(msg.z),
            'r': float(msg.roll),
            'p': float(msg.pitch),
            'yaw': float(msg.yaw),
            'seq': int(msg.seq),
        }):
            with self._stats_lock:
                self._stats['setpoint_tx'] += 1

    def _on_servo_cmd(self, msg: ZitServo) -> None:
        self._send_ctrl({'t': 'servo_cmd', 'id': int(msg.servo_id), 'a': float(msg.angle)})

    def _on_light(self, msg: UInt8) -> None:
        self._send_ctrl({'t': 'light', 'd': int(msg.data)})

    def _on_agxhbt(self, msg: UInt32) -> None:
        self._send_ctrl({'t': 'agxhbt', 'd': int(msg.data)})

    def _on_pushrod(self, msg: ZitPushrod) -> None:
        self._send_ctrl({'t': 'pushrod', 'sp': float(msg.speed), 'dur': int(msg.duration_ms)})

    def _on_setorigin_srv(self, _req: SetOrigin.Request, resp: SetOrigin.Response):
        with self._rpc_lock:
            self._rpc_seq += 1
            req_id = self._rpc_seq
            ev = threading.Event()
            self._rpc_events[req_id] = ev
        if not self._send_ctrl({'t': 'setorigin_req', 'id': req_id}):
            with self._rpc_lock:
                self._rpc_events.pop(req_id, None)
            resp.success = False
            resp.message = 'bridge not connected to sim'
            return resp
        ok = ev.wait(timeout=6.0)
        with self._rpc_lock:
            self._rpc_events.pop(req_id, None)
            data = self._rpc_results.pop(req_id, None)
        if not ok or data is None:
            resp.success = False
            resp.message = 'bridge setorigin timeout'
            return resp
        resp.success = bool(data['ok'])
        resp.message = str(data['msg'])[:64]
        resp.origin_nav = [float(v) for v in data['origin'][:6]]
        resp.nav_timestamp_ms = int(data['ms'])
        resp.origin_generation = int(data['og'])
        return resp

    # ── TCP client loops ───────────────────────────────────────────────────

    def _ctrl_client_loop(self) -> None:
        while self._running:
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            try:
                sock.settimeout(3.0)
                sock.connect((self._sim_host, self._ctrl_port))
                sock.settimeout(None)
                _configure_sock(sock)
                self._ctrl_sock = sock
                self.get_logger().info(f'Control connected to {self._sim_host}:{self._ctrl_port}')
                self._send_clock_ping()
                while self._running:
                    hdr = _recv_exact(sock, _CTRL_HDR.size)
                    if hdr is None:
                        break
                    (length,) = _CTRL_HDR.unpack(hdr)
                    if length <= 0 or length > 4 * 1024 * 1024:
                        break
                    body = _recv_exact(sock, length)
                    if body is None:
                        break
                    obj = json.loads(body.decode('utf-8'))
                    self._handle_sim_msg(obj)
            except OSError as exc:
                self.get_logger().warn(f'Control reconnect in 1s ({exc})')
            finally:
                if self._ctrl_sock is sock:
                    self._ctrl_sock = None
                try:
                    sock.close()
                except OSError:
                    pass
                time.sleep(1.0)

    def _handle_sim_msg(self, obj: dict[str, Any]) -> None:
        kind = obj.get('t')
        if kind == 'odom':
            m = ZitOdom()
            m.pose_odom = [float(v) for v in obj['p']]
            m.twist_body = [float(v) for v in obj['v']]
            m.nav_timestamp_ms = int(obj['ms'])
            m.nav_valid = bool(obj['nv'])
            m.origin_initialized = bool(obj['oi'])
            m.origin_generation = int(obj['og'])
            self._pub_odom.publish(m)
            with self._stats_lock:
                self._stats['odom_rx'] += 1
        elif kind == 'status':
            m = ZitStatus()
            m.is_armed = bool(obj['armed'])
            m.arm_mode = int(obj['am'])
            m.control_level = int(obj['cl'])
            m.ins_state = int(obj['ins'])
            m.navigation_ready = bool(obj['nr'])
            m.forces = [float(v) for v in obj['f']]
            m.cycle_time_ms = float(obj['ct'])
            m.control_overrun_count = int(obj['co'])
            m.thrust_tx_fail_count = int(obj['tf'])
            m.battery_voltage = float(obj['bv'])
            m.error_flags = int(obj['ef'])
            self._pub_status.publish(m)
        elif kind == 'servo_state':
            m = ZitServoState()
            m.servo1_angle = float(obj['s1'])
            m.servo2_angle = float(obj['s2'])
            self._pub_servo_state.publish(m)
        elif kind == 'thr':
            m = Float32MultiArray()
            m.data = [float(v) for v in obj['d']]
            self._pub_thr.publish(m)
        elif kind == 'zithbt':
            m = UInt32()
            m.data = int(obj['d'])
            self._pub_zithbt.publish(m)
        elif kind == 'flare_contacts':
            m = String()
            m.data = str(obj['d'])
            self._pub_flare.publish(m)
        elif kind == 'clock_pong':
            t1 = time.time()
            t0 = float(obj['t0'])
            t_sim = float(obj['t_sim'])
            rtt = t1 - t0
            est = 0.5 * (t0 + t1) - t_sim
            with self._clock_lock:
                if not self._clock_synced:
                    self._clock_offset_s = est
                    self._clock_synced = True
                else:
                    self._clock_offset_s = 0.8 * self._clock_offset_s + 0.2 * est
                self._last_rtt_ms = rtt * 1000.0
        elif kind == 'setorigin_resp':
            req_id = int(obj['id'])
            with self._rpc_lock:
                self._rpc_results[req_id] = obj
                ev = self._rpc_events.get(req_id)
                if ev is not None:
                    ev.set()

    def _cam_client_loop(self) -> None:
        while self._running:
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            try:
                sock.settimeout(3.0)
                sock.connect((self._sim_host, self._cam_port))
                sock.settimeout(None)
                _configure_sock(sock)
                self.get_logger().info(f'Camera connected to {self._sim_host}:{self._cam_port}')
                while self._running:
                    hdr = _recv_exact(sock, _CAM_HDR.size)
                    if hdr is None:
                        break
                    cam_id, stamp_ns, _w, _h, jpg_len = _CAM_HDR.unpack(hdr)
                    if jpg_len <= 0 or jpg_len > 16 * 1024 * 1024:
                        break
                    jpg_bytes = _recv_exact(sock, jpg_len)
                    if jpg_bytes is None:
                        break
                    cond = self._rx_cam_conds.get(cam_id)
                    if cond is not None:
                        with cond:
                            self._rx_cam_latest[cam_id] = (stamp_ns, jpg_bytes)
                            cond.notify()
            except OSError as exc:
                self.get_logger().warn(f'Camera reconnect in 1s ({exc})')
            finally:
                try:
                    sock.close()
                except OSError:
                    pass
                time.sleep(1.0)

    def _cam_decode_loop(self, cam_id: int) -> None:
        cond = self._rx_cam_conds[cam_id]
        pub = self._pub_front if cam_id == _CAM_ID_FRONT else self._pub_down
        frame_id = 'front_cam' if cam_id == _CAM_ID_FRONT else 'down_cam'
        stat_key = 'front_rx' if cam_id == _CAM_ID_FRONT else 'down_rx'
        while self._running:
            with cond:
                while self._running and self._rx_cam_latest[cam_id] is None:
                    cond.wait(timeout=0.5)
                item = self._rx_cam_latest[cam_id]
                self._rx_cam_latest[cam_id] = None
            if item is None:
                continue
            stamp_ns, jpg_bytes = item
            arr = np.frombuffer(jpg_bytes, dtype=np.uint8)
            bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
            if bgr is None:
                continue
            with self._clock_lock:
                offset_ns = int(self._clock_offset_s * 1_000_000_000)
            agx_stamp_ns = stamp_ns + offset_ns if stamp_ns > 0 else int(time.time() * 1e9)
            pub.publish(_bgr_to_imgmsg(bgr, agx_stamp_ns, frame_id))
            with self._stats_lock:
                self._stats[stat_key] += 1

    def _log_stats(self) -> None:
        with self._stats_lock:
            s = dict(self._stats)
            for k in self._stats:
                self._stats[k] = 0
        with self._clock_lock:
            off_ms = self._clock_offset_s * 1000.0
            rtt_ms = self._last_rtt_ms
        self.get_logger().info(
            f'[AgxBridge 5s] ctrl={"UP" if self._ctrl_sock else "WAIT"} | '
            f'odom_rx={s["odom_rx"]/5.0:.1f}Hz setpoint_tx={s["setpoint_tx"]/5.0:.1f}Hz | '
            f'front_rx={s["front_rx"]/5.0:.1f}FPS down_rx={s["down_rx"]/5.0:.1f}FPS | '
            f'clk_off={off_ms:+.1f}ms rtt={rtt_ms:.1f}ms'
        )


def main() -> None:
    parser = argparse.ArgumentParser(description='Distributed Sim <-> AGX TCP+JPEG ROS 2 Bridge')
    parser.add_argument('--role', choices=('sim', 'agx'), required=True)
    parser.add_argument('--bind', default='0.0.0.0', help='Bind address for --role sim')
    parser.add_argument('--host', default='192.168.10.69', help='Sim host IP for --role agx')
    parser.add_argument('--ctrl-port', type=int, default=19001)
    parser.add_argument('--cam-port', type=int, default=19002)
    parser.add_argument('--jpeg-quality', type=int, default=85)
    parser.add_argument('--max-cam-fps', type=float, default=6.0,
                        help='Per-camera send FPS cap on --role sim (0=unlimited)')
    parser.add_argument('--cam-only', action='store_true',
                        help='Bridge only JPEG cameras + clock sync; leave control/telemetry on native DDS')
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    if args.role == 'sim':
        node = SimBridgeNode(
            args.bind, args.ctrl_port, args.cam_port, args.jpeg_quality, args.max_cam_fps, args.cam_only
        )
    else:
        node = AgxBridgeNode(args.host, args.ctrl_port, args.cam_port, args.cam_only)

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node._running = False
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
