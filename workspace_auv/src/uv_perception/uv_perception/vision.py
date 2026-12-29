"""Vision node: camera capture, YOLO detection and go2rtc video streaming.

Two input modes are supported:
  sim_mode=true (default): subscribe to /auv/*/stitched ROS topics.
  sim_mode=false: capture stitched frames directly from V4L2 with OpenCV.

The real-hardware path deliberately does not create or publish ROS Image
messages. Frames stay in-process for detection and are exposed to go2rtc via
the local MJPEG server. Only detection, line-state and ArUco metadata use ROS.

Parameters:
    model_path (str): Path to YOLO segmentation model .pt file.
    sim_mode (bool): true=ROS images, false=V4L2 capture (default: false).
    front_cam_path (str): V4L2 device path for front camera (real mode only).
    down_cam_path (str): V4L2 device path for down camera (real mode only).
    save_dataset (bool): Save full stitched frames for dataset capture.
    dataset_dir (str): Where to write them (default ~/.ros/auv_dataset, '~' expanded).
"""

from __future__ import annotations

import math
import json
import os
import shutil
import subprocess
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Vector3Stamped
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Header, Int32MultiArray, String
from uv_perception.gate_evidence import image_gate_evidence
from uv_perception.segmentation_geometry import class_name, instance_geometry

from uv_msgs.msg import Detection, DetectionArray, LineState

CvBridge = None


# ── Runtime switches ───────────────────────────────────────────────
# 真实硬件模式下的 V4L2 设备绑定。
FRONT_CAMERA_DEVICE = '/dev/video0'
DOWN_CAMERA_DEVICE = '/dev/video2'
ENABLE_FRONT_CAMERA = True
ENABLE_DOWN_CAMERA = True

# 每个 stitched 相机拆分后的单目图像分辨率（改用实机实测值）。
# stitched 图像为左右目并排：(width * 2, height)。
#   前视 1280x960  -> stitched 2560x960
#   下视 1920x1080 -> stitched 3840x1080
# 注意：这两个常量仅作说明用途，实际尺寸由输入图像的 shape 决定。
FRONT_CAMERA_RESOLUTION = (1280, 960)   # width, height (实机实测 / 仿真场景一致)
DOWN_CAMERA_RESOLUTION = (1920, 1080)   # width, height (实机实测 3840x1080 的一半)

# 真实 V4L2 设备的采集分辨率 —— 这两个值只是**请求值**！
# cv2.VideoCapture 的 CAP_PROP_FRAME_WIDTH/HEIGHT 不保证被驱动满足，
# 设备实际可能给出别的尺寸（例如曾出现常量写 2560x960、实机实际输出 3840x1080）。
# 因此 _capture_camera_loop 会回读实际尺寸并与这里比对，不一致时打 WARN。
# 当前值取自实机录像实测（/home/origin/recordings，2026-09-12）：
#   front = 2560x960（单目 1280x960）、down = 3840x1080（单目 1920x1080）
FRONT_CAPTURE_RESOLUTION = (2560, 960)
DOWN_CAPTURE_RESOLUTION = (3840, 1080)

MAX_RED_DRUMS = 3  # physical scene has exactly three red drums
RED_DRUM_NAMES = frozenset({'red_drump', 'red_drum'})
PIPE_CONFIDENCE = 0.7            # pipe 单独的高置信度阈值 (巡线目标需可靠)
DEFAULT_IMGSZ = 640              # 模型未自带 train_args['imgsz'] 时的回退推理尺寸


def build_apriltag_detector():
    """构建面向水下散射/强逆光优化的 ArUco DICT_4X4_50 检测器（兼容 ID 0..5）。"""
    aruco = getattr(cv2, 'aruco')
    at_dict = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
    at_params = aruco.DetectorParameters()
    at_params.adaptiveThreshWinSizeMin = 3
    at_params.adaptiveThreshWinSizeMax = 53
    at_params.adaptiveThreshWinSizeStep = 6
    at_params.adaptiveThreshConstant = 5
    at_params.minMarkerPerimeterRate = 0.015
    at_params.polygonalApproxAccuracyRate = 0.05
    at_params.errorCorrectionRate = 0.8
    if hasattr(aruco, 'CORNER_REFINE_SUBPIX'):
        at_params.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
    return aruco.ArucoDetector(at_dict, at_params)


def detect_apriltags_multipass(detector, clahe, gray, valid_ids=(0, 1, 2, 3, 4, 5)):
    """三级强光/浑浊鲁棒 AprilTag 解码：原图 -> CLAHE -> 拉伸+轻度锐化。"""
    if detector is None or gray is None:
        return set()
    valid = set(valid_ids)

    def _extract(img):
        _, ids, _ = detector.detectMarkers(img)
        if ids is None:
            return set()
        return {int(m) for m in ids.flatten() if int(m) in valid}

    # Pass 1: clean raw frame (zero overhead when marker is clear)
    found = _extract(gray)
    if found:
        return found

    # Pass 2: local contrast enhancement for underwater glare / turbidity
    if clahe is None:
        clahe = cv2.createCLAHE(clipLimit=3.0, tileGridSize=(8, 8))
    clahe_gray = clahe.apply(gray)
    found = _extract(clahe_gray)
    if found:
        return found

    # Pass 3: global contrast stretch + mild unsharp mask on CLAHE image
    norm_gray = cv2.normalize(gray, None, 0, 255, cv2.NORM_MINMAX)
    found = _extract(norm_gray)
    if found:
        return found
    sharp = cv2.addWeighted(
        clahe_gray, 1.5, cv2.GaussianBlur(clahe_gray, (0, 0), 2.0), -0.5, 0
    )
    return _extract(sharp)


# ── 相机标定（待重新标定，当前留空）─────────────────────────────────
# 换了新摄像头后，旧的内参矩阵与畸变系数全部作废，因此这里留空。
# 留空时 vision 会跳过去畸变（cv2.undistort），检测/定位不受影响。
#
# 说明：
#   * 仿真模式下 Stonefish 渲染的图像本身没有畸变，永远不需要去畸变；
#   * 实机模式需要重新标定后填入，K 为 3x3 行优先内参（9 个值），
#     D 为畸变系数 (k1, k2, p1, p2, k3)。
# 填好后 position.py 的射线几何仍需使用与该分辨率一致的内参。
FRONT_CAMERA_MATRIX = ()             # 留空 = 未标定
FRONT_DIST_COEFFS = ()               # 留空 = 未标定

DOWN_CAMERA_MATRIX = ()              # 留空 = 未标定
DOWN_DIST_COEFFS = ()                # 留空 = 未标定

CONFIDENCE = 0.22                # 上游检测底线阈值（供下游任务按几何/规则围栏精筛，容忍弱/零样本权重）

ENABLE_UNDISTORT = True              # 是否执行相机去畸变
ENABLE_GORTC = True                 # 启动 go2rtc 转发客户端视频
GORTC_HTTP_PORT = int(os.environ.get('YOULONG_GORTC_HTTP_PORT', '1984'))
VISION_MJPEG_PORT = int(os.environ.get('YOULONG_MJPEG_PORT', '8090'))
GORTC_EXECUTABLE = 'go2rtc'
STREAM_ANNOTATED = True              # 通过 go2rtc 额外提供带检测框的视频
STREAM_JPEG_QUALITY = 45             # MJPEG JPEG 编码质量 (30..95)
STREAM_MAX_FPS = 8.0                 # 单路 MJPEG 推流编码上限 FPS (0=不限)
STREAM_MAX_WIDTH = 960               # 推流最大宽度 (0=保持原分辨率；不影响 YOLO 推理分辨率)

# ROS 参数默认值。
SIM_MODE = False                      # False=V4L2，True=ROS stitched 话题
SAVE_DATASET = False                  # 是否保存训练数据帧

# 视觉检查流类别配色 (BGR)：常见目标语义配色，其余类别按 class_id 稳定取色
_CLASS_COLOR_MAP = {
    'pipe': (0, 165, 255),
    'red_drump': (48, 48, 255),
    'red_drum': (48, 48, 255),
    'red_stick': (80, 80, 255),
    'gate_red_stick': (40, 40, 240),
    'red_sector': (60, 60, 235),
    'blue_drump': (255, 140, 40),
    'blue_drum': (255, 140, 40),
    'blue_stick': (255, 190, 60),
    'gate_green_stick': (60, 225, 80),
    'green_sector': (70, 220, 70),
    'yellow_flag': (0, 235, 255),
    'yellow_stick': (40, 220, 255),
    'orange_flare': (0, 140, 255),
}
_FALLBACK_PALETTE = (
    (0, 255, 127),
    (255, 200, 0),
    (255, 100, 220),
    (80, 220, 255),
    (120, 120, 255),
    (255, 160, 100),
    (180, 255, 80),
    (220, 100, 255),
)


def _class_color(class_id: int, name: str) -> tuple:
    """Return a high-contrast BGR color for a detection class."""
    key = str(name).strip().lower()
    if key in _CLASS_COLOR_MAP:
        return _CLASS_COLOR_MAP[key]
    return _FALLBACK_PALETTE[abs(int(class_id)) % len(_FALLBACK_PALETTE)]


def _draw_hud_panel(img, lines: list, origin=(10, 10)):
    """Draw a compact semi-transparent dark HUD panel at top-left."""
    if not lines:
        return img
    h, w = img.shape[:2]
    font = cv2.FONT_HERSHEY_SIMPLEX
    scale = max(0.45, min(0.68, w / 1600.0))
    thickness = 1 if scale < 0.58 else 2
    line_gap = int(round(24 * (scale / 0.55)))
    pad_x = 10
    pad_y = 8

    max_tw = 0
    for text, _color in lines:
        (tw, _th), _ = cv2.getTextSize(text, font, scale, thickness)
        if tw > max_tw:
            max_tw = tw

    x0, y0 = int(origin[0]), int(origin[1])
    box_w = min(w - x0 - 4, max_tw + pad_x * 2)
    box_h = min(h - y0 - 4, pad_y * 2 + line_gap * len(lines))
    if box_w <= 10 or box_h <= 10:
        return img

    roi = img[y0:y0 + box_h, x0:x0 + box_w]
    bg = np.zeros_like(roi)
    bg[:] = (18, 22, 30)
    cv2.addWeighted(bg, 0.72, roi, 0.28, 0, roi)
    cv2.rectangle(img, (x0, y0), (x0 + box_w, y0 + box_h), (120, 180, 230), 1)

    for idx, (text, color) in enumerate(lines):
        ty = y0 + pad_y + int(round((idx + 0.78) * line_gap))
        if ty >= y0 + box_h:
            break
        cv2.putText(
            img, text, (x0 + pad_x, ty),
            font, scale, (0, 0, 0), thickness + 2, cv2.LINE_AA)
        cv2.putText(
            img, text, (x0 + pad_x, ty),
            font, scale, color, thickness, cv2.LINE_AA)
    return img


def _resolve_model_imgsz(model, requested_imgsz: int = 0, default: int = DEFAULT_IMGSZ) -> int:
    """Resolve YOLO inference size: explicit param > checkpoint train_args > overrides > default."""
    if requested_imgsz > 0:
        return int(requested_imgsz)
    raw = None
    ckpt = getattr(model, 'ckpt', None)
    if isinstance(ckpt, dict):
        train_args = ckpt.get('train_args')
        if isinstance(train_args, dict):
            raw = train_args.get('imgsz')
    if raw is None:
        overrides = getattr(model, 'overrides', None)
        if isinstance(overrides, dict):
            raw = overrides.get('imgsz')
    if isinstance(raw, (list, tuple)):
        vals = [int(v) for v in raw if isinstance(v, (int, float)) and not isinstance(v, bool) and int(v) > 0]
        if vals:
            return max(vals)
    elif isinstance(raw, (int, float)) and not isinstance(raw, bool) and int(raw) > 0:
        return int(raw)
    return int(default)


def _find_repo_root(start):
    """从 start 逐级向上找仓库根（判据是有 .git；worktree 里 .git 是文件）。

    注意：**不能**按 __file__ 固定上溯层数 —— colcon 会把 vision.py 拷进
    build/uv_perception/uv_perception/，固定上溯三层得到的是 workspace_auv/build，
    数据集一旦落在那里，一次 `rm -rf build` 或 colcon 清理就没了。
    逐级找 .git 在 src/、build/、install/ 三种布局下都能回到仓库根。
    """
    cur = os.path.abspath(start)
    while True:
        if os.path.exists(os.path.join(cur, '.git')):
            return cur
        parent = os.path.dirname(cur)
        if parent == cur:
            return None
        cur = parent


# 数据集落盘目录：默认仓库下的 datasets/（已在 .gitignore 中忽略）。
# 找不到仓库根时（例如被装到系统路径、或源码被单独拷走）退回 ~/.ros。
# 运行时可用 -p dataset_dir:=<path> 覆盖，路径支持 ~ 展开。
_REPO_ROOT = _find_repo_root(os.path.dirname(os.path.abspath(__file__)))
DATASET_DIR = (os.path.join(_REPO_ROOT, 'datasets') if _REPO_ROOT
               else '~/.ros/auv_dataset')
DEFAULT_MODEL_FILENAME = 'SAUVC_2027_yolo11n.pt'

import ultralytics.utils.loss

# 1. 定义所有可能缺失的损失类（占位）
class BCEDiceLoss:
    pass

class MultiChannelDiceLoss:
    pass

# 可能还有更多，例如 VFLoss, BboxLoss 等（根据你的训练版本）
# 如果你不确定，可以全部定义为空类

# 2. 注册到 ultralytics.utils.loss 模块中
ultralytics.utils.loss.BCEDiceLoss = BCEDiceLoss
ultralytics.utils.loss.MultiChannelDiceLoss = MultiChannelDiceLoss

class _ScalarKalman:
    """不依赖第三方库的一维 Kalman 滤波器 (用于平滑管道中心和角度)。"""
    def __init__(self, initial_value, process_noise=1.0, measurement_noise=3.0):
        self.x = float(initial_value)
        self.p = 100.0
        self.q = max(1e-6, float(process_noise))
        self.r = max(1e-6, float(measurement_noise))

    def predict(self):
        self.p += self.q
        return self.x

    def update(self, measurement):
        gain = self.p / (self.p + self.r)
        self.x += gain * (float(measurement) - self.x)
        self.p = (1.0 - gain) * self.p
        return self.x


class _LineFilterState:
    """保存单个相机的图像宽度和中心/方向滤波器。"""
    def __init__(self, image_width, process_noise, measurement_noise):
        self.image_width = int(image_width)
        self.kalman_center = _ScalarKalman(
            self.image_width / 2.0,
            process_noise,
            measurement_noise,
        )
        self.kalman_heading = _ScalarKalman(
            0.0,
            max(1e-6, process_noise * 0.5),
            max(1e-6, measurement_noise * 0.5),
        )


class _MjpegHandler(BaseHTTPRequestHandler):
    """Lightweight MJPEG, snapshot and status HTTP server for go2rtc and browsers."""
    node = None

    def _send_json(self, payload: dict, status: int = 200):
        body = json.dumps(payload, ensure_ascii=False).encode('utf-8')
        self.send_response(status)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Access-Control-Allow-Origin', '*')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):  # noqa: N802 - required by BaseHTTPRequestHandler
        raw_path = self.path.split('?', 1)[0].strip('/')
        valid_streams = {
            'front': ('front', False),
            'down': ('down', False),
            'front_annotated': ('front', True),
            'down_annotated': ('down', True),
        }

        if raw_path == 'status':
            if self.node is None:
                self._send_json({'ok': False, 'error': 'vision node not ready'}, 503)
                return
            self._send_json(self.node.get_stream_status())
            return

        if raw_path.startswith('snapshot/'):
            snap_name = raw_path[len('snapshot/'):]
            if snap_name not in valid_streams:
                self.send_error(
                    404, 'use /snapshot/{front|down|front_annotated|down_annotated}')
                return
            camera, annotated = valid_streams[snap_name]
            if annotated and (self.node is None or not self.node._stream_annotated):
                self.send_error(404, 'annotated streams are disabled')
                return
            payload = (
                self.node._get_stream_snapshot(camera, annotated)
                if self.node is not None else None
            )
            if payload is None:
                self.send_error(503, f'no frame available yet for {snap_name}')
                return
            self.send_response(200)
            self.send_header('Content-Type', 'image/jpeg')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Access-Control-Allow-Origin', '*')
            self.send_header('Content-Length', str(len(payload)))
            self.end_headers()
            self.wfile.write(payload)
            return

        stream = raw_path
        if stream not in valid_streams:
            self.send_error(
                404,
                'use /front, /down, /front_annotated, /down_annotated, '
                '/snapshot/<stream> or /status')
            return
        camera, annotated = valid_streams[stream]
        if annotated and (self.node is None or not self.node._stream_annotated):
            self.send_error(404, 'annotated streams are disabled')
            return

        self.send_response(200)
        self.send_header('Cache-Control', 'no-cache, private')
        self.send_header('Pragma', 'no-cache')
        self.send_header('Access-Control-Allow-Origin', '*')
        self.send_header('Connection', 'close')
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        self.end_headers()

        node = self.node
        if node is not None:
            node._adjust_stream_subscriber(camera, annotated, +1)
        try:
            last_sequence = 0
            while rclpy.ok() and node is not None:
                result = node._wait_for_stream_frame(
                    camera, annotated, last_sequence)
                if result is None:
                    break
                payload, last_sequence = result
                self.wfile.write(
                    b'--frame\r\nContent-Type: image/jpeg\r\n'
                    + f'Content-Length: {len(payload)}\r\n\r\n'.encode('ascii'))
                self.wfile.write(payload)
                self.wfile.write(b'\r\n')
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass
        finally:
            if node is not None:
                node._adjust_stream_subscriber(camera, annotated, -1)

    def log_message(self, *_args):
        pass


class _MjpegServer(ThreadingHTTPServer):
    """MJPEG server whose client threads cannot keep node shutdown alive."""

    daemon_threads = True
    allow_reuse_address = True


def _import_cv_bridge():
    global CvBridge
    if CvBridge is None:
        try:
            from cv_bridge import CvBridge as _CB
            CvBridge = _CB
        except Exception as e:
            raise ImportError(f'cv_bridge not available: {e}')


class VisionNode(Node):
    """Vision node: YOLO segmentation detection on stitched camera images, split into L/R."""

    def __init__(self):
        super().__init__('vision')

        self.declare_parameter('sim_mode', SIM_MODE)
        self._sim_mode = self.get_parameter('sim_mode').get_parameter_value().bool_value

        self.declare_parameter('enable_gortc', ENABLE_GORTC)
        self._enable_gortc = self.get_parameter(
            'enable_gortc').get_parameter_value().bool_value
        self.declare_parameter('gortc_executable', GORTC_EXECUTABLE)
        self.declare_parameter('gortc_http_port', GORTC_HTTP_PORT)
        self.declare_parameter('mjpeg_port', VISION_MJPEG_PORT)
        self.declare_parameter('stream_annotated', STREAM_ANNOTATED)
        self._stream_annotated = self.get_parameter(
            'stream_annotated').get_parameter_value().bool_value
        self.declare_parameter('stream_jpeg_quality', STREAM_JPEG_QUALITY)
        raw_quality = int(self.get_parameter(
            'stream_jpeg_quality').get_parameter_value().integer_value)
        self._stream_jpeg_quality = max(30, min(95, raw_quality))
        self.declare_parameter('stream_max_fps', STREAM_MAX_FPS)
        raw_max_fps = float(self.get_parameter(
            'stream_max_fps').get_parameter_value().double_value)
        self._stream_max_fps = max(0.0, raw_max_fps)
        self.declare_parameter('stream_max_width', STREAM_MAX_WIDTH)
        raw_max_width = int(self.get_parameter(
            'stream_max_width').get_parameter_value().integer_value)
        self._stream_max_width = max(0, raw_max_width)
        self._mjpeg_port = self.get_parameter(
            'mjpeg_port').get_parameter_value().integer_value
        gortc_port = self.get_parameter(
            'gortc_http_port').get_parameter_value().integer_value
        if not 1 <= self._mjpeg_port <= 65535:
            raise ValueError(f'mjpeg_port out of range: {self._mjpeg_port}')
        if not 1 <= gortc_port <= 65535:
            raise ValueError(f'gortc_http_port out of range: {gortc_port}')

        self.declare_parameter('enable_front_camera', ENABLE_FRONT_CAMERA)
        self.declare_parameter('enable_down_camera', ENABLE_DOWN_CAMERA)
        self._enable_front_camera = self.get_parameter('enable_front_camera').get_parameter_value().bool_value
        self._enable_down_camera = self.get_parameter('enable_down_camera').get_parameter_value().bool_value

        # --- 巡线参数 (来自仿真节点) ---
        self.declare_parameter('line_contour_min_area', 200)
        self._line_contour_min_area = int(self.get_parameter('line_contour_min_area').value)
        self.declare_parameter('line_filter_process_noise', 1.0)
        self._line_filter_process_noise = float(self.get_parameter('line_filter_process_noise').value)
        self.declare_parameter('line_filter_measurement_noise', 3.0)
        self._line_filter_measurement_noise = float(self.get_parameter('line_filter_measurement_noise').value)
        self._line_filters = {}

        self.declare_parameter('save_dataset', SAVE_DATASET)
        self._save_dataset = self.get_parameter('save_dataset').get_parameter_value().bool_value
        self.declare_parameter('dataset_dir', DATASET_DIR)
        _dataset_dir = str(
            self.get_parameter('dataset_dir').get_parameter_value().string_value).strip()
        # 空字符串按「用默认值」处理，避免误配置把数据写到不可预期的位置
        self._dataset_dir = os.path.expanduser(_dataset_dir or DATASET_DIR)
        self._dataset_last_s = {}
        self._dataset_count_s = {}
        self._dataset_write_failed = False
        if self._save_dataset:
            try:
                os.makedirs(self._dataset_dir, exist_ok=True)
            except OSError as e:
                # 目录不可用（权限/只读文件系统/磁盘满）时只关闭数据集采集，
                # 不能让整个视觉节点起不来。
                self._save_dataset = False
                self.get_logger().error(
                    f'Cannot create dataset dir {self._dataset_dir}: {e}; '
                    f'dataset capture disabled '
                    f'(override with -p dataset_dir:=<writable path>)')
            else:
                self.get_logger().info(f'Dataset saving enabled: {self._dataset_dir}')

        self.declare_parameter('confidence', CONFIDENCE)
        raw_conf = float(self.get_parameter('confidence').get_parameter_value().double_value)
        if not (0.0 < raw_conf < 1.0):
            raise ValueError(f'confidence must be in (0, 1), got {raw_conf}')
        self.declare_parameter('imgsz', 0)
        raw_imgsz = int(self.get_parameter('imgsz').get_parameter_value().integer_value)
        if raw_imgsz < 0:
            raise ValueError(f'imgsz must be >= 0 (0=auto), got {raw_imgsz}')
        self.declare_parameter('batch_stereo', True)
        raw_batch_stereo = bool(self.get_parameter('batch_stereo').get_parameter_value().bool_value)

        self.bridge = None
        self._model = None
        self._model_path = ''
        self._model_name = 'none'
        self._confidence = raw_conf
        self._requested_imgsz = raw_imgsz
        self._imgsz = raw_imgsz if raw_imgsz > 0 else DEFAULT_IMGSZ
        self._batch_stereo = raw_batch_stereo
        self._batch_fallback_logged = False
        self._model_loaded = False
        self._cv_bridge_ok = False
        self._inference_lock = threading.Lock()
        self._front_cap = None
        self._down_cap = None
        self._gortc_process = None
        self._gortc_config = None
        self._active_channels = set()
        self._mjpeg_server = None

        # 线程锁及流媒体相关
        self._vision_pool = ThreadPoolExecutor(max_workers=2, thread_name_prefix='vision')
        self._processing_lock = threading.Lock()
        self._processing = {'front': False, 'down': False}
        # 每个相机只保留最新待处理帧，避免推理慢时积压旧帧。
        self._pending_work = {'front': None, 'down': None}
        self._stream_lock = threading.Lock()
        self._stream_jpegs = {'front': None, 'down': None}
        self._stream_annotated_jpegs = {'front': None, 'down': None}
        self._stream_sequence = {'front': 0, 'down': 0}
        self._stream_annotated_sequence = {'front': 0, 'down': 0}
        self._stream_subscribers = {
            ('front', False): 0,
            ('front', True): 0,
            ('down', False): 0,
            ('down', True): 0,
        }
        self._stream_last_encode = {
            ('front', False): 0.0,
            ('front', True): 0.0,
            ('down', False): 0.0,
            ('down', True): 0.0,
        }
        self._camera_stats = {
            cam: {
                'fps': 0.0,
                'frames_total': 0,
                'det_count': 0,
                'last_frame_ts': 0.0,
                'last_annotated_ts': 0.0,
                'last_raw_ts': 0.0,
                'width': 0,
                'height': 0,
                'last_detections': [],
            }
            for cam in ('front', 'down')
        }
        self._stream_condition = threading.Condition(self._stream_lock)
        self._stream_stop = threading.Event()
        self._stream_frame_count = {'front': 0, 'down': 0}
        self._capture_frame_logged = {'front': False, 'down': False}
        self._capture_stop = threading.Event()
        self._capture_threads = []

        if self._enable_gortc:
            if self._start_mjpeg_server():
                self._start_gortc()

        # Real hardware frames remain as OpenCV arrays. cv_bridge is only
        # needed when simulation supplies sensor_msgs/Image input.
        if self._sim_mode:
            try:
                _import_cv_bridge()
                self.bridge = CvBridge()
                self._cv_bridge_ok = True
            except Exception as e:
                self.get_logger().error(f'cv_bridge not available in sim mode: {e}')

        self._init_undistort()
        self._load_model()

        # Image source: ROS topics (sim) or V4L2 devices (real)
        if self._sim_mode:
            compressed_qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
            if self._enable_front_camera:
                self.create_subscription(Image, '/auv/front_cam/stitched', self._front_img_cb, 10)
                self.create_subscription(
                    CompressedImage, '/auv/front_cam/stitched/compressed',
                    self._front_compressed_cb, compressed_qos)
            if self._enable_down_camera:
                self.create_subscription(Image, '/auv/down_cam/stitched', self._down_img_cb, 10)
                self.create_subscription(
                    CompressedImage, '/auv/down_cam/stitched/compressed',
                    self._down_compressed_cb, compressed_qos)
            self.get_logger().info('Vision node started (sim mode: ROS raw + compressed topics)')
            active_cams = []
            if self._enable_front_camera:
                active_cams.append('front')
            if self._enable_down_camera:
                active_cams.append('down')
        else:
            self.declare_parameter('front_cam_path', FRONT_CAMERA_DEVICE)
            self.declare_parameter('down_cam_path', DOWN_CAMERA_DEVICE)
            front_path = self.get_parameter('front_cam_path').get_parameter_value().string_value
            down_path = self.get_parameter('down_cam_path').get_parameter_value().string_value

            if self._enable_front_camera:
                self._front_cap = cv2.VideoCapture(front_path)
                self._front_cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                self._front_cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
                self._front_cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRONT_CAPTURE_RESOLUTION[0])
                self._front_cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRONT_CAPTURE_RESOLUTION[1])
            if self._enable_down_camera:
                self._down_cap = cv2.VideoCapture(down_path)
                self._down_cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                self._down_cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
                self._down_cap.set(cv2.CAP_PROP_FRAME_WIDTH, DOWN_CAPTURE_RESOLUTION[0])
                self._down_cap.set(cv2.CAP_PROP_FRAME_HEIGHT, DOWN_CAPTURE_RESOLUTION[1])

            active_cams = []
            for cap, camera, path in ((self._front_cap, 'front', front_path),
                                      (self._down_cap, 'down', down_path)):
                if cap is not None and cap.isOpened():
                    active_cams.append(camera)
                    thread = threading.Thread(
                        target=self._capture_camera_loop,
                        args=(cap, camera),
                        name=f'capture-{camera}', daemon=True)
                    self._capture_threads.append(thread)
                    thread.start()
                elif cap is not None:
                    self.get_logger().error(f'Cannot open {camera} camera: {path}')
            self.get_logger().info(
                f'Vision node started (real mode: front={front_path}, down={down_path}, active={active_cams})')

        # Detection and state publishers — only for active cameras.
        # Image publishers are intentionally absent: video is served through
        # the local MJPEG endpoint / go2rtc.
        for cam in active_cams:
            self._active_channels.add(f'{cam}_left')
            self._active_channels.add(f'{cam}_right')
        self.pub_det = {}
        self.pub_gate_evidence = self.create_publisher(String, '/perception/gate_evidence', 10)
        self.pub_instance_geometry = self.create_publisher(String, '/perception/instance_geometry', 10)
        model_classes_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pub_model_classes = self.create_publisher(
            String, '/perception/model_classes', model_classes_qos)
        self._publish_model_classes()
        self._undistort_maps: dict[tuple[str, int, int], tuple] = {}
        self.pub_line = {}
        self.pub_flow = {}
        self._flow_prev: dict[str, tuple[float, np.ndarray]] = {}
        self._flow_hann = cv2.createHanningWindow((320, 240), cv2.CV_32F)
        for cam in active_cams:
            self.pub_flow[cam] = self.create_publisher(
                Vector3Stamped, f'/perception/optical_flow/{cam}', 10)
        for ch in sorted(self._active_channels):
            self.pub_det[ch] = self.create_publisher(DetectionArray, f'/perception/detection/{ch}', 10)
            self.pub_line[ch] = self.create_publisher(LineState, f'/perception/line/{ch}', 10)

        # ── ArUco detection (DICT_4X4_50 6x6 含黑边，兼容 ID 0..5) ─────────
        self._aruco_detector = None
        self._apriltag_detector = None
        self._apriltag_clahe = None
        self._aruco_lock = threading.Lock()
        self._aruco_frames = None
        self._aruco_stop = threading.Event()
        self._aruco_thread = None
        self._aruco_pub = None
        self._apriltag_pub = None
        if 'front' in active_cams:
            try:
                aruco = getattr(cv2, 'aruco')
                aruco_dict = aruco.getPredefinedDictionary(aruco.DICT_4X4_1000)
                aruco_params = aruco.DetectorParameters()
                self._aruco_detector = aruco.ArucoDetector(aruco_dict, aruco_params)
            except (AttributeError, cv2.error) as e:
                self.get_logger().warn(f'OpenCV ArUco unavailable, marker detection disabled: {e}')
            try:
                self._apriltag_detector = build_apriltag_detector()
                self._apriltag_clahe = cv2.createCLAHE(clipLimit=3.0, tileGridSize=(8, 8))
            except (AttributeError, cv2.error) as e:
                self.get_logger().warn(f'OpenCV ArUco 4x4_50 unavailable: {e}')
            self._aruco_pub = self.create_publisher(Int32MultiArray, '/perception/aruco/ids', 10)
            self._apriltag_pub = self.create_publisher(Int32MultiArray, '/perception/apriltag/ids', 10)
            if self._aruco_detector is not None or self._apriltag_detector is not None:
                self._aruco_thread = threading.Thread(target=self._aruco_loop, daemon=True)
                self._aruco_thread.start()
        else:
            self.get_logger().warn('ArUco/AprilTag detection disabled (no front camera)')

    def _detect_apriltags_on_gray(self, gray):
        return detect_apriltags_multipass(
            self._apriltag_detector, self._apriltag_clahe, gray
        )

    def _aruco_loop(self):
        """Background thread: detect ArUco & AprilTag 36h11 markers on front camera halves."""
        while rclpy.ok() and not self._aruco_stop.is_set():
            with self._aruco_lock:
                frames = self._aruco_frames
                self._aruco_frames = None
            if frames is not None:
                try:
                    grays = [cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) for img in frames]
                    if self._aruco_detector is not None:
                        all_ids = set()
                        for gray in grays:
                            _, ids, _ = self._aruco_detector.detectMarkers(gray)
                            if ids is not None:
                                all_ids.update(int(m) for m in ids.flatten() if 0 <= int(m) <= 6)
                        msg = Int32MultiArray()
                        msg.data = sorted(all_ids)
                        self._aruco_pub.publish(msg)
                    if self._apriltag_detector is not None:
                        at_ids = set()
                        for gray in grays:
                            at_ids.update(self._detect_apriltags_on_gray(gray))
                        if at_ids:
                            at_msg = Int32MultiArray()
                            at_msg.data = sorted(at_ids)
                            self._apriltag_pub.publish(at_msg)
                except Exception as e:
                    self.get_logger().warn(f'ArUco/AprilTag detection error: {e}')
            self._aruco_stop.wait(0.05)  # ~20 Hz

    def _start_mjpeg_server(self):
        try:
            _MjpegHandler.node = self
            self._mjpeg_server = _MjpegServer(
                ('0.0.0.0', self._mjpeg_port), _MjpegHandler)
            threading.Thread(
                target=self._mjpeg_server.serve_forever,
                name='vision-mjpeg', daemon=True).start()
            self.get_logger().info(f'Local MJPEG server listening on port {self._mjpeg_port}')
            return True
        except (OSError, ValueError) as e:
            self._mjpeg_server = None
            _MjpegHandler.node = None
            self.get_logger().error(f'Cannot open MJPEG port {self._mjpeg_port}: {e}')
            return False

    def _start_gortc(self):
        executable = self._find_gortc()
        if executable is None:
            self.get_logger().warn(
                'go2rtc executable not found; local MJPEG remains available')
            return

        port = self.get_parameter('gortc_http_port').get_parameter_value().integer_value
        self._gortc_config = os.path.join('/tmp', f'vision_go2rtc_{os.getpid()}.yaml')
        config = (
            'api:\n'
            f'  listen: ":{port}"\n'
            'streams:\n'
            f'  front: "http://127.0.0.1:{self._mjpeg_port}/front"\n'
            f'  down: "http://127.0.0.1:{self._mjpeg_port}/down"\n'
        )
        if self._stream_annotated:
            config += (
                f'  front_annotated: "http://127.0.0.1:{self._mjpeg_port}/front_annotated"\n'
                f'  down_annotated: "http://127.0.0.1:{self._mjpeg_port}/down_annotated"\n'
            )
        try:
            with open(self._gortc_config, 'w', encoding='utf-8') as config_file:
                config_file.write(config)
            self._gortc_process = subprocess.Popen(
                [executable, '-config', self._gortc_config],
                stdin=subprocess.DEVNULL,
                stdout=None,
                stderr=None,
            )
            if self._gortc_process.poll() is not None:
                raise RuntimeError(
                    f'go2rtc exited immediately with code {self._gortc_process.returncode}')
            streams = 'front, down'
            if self._stream_annotated:
                streams += ', front_annotated, down_annotated'
            self.get_logger().info(
                f'go2rtc started on port {port}; web UI streams: {streams}')
        except (OSError, ValueError, RuntimeError) as e:
            self.get_logger().error(f'Failed to start go2rtc: {e}')

    def _find_gortc(self):
        configured = self.get_parameter('gortc_executable').get_parameter_value().string_value.strip()
        candidates = [os.environ.get('GO2RTC_BIN'), configured]
        try:
            from ament_index_python.packages import get_package_share_directory
            candidates.append(os.path.join(get_package_share_directory('uv_perception'), 'bin', 'go2rtc'))
        except Exception:
            pass
        cur = os.path.dirname(os.path.abspath(__file__))
        while True:
            candidates.append(os.path.join(cur, 'third_party', 'go2rtc', 'go2rtc'))
            parent = os.path.dirname(cur)
            if parent == cur:
                break
            cur = parent
        candidates.append('/ws/third_party/go2rtc/go2rtc')
        candidates.append(os.path.expanduser('~/YouLong_AUV_Control_System/third_party/go2rtc/go2rtc'))
        candidates.append('go2rtc')

        for candidate in candidates:
            if candidate:
                resolved = shutil.which(candidate)
                if resolved and os.path.isfile(resolved) and os.access(resolved, os.X_OK):
                    return resolved
        return None

    def destroy_node(self):
        self._stream_stop.set()
        with self._stream_condition:
            self._stream_condition.notify_all()
        _MjpegHandler.node = None

        if self._mjpeg_server is not None:
            self._mjpeg_server.shutdown()
            self._mjpeg_server.server_close()
        self._capture_stop.set()
        for thread in self._capture_threads:
            thread.join(timeout=1.0)
        self._aruco_stop.set()
        if self._aruco_thread is not None:
            self._aruco_thread.join(timeout=1.0)
        self._vision_pool.shutdown(wait=True, cancel_futures=True)
        for cap in (self._front_cap, self._down_cap):
            if cap is not None:
                cap.release()
        if self._gortc_process is not None and self._gortc_process.poll() is None:
            self._gortc_process.terminate()
            try:
                self._gortc_process.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                self._gortc_process.kill()
        if self._gortc_config:
            try:
                os.unlink(self._gortc_config)
            except OSError:
                pass
        super().destroy_node()

    def _init_undistort(self):
        """Load camera calibration.

        Calibration is intentionally EMPTY right now (new cameras, not yet
        calibrated): an empty ``*_camera_matrix`` means "not calibrated", so
        undistortion is skipped instead of failing.
        """
        self.declare_parameter('front_camera_matrix', list(FRONT_CAMERA_MATRIX))
        self.declare_parameter('front_dist_coeffs', list(FRONT_DIST_COEFFS))
        self.declare_parameter('down_camera_matrix', list(DOWN_CAMERA_MATRIX))
        self.declare_parameter('down_dist_coeffs', list(DOWN_DIST_COEFFS))

        def _load_calib(prefix):
            k_values = self.get_parameter(
                f'{prefix}_camera_matrix').get_parameter_value().double_array_value
            d_values = self.get_parameter(
                f'{prefix}_dist_coeffs').get_parameter_value().double_array_value

            # 空矩阵 = 尚未标定，这是当前预期状态，不是错误。
            if len(k_values) == 0:
                return None, None
            try:
                if len(k_values) != 9:
                    raise ValueError(f'camera matrix has {len(k_values)} values, expected 9')
                if len(d_values) not in (0, 4, 5, 8, 12, 14):
                    raise ValueError(
                        f'distortion coefficients have {len(d_values)} values')
                return (
                    np.array(k_values, dtype=np.float32).reshape(3, 3),
                    np.array(d_values, dtype=np.float32),
                )
            except (TypeError, ValueError) as e:
                self.get_logger().error(
                    f'Invalid {prefix} camera calibration ({e}); undistortion disabled for it')
                return None, None

        self._front_K, self._front_D = _load_calib('front')
        self._down_K, self._down_D = _load_calib('down')

        if self._sim_mode:
            self.get_logger().info(
                'sim_mode: Stonefish images are distortion-free, undistortion not needed')

        for cam, K in (('front', self._front_K), ('down', self._down_K)):
            if K is None:
                self.get_logger().warn(
                    f'{cam} camera has no calibration -> undistortion skipped. '
                    f'This is the expected state until the new cameras are '
                    f'calibrated (fill {cam.upper()}_CAMERA_MATRIX / '
                    f'{cam.upper()}_DIST_COEFFS in vision.py).')
            else:
                self.get_logger().info(
                    f'{cam} camera calibration loaded: fx={K[0, 0]:.1f}, '
                    f'fy={K[1, 1]:.1f}, cx={K[0, 2]:.1f}, cy={K[1, 2]:.1f}')

    def _load_model(self):
        self.declare_parameter('model_path', '')
        model_path = self.get_parameter('model_path').get_parameter_value().string_value.strip()
        try:
            from ultralytics import YOLO
            if not model_path:
                repo_dir = os.path.abspath(os.path.join(
                    os.path.dirname(os.path.dirname(__file__)), '..', '..', '..'))
                candidates = [
                    os.path.expanduser(
                        f'~/YouLong_AUV_Control_System/workspace_auv/src/datas/{DEFAULT_MODEL_FILENAME}'),
                    os.path.join(
                        repo_dir, 'workspace_auv', 'src', 'datas', DEFAULT_MODEL_FILENAME),
                    os.path.join(repo_dir, 'datas', DEFAULT_MODEL_FILENAME),
                ]
                for candidate in candidates:
                    if os.path.exists(candidate):
                        model_path = candidate
                        break

            if model_path and os.path.exists(model_path):
                self._model = YOLO(model_path)
                self._model_path = os.path.abspath(model_path)
                self._model_name = os.path.basename(model_path)
                self._imgsz = _resolve_model_imgsz(self._model, self._requested_imgsz, DEFAULT_IMGSZ)
                self._model_loaded = True
                self.get_logger().info(f'YOLO model loaded: {model_path}')
                self.get_logger().info(
                    f'YOLO inference config: conf={self._confidence:.2f}, '
                    f'imgsz={self._imgsz} (requested={self._requested_imgsz}), '
                    f'batch_stereo={self._batch_stereo}')
                names = getattr(self._model, 'names', None)
                if names is not None:
                    self.get_logger().info(f'YOLO classes: {names}')
                try:
                    self._red_drum_ids = {
                        int(k) for k, v in dict(names).items()
                        if str(v) in RED_DRUM_NAMES}
                except Exception:
                    self._red_drum_ids = set()
                self.get_logger().info(
                    f'vision red_drum ids={sorted(self._red_drum_ids)}, '
                    f'max per frame={MAX_RED_DRUMS}')
            else:
                self.get_logger().warn(f'YOLO model not found, detection disabled')
        except ImportError:
            self.get_logger().warn('ultralytics not installed, detection disabled')
        except Exception as e:
            self.get_logger().error(f'Failed to load YOLO model, detection disabled: {e}')

    def _publish_model_classes(self):
        """Publish loaded YOLO class-id -> name map with transient_local QoS."""
        pub = getattr(self, 'pub_model_classes', None)
        if pub is None or self._model is None:
            return
        names = getattr(self._model, 'names', None)
        if names is None:
            return
        try:
            if isinstance(names, dict):
                mapping = {str(int(k)): str(v) for k, v in names.items()}
            else:
                mapping = {str(i): str(v) for i, v in enumerate(names)}
            pub.publish(String(data=json.dumps({
                'model': self._model_name,
                'classes': mapping,
            })))
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'Failed to publish /perception/model_classes: {exc}')

    def _front_img_cb(self, msg: Image):
        self._submit_image(msg, 'front')

    def _down_img_cb(self, msg: Image):
        self._submit_image(msg, 'down')

    def _front_compressed_cb(self, msg: CompressedImage):
        self._submit_work('front', ('ros_compressed', msg))

    def _down_compressed_cb(self, msg: CompressedImage):
        self._submit_work('down', ('ros_compressed', msg))

    def _submit_image(self, msg: Image, camera: str):
        """Queue the latest ROS image without allowing executor backlog."""
        if not self._cv_bridge_ok:
            return
        self._submit_work(camera, ('ros_image', msg))

    def _submit_frame(self, frame, camera: str, stamp=None, raw_streamed=False):
        """Queue a native OpenCV frame; no ROS Image is created."""
        self._submit_work(camera, ('opencv', frame, stamp, raw_streamed))

    def _submit_work(self, camera: str, work):
        if camera not in self._processing:
            self.get_logger().error(f'Unknown camera source: {camera}')
            return

        with self._processing_lock:
            self._pending_work[camera] = work
            if self._processing[camera]:
                return
            self._processing[camera] = True

        def worker():
            while True:
                with self._processing_lock:
                    work_item = self._pending_work[camera]
                    self._pending_work[camera] = None
                    if work_item is None:
                        self._processing[camera] = False
                        return
                try:
                    self._process_work(work_item, camera)
                except Exception as e:
                    self.get_logger().error(
                        f'Frame processing failed ({camera}): {e}')

        try:
            self._vision_pool.submit(worker)
        except RuntimeError as e:
            with self._processing_lock:
                self._pending_work[camera] = None
                self._processing[camera] = False
            self.get_logger().warn(f'Cannot schedule {camera} frame: {e}')

    def _process_work(self, work, camera: str):
        source = work[0]
        if source == 'ros_compressed':
            msg = work[1]
            try:
                buf = np.frombuffer(msg.data, dtype=np.uint8)
                cv_img = cv2.imdecode(buf, cv2.IMREAD_COLOR)
                if cv_img is None:
                    raise ValueError('cv2.imdecode returned None')
            except Exception as e:
                self.get_logger().warn(f'Compressed image decode failed ({camera}): {e}')
                return
            if not self._capture_frame_logged[camera]:
                self._capture_frame_logged[camera] = True
                self.get_logger().info(
                    f'{camera} camera first frame received (ros_compressed): '
                    f'shape={cv_img.shape}, bytes={len(msg.data)}')
            self._process_frame(msg.header, cv_img, camera)
            return

        if source == 'ros_image':
            msg = work[1]
            try:
                cv_img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            except Exception as e:
                self.get_logger().warn(f'Image conversion failed ({camera}): {e}')
                return
            if not self._capture_frame_logged[camera]:
                self._capture_frame_logged[camera] = True
                self.get_logger().info(
                    f'{camera} camera first frame received (ros_image): '
                    f'shape={cv_img.shape}')
            self._process_frame(msg.header, cv_img, camera)
            return

        if source == 'opencv':
            frame, stamp, raw_streamed = work[1], work[2], work[3]
            header = Header()
            header.stamp = stamp if stamp is not None else self.get_clock().now().to_msg()
            self._process_frame(header, frame, camera, not raw_streamed)
            return

        raise ValueError(f'unknown frame source {source!r}')

    @staticmethod
    def _normalize_frame(frame):
        if not isinstance(frame, np.ndarray) or frame.size == 0:
            return None
        if frame.ndim == 2:
            return cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
        if frame.ndim != 3 or frame.shape[2] not in (3, 4):
            return None
        if frame.shape[2] == 4:
            return cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR)
        return frame

    def _process_frame(self, header, frame, camera: str, update_raw_stream=True):
        # 未激活的相机通道没有发布者，直接跳过避免 KeyError
        if f'{camera}_left' not in self._active_channels:
            return
        cv_img = self._normalize_frame(frame)
        if cv_img is None:
            self.get_logger().warn(f'Invalid {camera} frame, dropping it')
            return
        if cv_img.shape[0] < 2 or cv_img.shape[1] < 2:
            self.get_logger().warn(f'{camera} frame is too small: {cv_img.shape}')
            return

        # 数据集保存的是「整幅、未切分、未去畸变」的拼接原图（left+right 并排）：
        #   * 去畸变挂在左右切片之后（见下方 left_img/right_img），保存点放在
        #     切片之前，因此与 K/D 是否已标定完全解耦 —— 将来填入标定参数
        #     不会改变已采集数据的几何，标定前后采的数据可以混用；
        #   * 早于 _model_loaded 判断，模型缺失时仍能采集（可作验证集/标定用）。
        # 注意：这不是传感器原始像素 —— 上游已经过「摄像头内 JPEG 编码 →
        # USB/MJPEG → OpenCV 解码」，且 cv2.imwrite 会再做一次 JPEG q95。
        if self._save_dataset:
            self._save_frame(cv_img, camera)

        # 给客户端缓存最新原图，不依赖 YOLO 是否加载成功。
        if update_raw_stream:
            self._update_stream_frame(camera, cv_img)

        if not self._model_loaded:
            if self._should_encode_stream(camera, True):
                hud_frame = cv_img.copy()
                _draw_hud_panel(hud_frame, [
                    (f'model=none (detection disabled) | imgsz={self._imgsz} | conf={self._confidence:.2f}', (80, 180, 255)),
                    (f'{camera} | waiting for weights', (200, 220, 240)),
                ])
                self._update_annotated_stream(camera, hud_frame)
            return

        K = self._front_K if camera == 'front' else self._down_K
        D = self._front_D if camera == 'front' else self._down_D

        h, w = cv_img.shape[:2]
        mid = w // 2
        # 去畸变仅在「实机 + 已标定」时执行：
        #   * 仿真图像由 Stonefish 渲染，本身无畸变；
        #   * 新摄像头尚未标定时 K/D 为空，直接按原图切分（分辨率不变）。
        if ENABLE_UNDISTORT and not self._sim_mode and K is not None and D is not None:
            left_raw = cv_img[:, :mid]
            right_raw = cv_img[:, mid:]
            lh, lw = left_raw.shape[:2]
            rh, rw = right_raw.shape[:2]
            l_key = (f'{camera}_left', lh, lw)
            r_key = (f'{camera}_right', rh, rw)
            if l_key not in self._undistort_maps:
                self._undistort_maps[l_key] = cv2.initUndistortRectifyMap(
                    K, D, None, K, (lw, lh), cv2.CV_16SC2)
            if r_key not in self._undistort_maps:
                self._undistort_maps[r_key] = cv2.initUndistortRectifyMap(
                    K, D, None, K, (rw, rh), cv2.CV_16SC2)
            lm1, lm2 = self._undistort_maps[l_key]
            rm1, rm2 = self._undistort_maps[r_key]
            left_img = cv2.remap(left_raw, lm1, lm2, cv2.INTER_LINEAR)
            right_img = cv2.remap(right_raw, rm1, rm2, cv2.INTER_LINEAR)
        else:
            left_img = cv_img[:, :mid]
            right_img = cv_img[:, mid:]

        # 提供给 ArUco / AprilTag 线程（上一帧未被消费时跳过整图拷贝）
        if (
            camera == 'front'
            and (self._aruco_detector is not None or self._apriltag_detector is not None)
            and self._aruco_frames is None
        ):
            with self._aruco_lock:
                if self._aruco_frames is None:
                    self._aruco_frames = (left_img.copy(), right_img.copy())

        # 懒计算轻量光流（仅在 /perception/optical_flow/<cam> 有订阅者时运行，如启动自校准）
        self._publish_optical_flow_if_needed(camera, header, left_img)

        left_name = f'{camera}_left'
        right_name = f'{camera}_right'

        # Canonical per-eye resolution expected by position.py / uv_task geometry.
        nom_w, nom_h = (FRONT_CAMERA_RESOLUTION if camera == 'front'
                        else DOWN_CAMERA_RESOLUTION)
        eye_h, eye_w = left_img.shape[:2]
        scale_x = float(nom_w) / float(eye_w) if eye_w > 0 else 1.0
        scale_y = float(nom_h) / float(eye_h) if eye_h > 0 else 1.0

        # Run stereo detection & filtering (single batch=2 call when supported)
        (det_left, polys_left, line_left, debug_info_left), (
            det_right, polys_right, line_right, debug_info_right
        ) = self._detect_pair(header, left_name, left_img, right_name, right_img)
        self.pub_det[left_name].publish(
            self._scale_detection_array(det_left, scale_x, scale_y))
        self.pub_line[left_name].publish(line_left)
        self.pub_det[right_name].publish(
            self._scale_detection_array(det_right, scale_x, scale_y))
        self.pub_line[right_name].publish(line_right)

        # 更新该相机的 FPS 与检测统计（供 HUD 与 /status 接口使用）
        now_m = time.monotonic()
        total_dets = len(det_left.detections) + len(det_right.detections)
        det_summary = []
        for side_name, det_msg in ((left_name, det_left), (right_name, det_right)):
            for d in det_msg.detections[:20]:
                det_summary.append({
                    'camera': side_name,
                    'class_id': int(d.class_id),
                    'class_name': class_name(self._model.names, d.class_id),
                    'confidence': round(float(d.confidence), 3),
                })
        det_summary.sort(key=lambda item: item['confidence'], reverse=True)
        with self._stream_lock:
            st = self._camera_stats[camera]
            prev_ts = st['last_frame_ts']
            if prev_ts > 0.0:
                dt = now_m - prev_ts
                if 1e-3 < dt < 5.0:
                    inst_fps = 1.0 / dt
                    st['fps'] = inst_fps if st['fps'] <= 0.0 else (0.75 * st['fps'] + 0.25 * inst_fps)
            st['last_frame_ts'] = now_m
            st['frames_total'] += 1
            st['det_count'] = total_dets
            st['width'] = int(w)
            st['height'] = int(h)
            st['last_detections'] = det_summary[:12]
            fps_val = st['fps']

        # 低开销策略：仅在有订阅者或尚未生成首帧缓存时才画框和做 JPEG 编码
        if self._should_encode_stream(camera, True):
            annotated_left = self._draw_boxes(
                left_img, det_left, polys_left, line_left, debug_info_left,
                cam_label=left_name, fps=fps_val)
            annotated_right = self._draw_boxes(
                right_img, det_right, polys_right, line_right, debug_info_right,
                cam_label=right_name, fps=fps_val)
            self._update_annotated_stream(
                camera, np.hstack((annotated_left, annotated_right)))

    def _adjust_stream_subscriber(self, camera: str, annotated: bool, delta: int):
        key = (camera, bool(annotated))
        with self._stream_lock:
            if key in self._stream_subscribers:
                self._stream_subscribers[key] = max(
                    0, self._stream_subscribers[key] + int(delta))

    def _should_encode_stream(self, camera: str, annotated: bool) -> bool:
        """Skip drawing/encoding when nobody is watching (after caching first frame)."""
        if annotated and not self._stream_annotated:
            return False
        key = (camera, bool(annotated))
        cache = self._stream_annotated_jpegs if annotated else self._stream_jpegs
        with self._stream_lock:
            has_cached = cache.get(camera) is not None
            subs = self._stream_subscribers.get(key, 0)
            last_enc = self._stream_last_encode.get(key, 0.0)
        if not has_cached:
            return True
        if subs <= 0:
            return False
        if self._stream_max_fps > 0.0:
            min_interval = 1.0 / self._stream_max_fps
            if (time.monotonic() - last_enc) < min_interval:
                return False
        return True

    def _encode_jpeg_for_stream(self, frame):
        out = frame
        if self._stream_max_width > 0 and frame.shape[1] > self._stream_max_width:
            scale = float(self._stream_max_width) / float(frame.shape[1])
            new_h = max(2, int(round(frame.shape[0] * scale)))
            out = cv2.resize(
                frame, (self._stream_max_width, new_h),
                interpolation=cv2.INTER_AREA)
        return cv2.imencode(
            '.jpg', out, [cv2.IMWRITE_JPEG_QUALITY, self._stream_jpeg_quality])

    def _get_stream_snapshot(self, camera: str, annotated: bool):
        cache = self._stream_annotated_jpegs if annotated else self._stream_jpegs
        with self._stream_lock:
            return cache.get(camera)

    def get_stream_status(self) -> dict:
        now_m = time.monotonic()
        with self._stream_lock:
            cams = {}
            for cam in ('front', 'down'):
                st = self._camera_stats[cam]
                age_s = (now_m - st['last_frame_ts']) if st['last_frame_ts'] > 0.0 else None
                ann_age_s = (now_m - st['last_annotated_ts']) if st['last_annotated_ts'] > 0.0 else None
                raw_age_s = (now_m - st['last_raw_ts']) if st['last_raw_ts'] > 0.0 else None
                cams[cam] = {
                    'fps': round(float(st['fps']), 1),
                    'frames_total': int(st['frames_total']),
                    'det_count': int(st['det_count']),
                    'width': int(st['width']),
                    'height': int(st['height']),
                    'age_s': round(age_s, 2) if age_s is not None else None,
                    'annotated_age_s': round(ann_age_s, 2) if ann_age_s is not None else None,
                    'raw_age_s': round(raw_age_s, 2) if raw_age_s is not None else None,
                    'has_raw_frame': self._stream_jpegs[cam] is not None,
                    'has_annotated_frame': self._stream_annotated_jpegs[cam] is not None,
                    'top_detections': list(st['last_detections']),
                }
            subs = {
                'front': int(self._stream_subscribers[('front', False)]),
                'front_annotated': int(self._stream_subscribers[('front', True)]),
                'down': int(self._stream_subscribers[('down', False)]),
                'down_annotated': int(self._stream_subscribers[('down', True)]),
            }
        return {
            'ok': True,
            'model_loaded': bool(self._model_loaded),
            'model_name': self._model_name,
            'model_path': self._model_path,
            'imgsz': int(self._imgsz),
            'batch_stereo': bool(self._batch_stereo),
            'confidence': round(float(self._confidence), 3),
            'stream_annotated': bool(self._stream_annotated),
            'stream_max_fps': float(self._stream_max_fps),
            'stream_jpeg_quality': int(self._stream_jpeg_quality),
            'mjpeg_port': int(self._mjpeg_port),
            'sim_mode': bool(self._sim_mode),
            'cameras': cams,
            'subscribers': subs,
            'timestamp': time.time(),
        }

    def _update_stream_frame(self, camera: str, frame):
        """Update the raw MJPEG frame cache consumed by go2rtc."""
        if not self._should_encode_stream(camera, False):
            return
        ok, encoded = self._encode_jpeg_for_stream(frame)
        if not ok:
            self.get_logger().warn(f'JPEG encoding failed for {camera} raw stream')
            return
        now_m = time.monotonic()
        with self._stream_condition:
            self._stream_jpegs[camera] = encoded.tobytes()
            self._stream_sequence[camera] += 1
            self._stream_last_encode[(camera, False)] = now_m
            self._camera_stats[camera]['last_raw_ts'] = now_m
            self._stream_condition.notify_all()

    def _update_annotated_stream(self, camera: str, frame):
        """Update the annotated MJPEG frame cache consumed by go2rtc."""
        if not self._stream_annotated:
            return
        ok, encoded = self._encode_jpeg_for_stream(frame)
        if not ok:
            self.get_logger().warn(
                f'JPEG encoding failed for {camera} annotated stream')
            return
        now_m = time.monotonic()
        with self._stream_condition:
            self._stream_annotated_jpegs[camera] = encoded.tobytes()
            self._stream_annotated_sequence[camera] += 1
            self._stream_last_encode[(camera, True)] = now_m
            self._camera_stats[camera]['last_annotated_ts'] = now_m
            self._stream_condition.notify_all()

    def _wait_for_stream_frame(self, camera: str, annotated: bool, last_sequence: int):
        """Wait for a newer encoded frame, returning None during shutdown."""
        sequence_cache = (
            self._stream_annotated_sequence if annotated else self._stream_sequence)
        jpeg_cache = (
            self._stream_annotated_jpegs if annotated else self._stream_jpegs)
        with self._stream_condition:
            while not self._stream_stop.is_set():
                sequence = sequence_cache[camera]
                payload = jpeg_cache[camera]
                if payload is not None and sequence != last_sequence:
                    return payload, sequence
                self._stream_condition.wait(timeout=0.5)
        return None

    @staticmethod
    def _scale_detection_array(det_msg: DetectionArray, sx: float, sy: float) -> DetectionArray:
        """Scale Detection pixel coords to canonical camera resolution without mutating det_msg."""
        if abs(sx - 1.0) < 1e-4 and abs(sy - 1.0) < 1e-4:
            return det_msg
        scaled = DetectionArray()
        scaled.header = det_msg.header
        scaled.camera_name = det_msg.camera_name
        for d in det_msg.detections:
            sd = Detection()
            sd.class_id = d.class_id
            sd.confidence = d.confidence
            sd.pixel_x = float(d.pixel_x * sx)
            sd.pixel_y = float(d.pixel_y * sy)
            sd.bbox_x1 = float(d.bbox_x1 * sx)
            sd.bbox_y1 = float(d.bbox_y1 * sy)
            sd.bbox_x2 = float(d.bbox_x2 * sx)
            sd.bbox_y2 = float(d.bbox_y2 * sy)
            scaled.detections.append(sd)
        return scaled

    def _detect_pair(
        self,
        header,
        left_name: str,
        left_img,
        right_name: str,
        right_img,
    ) -> tuple[tuple, tuple]:
        """双目推理：优先单次 ``batch=2`` 调用，不支持（如静态 batch=1 engine）时优雅退回串行。"""
        if self._batch_stereo:
            try:
                with self._inference_lock:
                    results = self._model(
                        [left_img, right_img],
                        conf=self._confidence,
                        imgsz=self._imgsz,
                        verbose=False,
                    )
                if results is None or len(results) != 2:
                    raise RuntimeError(
                        f'expected 2 batched results, got {None if results is None else len(results)}'
                    )
                return (
                    self._detect(header, left_name, left_img, _precomputed_results=[results[0]]),
                    self._detect(header, right_name, right_img, _precomputed_results=[results[1]]),
                )
            except Exception as e:
                if not self._batch_fallback_logged:
                    self._batch_fallback_logged = True
                    self.get_logger().warn(
                        f'YOLO batch=2 inference unsupported/failed ({left_name}/{right_name}): {e}; '
                        'falling back to sequential batch=1 inference'
                    )
                self._batch_stereo = False
        return (
            self._detect(header, left_name, left_img),
            self._detect(header, right_name, right_img),
        )

    def _detect(self, header, camera_name: str, cv_img, _precomputed_results=None) -> tuple:
        """运行 YOLO 并在同一模型上提取 LineState 及调试信息。

        支持传入 ``_precomputed_results``（来自 ``_detect_pair`` 的 ``batch=2`` 推理结果），
        保持方法自包含以便单测 AST 提取。
        """
        det_array = DetectionArray()
        det_array.header = header
        det_array.camera_name = camera_name

        line_state = LineState()
        line_state.stamp = header.stamp
        line_state.camera_name = camera_name
        line_state.detected = False

        polygons = []
        debug_info = {}

        if _precomputed_results is None:
            try:
                # Ultralytics/PyTorch models are shared by the front and down
                # workers; serialize inference to avoid backend races.
                with self._inference_lock:
                    results = self._model(
                        cv_img,
                        conf=self._confidence,
                        imgsz=self._imgsz,
                        verbose=False,
                    )
            except Exception as e:
                self.get_logger().error(f'YOLO inference failed ({camera_name}): {e}')
                return det_array, polygons, line_state, debug_info
        else:
            results = _precomputed_results

        best_pipe_poly = None
        max_pipe_area = 0.0

        for result in results:
            if result.boxes is None:
                continue
            
            boxes = result.boxes
            masks = getattr(result, 'masks', None)

            # Scene cardinality: at most three red drums exist.  YOLO can
            # produce duplicate/false red detections in one frame; keep the
            # top three by confidence so position never receives more than the
            # physical count from one camera frame.
            red_indices = [i for i in range(len(boxes))
                           if int(boxes.cls[i]) in self._red_drum_ids]
            keep_red = None
            if len(red_indices) > MAX_RED_DRUMS:
                red_indices.sort(
                    key=lambda idx: float(boxes.conf[idx]), reverse=True)
                keep_red = set(red_indices[:MAX_RED_DRUMS])
                self.get_logger().warn(
                    f'red_drump detections {len(red_indices)} -> '
                    f'{MAX_RED_DRUMS} (scene cardinality)')

            for i in range(len(boxes)):
                if (keep_red is not None
                        and int(boxes.cls[i]) in self._red_drum_ids
                        and i not in keep_red):
                    continue
                det = Detection()
                det.class_id = int(boxes.cls[i])
                det.confidence = float(boxes.conf[i])
                name = class_name(self._model.names, det.class_id)
                if name == 'pipe' and det.confidence < PIPE_CONFIDENCE:
                    continue
                x1, y1, x2, y2 = boxes.xyxy[i].tolist()
                det.bbox_x1 = x1
                det.bbox_y1 = y1
                det.bbox_x2 = x2
                det.bbox_y2 = y2
                det.pixel_x = (x1 + x2) / 2.0
                det.pixel_y = (y1 + y2) / 2.0
                poly = None
                if masks is not None and len(masks.xy) > i:
                    poly = masks.xy[i].astype(np.float32)
                    if len(poly) < 3:
                        poly = None
                if poly is not None:
                    geometry = instance_geometry(poly, name, cv_img.shape, (x1, y1, x2, y2))
                    if geometry:
                        det.pixel_x, det.pixel_y = geometry['pixel']
                        debug_info.setdefault('instances', []).append(dict(
                            geometry, class_id=det.class_id, confidence=det.confidence))
                det_array.detections.append(det)
                polygons.append(poly)
                if name == 'pipe' and poly is not None:
                    # 寻找面积最大的 pipe contour 作为主导巡线目标
                    area = cv2.contourArea(poly)
                    if area > max_pipe_area and area >= self._line_contour_min_area:
                        max_pipe_area = area
                        best_pipe_poly = poly

        # ── 管道状态数学提取及 Kalman 滤波 (迁移自仿真) ──
        height, width = cv_img.shape[:2]
        if (camera_name.startswith('front')
                and self.pub_gate_evidence.get_subscription_count() > 0):
            names = self._model.names
            gate_items = [{
                'class': class_name(names, d.class_id),
                'conf': float(d.confidence),
                'bbox': [d.bbox_x1/width, d.bbox_y1/height,
                         d.bbox_x2/width, d.bbox_y2/height],
            } for d in det_array.detections]
            evidence = image_gate_evidence(cv_img, gate_items)
            self.pub_gate_evidence.publish(String(data=json.dumps({
                'camera': camera_name,
                'stamp': header.stamp.sec + header.stamp.nanosec*1e-9,
                'evidence': evidence})))
        
        if best_pipe_poly is not None:
            # 1. 轮廓重心矩 (moments)
            M = cv2.moments(best_pipe_poly)
            if M['m00'] > 0:
                measured_center = float(M['m10'] / M['m00'])
                cx, cy = int(measured_center), int(M['m01'] / M['m00'])
                debug_info['centroid'] = (cx, cy)
            else:
                measured_center = None

            # 2. 最小外接矩形 (minAreaRect)
            rect_center, rect_size, angle = cv2.minAreaRect(best_pipe_poly)
            rw, rh = rect_size
            debug_info['box_pts'] = cv2.boxPoints((rect_center, rect_size, angle)).astype(np.int32)
            
            measured_heading = None
            if max(rw, rh) > 2.0:
                if rh > rw:
                    long_deg = angle + 90.0
                else:
                    long_deg = angle
                measured_heading = long_deg - 90.0
                measured_heading = (measured_heading + 90.0) % 180.0 - 90.0

            # 3. 一维 Kalman 滤波
            filter_state = self._line_filters.get(camera_name)
            if filter_state is None or filter_state.image_width != width:
                filter_state = _LineFilterState(
                    width, self._line_filter_process_noise, self._line_filter_measurement_noise)
                self._line_filters[camera_name] = filter_state

            filtered_center = filter_state.kalman_center.predict()
            filtered_heading = filter_state.kalman_heading.predict()
            
            if measured_center is not None:
                filtered_center = filter_state.kalman_center.update(measured_center)
            if measured_heading is not None:
                filtered_heading = filter_state.kalman_heading.update(measured_heading)

            # 4. 生成 LineState
            line_state.detected = True
            line_state.center_error = float(np.clip((filtered_center - (width / 2.0)) / (width / 2.0), -1.0, 1.0))
            line_state.heading_error_deg = float(filtered_heading)
            line_state.area_ratio = float(max_pipe_area / (height * width))

        if self.pub_instance_geometry.get_subscription_count() > 0:
            self.pub_instance_geometry.publish(String(data=json.dumps({
                'camera': camera_name,
                'stamp': header.stamp.sec + header.stamp.nanosec*1e-9,
                'instances': debug_info.get('instances', [])})))
        return det_array, polygons, line_state, debug_info

    def _draw_boxes(
            self,
            cv_img,
            det_array: DetectionArray,
            polygons: list,
            line_state: LineState,
            debug_info: dict,
            cam_label: str = '',
            fps: float = 0.0):
        """混合绘制：检测框 + 分割掩码 + 类别置信度 + 左上角 HUD + 滤波巡线状态。"""
        annotated = cv_img.copy()
        height, width = cv_img.shape[:2]
        has_polygons = bool(polygons and any(p is not None for p in polygons))
        overlay = cv_img.copy() if has_polygons else None

        if has_polygons:
            for i, det in enumerate(det_array.detections):
                if i < len(polygons) and polygons[i] is not None:
                    name = class_name(self._model.names, det.class_id)
                    color = _class_color(det.class_id, name)
                    poly = polygons[i].astype(np.int32)
                    cv2.fillPoly(overlay, [poly], color)
            cv2.addWeighted(overlay, 0.32, annotated, 0.68, 0, annotated)

        font = cv2.FONT_HERSHEY_SIMPLEX
        label_scale = max(0.45, min(0.62, width / 1500.0))
        label_thick = 1 if label_scale < 0.55 else 2

        for i, det in enumerate(det_array.detections):
            x1 = max(0, min(width - 1, int(det.bbox_x1)))
            y1 = max(0, min(height - 1, int(det.bbox_y1)))
            x2 = max(0, min(width - 1, int(det.bbox_x2)))
            y2 = max(0, min(height - 1, int(det.bbox_y2)))
            name = class_name(self._model.names, det.class_id)
            color = _class_color(det.class_id, name)

            if polygons and i < len(polygons) and polygons[i] is not None:
                poly = polygons[i].astype(np.int32)
                cv2.polylines(annotated, [poly], isClosed=True, color=color, thickness=2)
            cv2.rectangle(annotated, (x1, y1), (x2, y2), color, 2)

            label = f'{name} {det.confidence:.2f}'
            (tw, th), baseline = cv2.getTextSize(label, font, label_scale, label_thick)
            pad = 4
            tx = min(max(0, x1), max(0, width - tw - pad * 2 - 1))
            ty_top = y1 - th - baseline - pad * 2
            if ty_top < 0:
                ty_top = min(height - th - baseline - pad * 2 - 1, y1)
            cv2.rectangle(
                annotated,
                (tx, ty_top),
                (tx + tw + pad * 2, ty_top + th + baseline + pad * 2),
                color,
                -1,
            )
            lum = 0.114 * color[0] + 0.587 * color[1] + 0.299 * color[2]
            text_color = (15, 15, 15) if lum > 150 else (255, 255, 255)
            cv2.putText(
                annotated, label, (tx + pad, ty_top + th + pad),
                font, label_scale, text_color, label_thick, cv2.LINE_AA)

        # 中线参考
        cv2.line(annotated, (width // 2, 0), (width // 2, height), (220, 220, 220), 1)

        # 左上角 HUD 叠字：权重名、推理尺寸、置信度阈值、FPS、检测框数
        det_count = len(det_array.detections)
        hud_lines = [
            (
                f'model={self._model_name} | imgsz={self._imgsz} | conf={self._confidence:.2f}',
                (235, 245, 255),
            ),
            (
                f'{cam_label or "cam"} | FPS={fps:.1f} | dets={det_count}',
                (110, 245, 175) if det_count > 0 else (180, 200, 220),
            ),
        ]

        # ── 绘制巡线状态 (仅当模型包含 pipe 类时) ──
        names = getattr(self._model, 'names', None) or {}
        if 'pipe' in (names.values() if isinstance(names, dict) else names):
            if line_state.detected:
                if 'box_pts' in debug_info:
                    cv2.polylines(annotated, [debug_info['box_pts']], isClosed=True, color=(255, 128, 0), thickness=2)
                if 'centroid' in debug_info:
                    cv2.circle(annotated, debug_info['centroid'], 7, (0, 0, 255), -1)

                center_x = int((0.5 + 0.5 * line_state.center_error) * width)
                draw_y = debug_info.get('centroid', (0, height // 2))[1]
                angle = math.radians(line_state.heading_error_deg)
                half_length = height // 4
                dx = int(math.sin(angle) * half_length)
                dy = int(math.cos(angle) * half_length)
                cv2.line(annotated, (center_x - dx, draw_y + dy), (center_x + dx, draw_y - dy), (0, 0, 255), 3)

                line_text = (
                    f'pipe center={line_state.center_error:+.3f} '
                    f'heading={line_state.heading_error_deg:+.1f}deg '
                    f'area={line_state.area_ratio:.4f}')
            else:
                line_text = 'pipe not detected'
            hud_lines.append((line_text, (0, 255, 255)))

        _draw_hud_panel(annotated, hud_lines, origin=(10, 10))
        return annotated

    def _save_frame(self, img, channel: str):
        """按帧率上限把整幅拼接原图写入数据集目录。

        调用方传入的是**未切分、未去畸变**的 cv_img，文件名形如
        ``front_20260913153000123.jpg`` / ``down_...jpg``（不再区分 left/right；
        需要单目图时在训练前的预处理里按 ``mid = width // 2`` 切分）。
        每个 channel 每秒最多 5 帧。
        显式指定 JPEG q95 —— 与 OpenCV 的隐式默认值一致，避免依赖版本默认。
        """
        now_s = int(time.time())
        count = self._dataset_count_s.get(channel, 0)
        last_s = self._dataset_last_s.get(channel, 0)

        if now_s != last_s:
            self._dataset_count_s[channel] = 0
            self._dataset_last_s[channel] = now_s
            count = 0

        if count >= 5:
            return

        self._dataset_count_s[channel] = count + 1
        ts = time.strftime('%Y%m%d%H%M%S') + f'{time.time() % 1:.6f}'[2:5]
        fname = os.path.join(self._dataset_dir, f'{channel}_{ts}.jpg')
        if not cv2.imwrite(fname, img, [cv2.IMWRITE_JPEG_QUALITY, 95]):
            # cv2.imwrite 失败不抛异常（磁盘满、只读挂载），只报一次避免刷屏
            if not self._dataset_write_failed:
                self._dataset_write_failed = True
                self.get_logger().error(
                    f'Failed to write dataset frame {fname} (disk full or '
                    f'unwritable?); further write failures will not be logged')

    def _publish_optical_flow_if_needed(self, camera: str, header: Header, bgr_img):
        """Publish fast 320x240 phase-correlation optical flow rate when subscribed."""
        pub = self.pub_flow.get(camera)
        if pub is None or pub.get_subscription_count() <= 0:
            self._flow_prev.pop(camera, None)
            return
        t_sec = header.stamp.sec + header.stamp.nanosec * 1e-9
        if t_sec <= 0.0:
            return
        gray = cv2.cvtColor(bgr_img, cv2.COLOR_BGR2GRAY)
        small = cv2.resize(gray, (320, 240), interpolation=cv2.INTER_AREA).astype(np.float32)
        prev = self._flow_prev.get(camera)
        self._flow_prev[camera] = (t_sec, small)
        if prev is None:
            return
        prev_t, prev_img = prev
        dt = t_sec - prev_t
        if dt <= 1e-3 or dt > 1.0:
            return
        (dx, dy), response = cv2.phaseCorrelate(prev_img, small, self._flow_hann)
        # Scale displacement back to full left-eye pixel units per second.
        # Stamp at interval midpoint 0.5*(prev_t + t_sec): phaseCorrelate measures
        # the average velocity across [prev_t, t_sec], NOT the instantaneous velocity
        # at t_sec (using t_sec introduces a systematic -dt/2 bias in time-sync NCC).
        mid_t = 0.5 * (prev_t + t_sec)
        mid_sec = int(math.floor(mid_t))
        mid_nsec = int(round((mid_t - mid_sec) * 1e9))
        if mid_nsec >= 1_000_000_000:
            mid_sec += 1
            mid_nsec -= 1_000_000_000
        scale_x = float(bgr_img.shape[1]) / 320.0
        scale_y = float(bgr_img.shape[0]) / 240.0
        msg = Vector3Stamped()
        msg.header.frame_id = header.frame_id
        msg.header.stamp.sec = mid_sec
        msg.header.stamp.nanosec = mid_nsec
        msg.vector.x = float(dx * scale_x / dt)
        msg.vector.y = float(dy * scale_y / dt)
        msg.vector.z = float(response)
        pub.publish(msg)

    def _capture_camera_loop(self, cap, camera: str):
        read_failures = 0
        while not self._capture_stop.is_set():
            ret, frame = cap.read()
            capture_stamp = self.get_clock().now().to_msg()
            if not ret:
                read_failures = min(read_failures + 1, 6)
                time.sleep(min(0.5, 0.01 * (2 ** read_failures)))
                continue
            read_failures = 0

            normalized = self._normalize_frame(frame)
            if normalized is None:
                self.get_logger().warn(f'Invalid frame received from {camera} camera')
                continue

            # Raw video is updated at capture rate, independently of YOLO speed.
            self._update_stream_frame(camera, normalized)
            with self._stream_lock:
                self._stream_frame_count[camera] += 1
                frame_count = self._stream_frame_count[camera]

            if not self._capture_frame_logged[camera]:
                self._capture_frame_logged[camera] = True
                h, w = normalized.shape[:2]
                self.get_logger().info(
                    f'{camera} camera frame received: shape={normalized.shape}, '
                    f'stream_frames={frame_count}')

                # CAP_PROP_FRAME_WIDTH/HEIGHT 只是请求值，驱动可能给出别的尺寸。
                # 回读实际尺寸并与常量比对，避免静默偏差。
                requested = (FRONT_CAPTURE_RESOLUTION if camera == 'front'
                             else DOWN_CAPTURE_RESOLUTION)
                actual = (w, h)
                if actual != requested:
                    self.get_logger().warn(
                        f'{camera} camera capture resolution mismatch: '
                        f'requested {requested[0]}x{requested[1]}, '
                        f'actual {actual[0]}x{actual[1]}. '
                        f'Update {camera.upper()}_CAPTURE_RESOLUTION and check '
                        f'that position.py per-eye geometry (cx/cy/fx) matches.')
                if w % 2 != 0:
                    self.get_logger().warn(
                        f'{camera} frame width {w} is odd, the L/R split at '
                        f'width//2 will drop one column')

            self._submit_frame(
                normalized,
                camera,
                capture_stamp,
                raw_streamed=True,
            )


def main(args=None):
    rclpy.init(args=args)
    node = VisionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # ExternalShutdownException: the signal handler already shut the context
        # down (Ctrl-C / SIGTERM via ros2 launch) — not an error.
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
