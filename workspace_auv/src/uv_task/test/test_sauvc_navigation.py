"""SAUVC 2027 导航子任务单元测试：前视三角测距、躲避橙色障碍杆与找门穿门。"""

from __future__ import annotations

import json
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from uv_msgs.action import BasicMotion
from uv_msgs.msg import Detection, DetectionArray
from uv_task.gate_passer import GatePasser
from uv_task.orange_flare_avoider import OrangeFlareAvoider
from uv_task.stereo_alignment import rotation, triangulate_front


# --------------------------------------------------------------------------- #
# 辅助：像素投影与轻量假节点
# --------------------------------------------------------------------------- #
def _project_front(point_world, pose, side: float, *, size=(1280, 960), hfov_deg=57.19):
    """按 docs/frames/extrinsics_reference.md 前视外参把世界 3D 点投影到像素。"""
    width, height = size
    fx = width / (2.0 * math.tan(math.radians(hfov_deg) / 2.0))
    R = rotation(pose)
    # 机体系下相对相机的向量：body = [fwd, right, down]
    body = R.T @ (np.asarray(point_world, dtype=float) - np.asarray(pose[:3], dtype=float))
    cam_body = body - np.array([0.23, side, 0.076])
    assert cam_body[0] > 0, 'point must be in front of camera'
    u = width / 2.0 + fx * (cam_body[1] / cam_body[0])
    v = height / 2.0 + fx * (cam_body[2] / cam_body[0])
    return (float(u), float(v))


def _make_det(class_id: int, px: float, py: float, conf: float = 0.9,
              w: float = 40.0, h: float = 200.0) -> Detection:
    d = Detection()
    d.class_id = int(class_id)
    d.confidence = float(conf)
    d.pixel_x = float(px)
    d.pixel_y = float(py)
    d.bbox_x1 = float(px - w / 2.0)
    d.bbox_y1 = float(py - h / 2.0)
    d.bbox_x2 = float(px + w / 2.0)
    d.bbox_y2 = float(py + h / 2.0)
    return d


def _make_array(detections, stamp_sec: float = 1.0) -> DetectionArray:
    arr = DetectionArray()
    arr.header.stamp.sec = int(stamp_sec)
    arr.header.stamp.nanosec = int((stamp_sec - int(stamp_sec)) * 1e9)
    arr.detections = list(detections)
    return arr


class _FakeLogger:
    def info(self, *_args, **_kwargs):
        pass

    def warn(self, *_args, **_kwargs):
        pass

    def warning(self, *_args, **_kwargs):
        pass

    def error(self, *_args, **_kwargs):
        pass

    def debug(self, *_args, **_kwargs):
        pass


class _FakeTaskRunner:
    """轻量伪 TaskRunnerNode，无 ROS 执行器也能精确验证所有控制指令。"""

    def __init__(self, x=0.0, y=0.0, z=1.2, yaw=0.0):
        self._cmd_x = float(x)
        self._cmd_y = float(y)
        self._cmd_z = float(z)
        self._cmd_yaw = float(yaw)
        self._robot_pose = (float(x), float(y), float(z), 0.0, 0.0, float(yaw))
        self.stopped = False
        self.subs = {}
        self.destroyed_subs = []
        self.goals = []
        self.on_goal = None
        self._logger = _FakeLogger()

    def get_logger(self):
        return self._logger

    def create_subscription(self, msg_type, topic, cb, qos):
        sub = SimpleNamespace(msg_type=msg_type, topic=topic, cb=cb, qos=qos)
        self.subs[topic] = sub
        return sub

    def destroy_subscription(self, sub):
        self.destroyed_subs.append(sub.topic)
        self.subs.pop(sub.topic, None)

    def _lookup_pose(self, _stamp_sec: float):
        return self._robot_pose

    def _send_action_goal(self, cmd_type, target, axes='', timeout=60.0,
                          quiet=False, duration=0.0, update_only=False):
        rec = {
            'cmd_type': cmd_type,
            'target': list(target),
            'axes': axes,
            'timeout': timeout,
            'update_only': update_only,
        }
        self.goals.append(rec)
        if self.on_goal is not None:
            return self.on_goal(rec)
        # 默认模拟立即到达目标
        if cmd_type in (BasicMotion.Goal.SET, BasicMotion.Goal.WMOVE):
            px, py, pz, pr, pp, pyaw = self._robot_pose
            ax = axes or 'xyzrz'
            if 'x' in ax:
                px = float(target[0])
            if 'y' in ax:
                py = float(target[1])
            if 'z' in ax.replace('rz', ''):
                pz = float(target[2])
            if 'rz' in ax:
                pyaw = float(target[3])
            self._robot_pose = (px, py, pz, pr, pp, pyaw)
        elif cmd_type == BasicMotion.Goal.BMOVE:
            px, py, pz, pr, pp, pyaw = self._robot_pose
            rad = math.radians(pyaw)
            dx, dy, dz, dyaw = target
            px += math.cos(rad) * dx - math.sin(rad) * dy
            py += math.sin(rad) * dx + math.cos(rad) * dy
            pz += dz
            pyaw += dyaw
            self._robot_pose = (px, py, pz, pr, pp, pyaw)
        return True, ''


class _FakeClock:
    def __init__(self):
        self.t = 0.0

    def now(self) -> float:
        return self.t

    def sleep(self, dt: float) -> None:
        self.t += max(0.0, float(dt))


# --------------------------------------------------------------------------- #
# 1. 前视双目三角测距
# --------------------------------------------------------------------------- #
def test_triangulate_front_recovers_3d_point_with_attitude():
    target = np.array([15.4, -1.35, 1.25])
    left_pose = (11.0, -0.5, 1.2, 4.0, -2.5, 12.0)
    right_pose = (11.01, -0.49, 1.2, 4.0, -2.5, 12.0)
    px_l = _project_front(target, left_pose, -0.05)
    px_r = _project_front(target, right_pose, +0.05)

    est = triangulate_front(px_l, px_r, left_pose, right_pose)
    assert est == pytest.approx(tuple(target), abs=1e-4)


def test_triangulate_front_rejects_parallel_and_out_of_range():
    pose = (0.0, 0.0, 1.2, 0.0, 0.0, 0.0)
    # 零视差（平行射线）必须返回 None
    assert triangulate_front((640.0, 480.0), (640.0, 480.0), pose, pose) is None
    # 超出 max_distance 必须返回 None
    far_target = np.array([25.0, 0.0, 1.2])
    px_l = _project_front(far_target, pose, -0.05)
    px_r = _project_front(far_target, pose, +0.05)
    assert triangulate_front(px_l, px_r, pose, pose, max_distance=20.0) is None
    assert triangulate_front(px_l, px_r, pose, pose, max_distance=30.0) == pytest.approx(
        tuple(far_target), abs=1e-3
    )


# --------------------------------------------------------------------------- #
# 2. 任务一：躲避橙色障碍杆 (OrangeFlareAvoider)
# --------------------------------------------------------------------------- #
def test_orange_flare_avoider_clear_path_resets_y_at_8m_and_reaches_13m():
    node = _FakeTaskRunner(x=0.0, y=0.5, z=1.2, yaw=0.0)
    clk = _FakeClock()
    avoider = OrangeFlareAvoider(node, {}, clock=clk.now, sleep=clk.sleep)
    try:
        assert avoider.execute() is True
    finally:
        avoider.destroy()

    assert set(node.destroyed_subs) == {
        '/perception/detection/front_left',
        '/perception/detection/front_right',
    }
    assert node._cmd_x == pytest.approx(13.0)
    assert node._cmd_y == pytest.approx(0.0)
    assert node._cmd_z == pytest.approx(1.2)
    assert node._cmd_yaw == pytest.approx(0.0)

    # 确认阶段 2 (8m 调 y=0) 与阶段 3 (走到 13m) 顺序发出
    wmoves = [g for g in node.goals if g['cmd_type'] == BasicMotion.Goal.WMOVE]
    assert len(wmoves) == 2
    assert wmoves[0]['target'][:2] == pytest.approx([8.0, 0.0])
    assert wmoves[1]['target'][:2] == pytest.approx([13.0, 0.0])


def test_orange_flare_avoider_strafes_left_when_flare_seen_and_respects_json_params():
    node = _FakeTaskRunner(x=0.0, y=0.0, z=1.2, yaw=0.0)
    clk = _FakeClock()
    params = {
        'orange_flare_class_id': 6,
        'reset_y_x': 8.0,
        'reset_y': 0.75,
        'target_x': 12.5,
        'forward_step': 0.5,
        'lateral_step': 0.4,
        'avoid_extra_left': 0.3,
        'clear_confirm_frames': 2,
    }
    avoider = OrangeFlareAvoider(node, params, clock=clk.now, sleep=clk.sleep)

    # 模拟：当 AUV 位于 x in [3.0, 7.0] 且 y > -1.0 时，前视看到橙色障碍杆
    def sim_step(rec):
        px, py, pz, pr, pp, pyaw = node._robot_pose
        if rec['cmd_type'] in (BasicMotion.Goal.SET, BasicMotion.Goal.WMOVE):
            px, py = float(rec['target'][0]), float(rec['target'][1])
            node._robot_pose = (px, py, pz, pr, pp, pyaw)
        dets = []
        if 3.0 <= px <= 7.0 and py > -1.0:
            dets.append(_make_det(6, 640.0, 480.0, conf=0.92))
        avoider._det_cb('front_left', _make_array(dets, clk.now()))
        return True, ''

    node.on_goal = sim_step
    try:
        assert avoider.execute() is True
    finally:
        avoider.destroy()

    # 避障期间必须向左横移（y < -1.0），且 x 在避障期间不得越过障碍区前冲
    set_goals = [g for g in node.goals if g['cmd_type'] == BasicMotion.Goal.SET]
    min_y_seen = min(g['target'][1] for g in set_goals)
    assert min_y_seen <= -1.2, f'应当向左横移避开橙杆并留安全余量，实际 min_y={min_y_seen}'
    assert all(g['update_only'] is True for g in set_goals)

    # 8m 处归位到 JSON 指定的 reset_y=0.75，随后走到 target_x=12.5
    wmoves = [g for g in node.goals if g['cmd_type'] == BasicMotion.Goal.WMOVE]
    assert wmoves[0]['target'][:2] == pytest.approx([8.0, 0.75])
    assert wmoves[1]['target'][:2] == pytest.approx([12.5, 0.75])
    assert node._cmd_x == pytest.approx(12.5)
    assert node._cmd_y == pytest.approx(0.75)


# --------------------------------------------------------------------------- #
# 3. 任务二：找门 + 60 次三角测距对准 Y + bmovex 穿门 (GatePasser)
# --------------------------------------------------------------------------- #
def test_gate_passer_sliding_window_filter_5_of_10():
    node = _FakeTaskRunner(x=13.0, y=0.0, z=1.2, yaw=0.0)
    clk = _FakeClock()
    passer = GatePasser(
        node, {'filter_window': 10, 'filter_min_hits': 5, 'require_both_posts': True},
        clock=clk.now, sleep=clk.sleep,
    )
    try:
        gate_frame = _make_array([
            _make_det(3, 500.0, 480.0, 0.9),  # gate_red_stick
            _make_det(2, 780.0, 480.0, 0.9),  # gate_green_stick
        ])
        empty_frame = _make_array([])
        single_post_frame = _make_array([_make_det(3, 500.0, 480.0, 0.9)])

        # 只有单根红柱不算识别到门
        for _ in range(10):
            passer._det_cb('front_left', single_post_frame)
        assert passer._is_gate_found() is False

        # 连续 10 帧里只有 4 次识别到门 -> 未通过滤波
        pattern_4 = [1, 0, 1, 0, 0, 1, 0, 0, 1, 0]
        passer._reset_filter()
        for hit in pattern_4:
            passer._det_cb('front_left', gate_frame if hit else empty_frame)
        assert passer._is_gate_found() is False

        # 再来 1 帧命中，但滑窗踢掉最旧的 1 帧（原为 1），仍是 4/10 -> 仍未通过
        passer._det_cb('front_left', gate_frame)
        assert passer._is_gate_found() is False

        # 再来 1 帧命中（踢掉 0），变成 5/10 -> 确认找到门！
        passer._det_cb('front_left', gate_frame)
        assert passer._is_gate_found() is True
    finally:
        passer.destroy()


def test_gate_passer_searches_left_right_aligns_60_times_y_only_and_passes_4m():
    node = _FakeTaskRunner(x=13.0, y=0.0, z=1.2, yaw=0.0)
    clk = _FakeClock()
    gate_center = np.array([16.5, 1.4, 1.25])
    red_post = gate_center + np.array([0.0, -0.75, 0.0])
    green_post = gate_center + np.array([0.0, +0.75, 0.0])

    passer = GatePasser(
        node,
        {
            'filter_window': 10,
            'filter_min_hits': 5,
            'initial_observe_s': 0.1,
            'yaw_scan_enabled': False,
            'search_sweep': 2.0,
            'align_observations': 60,
            'align_interval': 0.05,
            'align_ema_alpha': 0.25,
            'pass_distance': 4.0,
        },
        clock=clk.now,
        sleep=clk.sleep,
    )

    def publish_gate_if_visible():
        pose = node._robot_pose
        # 只有横移到 y >= 0.8 才在视野内看到门（强迫先向左、再向右找到门）
        if pose[1] >= 0.8:
            l_red = _project_front(red_post, pose, -0.05)
            r_red = _project_front(red_post, pose, +0.05)
            l_green = _project_front(green_post, pose, -0.05)
            r_green = _project_front(green_post, pose, +0.05)
            passer._det_cb(
                'front_left',
                _make_array([_make_det(3, *l_red), _make_det(2, *l_green)], clk.now()),
            )
            passer._det_cb(
                'front_right',
                _make_array([_make_det(3, *r_red), _make_det(2, *r_green)], clk.now()),
            )
        else:
            passer._det_cb('front_left', _make_array([], clk.now()))
            passer._det_cb('front_right', _make_array([], clk.now()))

    orig_sleep = clk.sleep

    def step_sleep(dt: float):
        orig_sleep(dt)
        publish_gate_if_visible()

    passer._sleep = step_sleep

    try:
        assert passer.execute() is True
    finally:
        passer.destroy()

    assert set(node.destroyed_subs) == {
        '/perception/detection/front_left',
        '/perception/detection/front_right',
    }

    set_goals = [g for g in node.goals if g['cmd_type'] == BasicMotion.Goal.SET]
    bmove_goals = [g for g in node.goals if g['cmd_type'] == BasicMotion.Goal.BMOVE]

    # 搜索阶段必须先向左（y < 0），再向右找到门（y > 0）
    assert any(g['target'][1] < -0.5 for g in set_goals)
    assert any(g['target'][1] > 0.8 for g in set_goals)

    # 所有搜索与对准 SET 都必须是非阻塞 wset，且只改 y、保持 z=1.2 和 yaw=0.0 不动
    assert all(g['update_only'] is True for g in set_goals)
    assert all(g['axes'] == 'y' for g in set_goals)
    assert all(g['target'][2] == pytest.approx(1.2) for g in set_goals)
    assert all(g['target'][3] == pytest.approx(0.0) for g in set_goals)

    # 最后一个对准 wset 的 y 应收敛到门中心 y=1.4
    assert set_goals[-1]['target'][1] == pytest.approx(1.4, abs=0.01)

    # 穿门阶段：执行一次 bmovex 4.0m
    assert len(bmove_goals) == 1
    assert bmove_goals[0]['axes'] == 'x'
    assert bmove_goals[0]['target'] == pytest.approx([4.0, 0.0, 0.0, 0.0])
    assert node._cmd_x == pytest.approx(17.0)
    assert node._cmd_y == pytest.approx(1.4, abs=0.01)
    assert node._cmd_z == pytest.approx(1.2)
    assert node._cmd_yaw == pytest.approx(0.0)


def test_gate_passer_single_class_mode_and_exact_observation_count():
    node = _FakeTaskRunner(x=10.0, y=0.0, z=1.1, yaw=0.0)
    clk = _FakeClock()
    gate_center = np.array([14.0, -0.6, 1.1])

    passer = GatePasser(
        node,
        {
            'gate_class_id': 9,
            'filter_window': 6,
            'filter_min_hits': 3,
            'align_observations': 60,
            'align_interval': 0.05,
            'align_ema_alpha': 1.0,
            'pass_distance': 4.5,
        },
        clock=clk.now,
        sleep=clk.sleep,
    )

    def feed_single_class():
        pose = node._robot_pose
        px_l = _project_front(gate_center, pose, -0.05)
        px_r = _project_front(gate_center, pose, +0.05)
        passer._det_cb('front_left', _make_array([_make_det(9, *px_l)], clk.now()))
        passer._det_cb('front_right', _make_array([_make_det(9, *px_r)], clk.now()))

    orig_sleep = clk.sleep

    def step_sleep(dt: float):
        orig_sleep(dt)
        feed_single_class()

    passer._sleep = step_sleep

    try:
        assert passer.execute() is True
    finally:
        passer.destroy()

    set_goals = [g for g in node.goals if g['cmd_type'] == BasicMotion.Goal.SET]
    # 原地观察 3 帧触发 3/6 滤波（0.15s，无横扫），随后精确执行 60 次 0.05s 对准（3.0s）
    assert len(set_goals) == 60
    assert 3.10 <= clk.now() <= 3.20
    assert all(g['target'][1] == pytest.approx(-0.6, abs=1e-3) for g in set_goals)
    bmove_goals = [g for g in node.goals if g['cmd_type'] == BasicMotion.Goal.BMOVE]
    assert len(bmove_goals) == 1
    assert bmove_goals[0]['target'] == pytest.approx([4.5, 0.0, 0.0, 0.0])


def test_gate_passer_aborts_on_prolonged_loss_without_blind_pass():
    node = _FakeTaskRunner(x=13.0, y=0.0, z=1.2, yaw=0.0)
    clk = _FakeClock()
    passer = GatePasser(
        node,
        {
            'gate_class_id': 9,
            'filter_window': 5,
            'filter_min_hits': 3,
            'align_observations': 60,
            'align_interval': 0.05,
            'align_max_missing_s': 0.5,
        },
        clock=clk.now,
        sleep=clk.sleep,
    )

    # 原地仅左眼持续看到门：能通过 3/5 搜寻滤波进入穿门函数，但因缺右眼无法三角测距
    orig_sleep = clk.sleep

    def step_sleep(dt: float):
        orig_sleep(dt)
        passer._det_cb('front_left', _make_array([_make_det(9, 640.0, 480.0)], clk.now()))

    passer._sleep = step_sleep
    try:
        assert passer.execute() is False
    finally:
        passer.destroy()

    # 确认确实走到了对准丢失超时（~0.15s 搜寻 + 0.5s 初次缺失 + 0.5s 后退扩视野重试），且未盲目穿门
    assert 0.60 <= clk.now() <= 1.30
    assert not any(
        g['cmd_type'] == BasicMotion.Goal.BMOVE and g['target'][0] > 0
        for g in node.goals
    )


# --------------------------------------------------------------------------- #
# 4. 配置文件与任务注册校验
# --------------------------------------------------------------------------- #
def test_sauvc_and_wuurc_config_files_are_valid_json_with_expected_params():
    cfg_dir = Path(__file__).resolve().parents[1] / 'config'
    sauvc = json.loads((cfg_dir / 'tasks.json').read_text(encoding='utf-8'))
    wuurc = json.loads((cfg_dir / 'tasks_wuurc.json').read_text(encoding='utf-8'))

    names = [t['name'] for t in sauvc['tasks']]
    assert 'avoid_orange_flare' in names
    assert 'pass_gate' in names
    assert names.index('avoid_orange_flare') < names.index('pass_gate')

    flare_params = next(t['params'] for t in sauvc['tasks'] if t['name'] == 'avoid_orange_flare')
    assert flare_params['reset_y_x'] == 7.5
    assert flare_params['reset_y'] == 0.0
    assert flare_params['target_x'] == 8.0

    gate_params = next(t['params'] for t in sauvc['tasks'] if t['name'] == 'pass_gate')
    assert gate_params['yaw_scan_enabled'] is True
    assert gate_params['yaw_scan_angle_deg'] == 45.0
    assert gate_params['gate_half_width'] == 0.75
    assert gate_params['allow_single_pole_align'] is True
    assert gate_params['filter_window'] == 10
    assert gate_params['filter_min_hits'] == 5
    assert gate_params['align_observations'] == 60
    assert gate_params['align_interval'] == 0.05
    assert gate_params['pass_distance'] == 4.5

    assert len(wuurc['tasks']) > 0


def test_gate_passer_yaw_scan_spots_gate_left_and_sweeps_directly():
    node = _FakeTaskRunner(x=8.5, y=0.0, z=1.2, yaw=0.0)
    clk = _FakeClock()
    gate_center = np.array([11.2, -5.0, 1.2])
    red_post = gate_center + np.array([0.0, -0.75, 0.0])
    green_post = gate_center + np.array([0.0, +0.75, 0.0])

    passer = GatePasser(
        node,
        {
            'filter_window': 10,
            'filter_min_hits': 5,
            'initial_observe_s': 0.05,
            'yaw_scan_enabled': True,
            'yaw_scan_angle_deg': 45.0,
            'yaw_scan_hold_s': 0.25,
            'yaw_scan_min_hits': 2,
            'search_min_y': -8.0,
            'search_max_y': 8.0,
            'align_observations': 20,
            'align_interval': 0.05,
            'pass_distance': 4.0,
        },
        clock=clk.now,
        sleep=clk.sleep,
    )

    orig_sleep = clk.sleep

    def step_sleep(dt: float):
        orig_sleep(dt)
        pose = node._robot_pose
        # When looking left (yaw <= -30°), spot green post on left
        if pose[5] <= -30.0:
            passer._det_cb('front_left', _make_array([_make_det(2, 500.0, 480.0)], clk.now()))
            passer._det_cb('front_right', _make_array([], clk.now()))
        elif pose[1] <= -4.2 and abs(pose[5]) < 5.0:
            l_red = _project_front(red_post, pose, -0.05)
            r_red = _project_front(red_post, pose, +0.05)
            l_green = _project_front(green_post, pose, -0.05)
            r_green = _project_front(green_post, pose, +0.05)
            passer._det_cb('front_left', _make_array([_make_det(3, *l_red), _make_det(2, *l_green)], clk.now()))
            passer._det_cb('front_right', _make_array([_make_det(3, *r_red), _make_det(2, *r_green)], clk.now()))
        else:
            passer._det_cb('front_left', _make_array([], clk.now()))
            passer._det_cb('front_right', _make_array([], clk.now()))

    passer._sleep = step_sleep
    try:
        assert passer.execute() is True
    finally:
        passer.destroy()

    yaw_goals = [g for g in node.goals if g['axes'] == 'rz']
    assert any(g['target'][3] == pytest.approx(-45.0) for g in yaw_goals)
    assert yaw_goals[-1]['target'][3] == pytest.approx(0.0)
    # Never wasted time sweeping right (y > 0) after spotting gate on the left
    y_goals = [g for g in node.goals if g['axes'] == 'y']
    assert all(g['target'][1] <= 0.01 for g in y_goals)
    assert any(g['target'][1] < -4.5 for g in y_goals)


def test_drum_approacher_spots_blue_drum_aligns_60_yaw_lifts_and_arrives():
    from uv_task.drum_approacher import DrumApproacher

    node = _FakeTaskRunner(x=12.5, y=-5.0, z=1.2, yaw=0.0)
    clk = _FakeClock()
    # Real blue drum slightly offset from preset (21.7, -10.0) -> (21.0, -9.2)
    drum_pos = np.array([21.0, -9.2, 1.85])

    approacher = DrumApproacher(
        node,
        {
            'drum_class_id': 0,
            'target_x': 21.7,
            'target_y': -10.0,
            'search_depth': 1.45,
            'lift_depth': 1.20,
            'lift_before_dist': 2.0,
            'filter_window': 6,
            'filter_min_hits': 3,
            'align_observations': 60,
            'align_interval': 0.05,
            'align_ema_alpha': 0.3,
        },
        clock=clk.now,
        sleep=clk.sleep,
    )

    orig_sleep = clk.sleep

    def step_sleep(dt: float):
        orig_sleep(dt)
        pose = node._robot_pose
        # Once within 7m of drum, front stereo cameras spot the blue drum
        if math.hypot(drum_pos[0] - pose[0], drum_pos[1] - pose[1]) <= 7.0:
            l_px = _project_front(drum_pos, pose, -0.05)
            r_px = _project_front(drum_pos, pose, +0.05)
            approacher._det_cb('front_left', _make_array([_make_det(0, *l_px)], clk.now()))
            approacher._det_cb('front_right', _make_array([_make_det(0, *r_px)], clk.now()))
        else:
            approacher._det_cb('front_left', _make_array([], clk.now()))
            approacher._det_cb('front_right', _make_array([], clk.now()))

    approacher._sleep = step_sleep
    try:
        assert approacher.execute() is True
    finally:
        approacher.destroy()

    align_yaw_goals = [
        g for g in node.goals
        if g['cmd_type'] == BasicMotion.Goal.SET and g['axes'] == 'rz' and g['update_only']
    ]
    assert len(align_yaw_goals) == 60
    # Must lift to lift_depth=1.20 BEFORE the final WMOVE over the drum
    z_goals = [g for g in node.goals if g['axes'] == 'z']
    assert z_goals[0]['target'][2] == pytest.approx(1.45)
    assert z_goals[-1]['target'][2] == pytest.approx(1.20)
    wmove = [g for g in node.goals if g['cmd_type'] == BasicMotion.Goal.WMOVE][-1]
    assert wmove['target'][2] == pytest.approx(1.20)
    assert math.hypot(wmove['target'][0] - drum_pos[0], wmove['target'][1] - drum_pos[1]) < 0.35


def test_drum_approacher_blind_fallback_lifts_before_preset_and_arrives():
    from uv_task.drum_approacher import DrumApproacher

    node = _FakeTaskRunner(x=12.5, y=-5.0, z=1.2, yaw=0.0)
    clk = _FakeClock()

    approacher = DrumApproacher(
        node,
        {
            'target_x': 21.7,
            'target_y': -10.0,
            'search_depth': 1.45,
            'lift_depth': 1.20,
            'lift_before_dist': 2.0,
        },
        clock=clk.now,
        sleep=clk.sleep,
    )
    try:
        assert approacher.execute() is True
    finally:
        approacher.destroy()

    # Check depth lifted to 1.20 while still ~2m away from (21.7, -10.0)
    z_goals = [g for g in node.goals if g['axes'] == 'z']
    assert z_goals[0]['target'][2] == pytest.approx(1.45)
    lift_goal = z_goals[-1]
    assert lift_goal['target'][2] == pytest.approx(1.20)
    dist_at_lift = math.hypot(21.7 - lift_goal['target'][0], -10.0 - lift_goal['target'][1])
    assert 1.5 <= dist_at_lift <= 2.3
    # Final WMOVE reaches exact preset at lift_depth
    wmove = [g for g in node.goals if g['cmd_type'] == BasicMotion.Goal.WMOVE][-1]
    assert wmove['target'][0] == pytest.approx(21.7)
    assert wmove['target'][1] == pytest.approx(-10.0)
    assert wmove['target'][2] == pytest.approx(1.20)


def test_drum_approacher_rejects_far_field_stereo_near_outlier():
    """Regression test: bogus 0.9m stereo outlier at 10.8m away must NOT trigger premature stop."""
    from uv_task.drum_approacher import DrumApproacher

    node = _FakeTaskRunner(x=12.4, y=-4.5, z=1.2, yaw=0.0)
    clk = _FakeClock()
    drum_pos = np.array([21.5, -9.8, 1.85])

    approacher = DrumApproacher(
        node,
        {
            'drum_class_id': 0,
            'target_x': 21.7,
            'target_y': -10.0,
            'search_depth': 1.45,
            'lift_depth': 1.20,
            'lift_before_dist': 2.0,
            'align_trigger_dist': 4.5,
            'max_drum_offset_from_preset': 4.0,
            'filter_window': 6,
            'filter_min_hits': 3,
            'align_observations': 20,
            'align_interval': 0.05,
        },
        clock=clk.now,
        sleep=clk.sleep,
    )

    orig_sleep = clk.sleep
    tick_i = [0]

    def step_sleep(dt: float):
        orig_sleep(dt)
        tick_i[0] += 1
        pose = node._robot_pose
        dist = math.hypot(drum_pos[0] - pose[0], drum_pos[1] - pose[1])
        # While far away (>6m), inject a bogus 0.9m stereo point right in front of the AUV!
        if dist > 6.0 and tick_i[0] in (4, 5, 6):
            rad = math.radians(pose[5])
            bogus = np.array([pose[0] + 0.9 * math.cos(rad), pose[1] + 0.9 * math.sin(rad), 1.45])
            l_px = _project_front(bogus, pose, -0.05)
            r_px = _project_front(bogus, pose, +0.05)
        else:
            l_px = _project_front(drum_pos, pose, -0.05)
            r_px = _project_front(drum_pos, pose, +0.05)
        approacher._det_cb('front_left', _make_array([_make_det(0, *l_px)], clk.now()))
        approacher._det_cb('front_right', _make_array([_make_det(0, *r_px)], clk.now()))

    approacher._sleep = step_sleep
    try:
        assert approacher.execute() is True
    finally:
        approacher.destroy()

    wmove = [g for g in node.goals if g['cmd_type'] == BasicMotion.Goal.WMOVE][-1]
    assert math.hypot(wmove['target'][0] - drum_pos[0], wmove['target'][1] - drum_pos[1]) < 0.35


def test_gate_passer_single_pole_center_inference():
    """Seeing only red pole (left) or only green pole (right) infers gate center via gate_half_width."""
    node = _FakeTaskRunner(x=7.5, y=-5.0, z=1.2, yaw=0.0)
    clk = _FakeClock()
    passer = GatePasser(
        node,
        {
            'gate_class_id': -1,
            'gate_red_class_id': 3,
            'gate_green_class_id': 2,
            'gate_half_width': 0.75,
            'red_pole_on_left': True,
            'allow_single_pole_align': True,
        },
        clock=clk.now,
        sleep=clk.sleep,
    )
    try:
        pose = node._robot_pose
        # True gate center at (11.2, -5.0, 1.2) -> red at y=-5.75, green at y=-4.25
        red_pt = np.array([11.2, -5.75, 1.2])
        green_pt = np.array([11.2, -4.25, 1.2])

        # Only red pole visible in both eyes -> inferred center y = -5.75 + 0.75 = -5.00
        l_red = _project_front(red_pt, pose, -0.05)
        r_red = _project_front(red_pt, pose, +0.05)
        passer._det_cb('front_left', _make_array([_make_det(3, *l_red)], clk.now()))
        passer._det_cb('front_right', _make_array([_make_det(3, *r_red)], clk.now()))
        c_red = passer._triangulate_gate_center()
        assert c_red is not None
        assert c_red[1] == pytest.approx(-5.0, abs=0.02)

        # Only green pole visible in both eyes -> inferred center y = -4.25 - 0.75 = -5.00
        l_grn = _project_front(green_pt, pose, -0.05)
        r_grn = _project_front(green_pt, pose, +0.05)
        passer._det_cb('front_left', _make_array([_make_det(2, *l_grn)], clk.now()))
        passer._det_cb('front_right', _make_array([_make_det(2, *r_grn)], clk.now()))
        c_grn = passer._triangulate_gate_center()
        assert c_grn is not None
        assert c_grn[1] == pytest.approx(-5.0, abs=0.02)
    finally:
        passer.destroy()


def test_flare_bumper_aligns_bumps_and_retreats():
    """FlareBumper spots red_stick (class 5), aligns 30x yaw, bumps past it, and retreats."""
    from uv_task.flare_bumper import FlareBumper

    node = _FakeTaskRunner(x=21.7, y=-10.0, z=0.90, yaw=0.0)
    clk = _FakeClock()
    # True red flare slightly offset from preset (16.7, 4.0) -> (17.1, 3.6, 1.55)
    flare_pos = np.array([17.1, 3.6, 1.55])

    bumper = FlareBumper(
        node,
        {
            'flare_color': 'red',
            'target_x': 16.7,
            'target_y': 4.0,
            'bump_depth': 1.45,
            'align_trigger_dist': 4.5,
            'align_pre_settle_s': 0.2,
            'align_observations': 30,
            'align_interval': 0.05,
            'bump_overshoot': 0.45,
            'retreat_distance': 1.2,
            'spiral_fallback_enabled': False,
        },
        clock=clk.now,
        sleep=clk.sleep,
    )

    orig_sleep = clk.sleep

    def step_sleep(dt: float):
        orig_sleep(dt)
        pose = node._robot_pose
        dist = math.hypot(flare_pos[0] - pose[0], flare_pos[1] - pose[1])
        if 0.6 <= dist <= 7.0:
            l_px = _project_front(flare_pos, pose, -0.05)
            r_px = _project_front(flare_pos, pose, +0.05)
            bumper._det_cb('front_left', _make_array([_make_det(5, *l_px)], clk.now()))
            bumper._det_cb('front_right', _make_array([_make_det(5, *r_px)], clk.now()))
        else:
            bumper._det_cb('front_left', _make_array([], clk.now()))
            bumper._det_cb('front_right', _make_array([], clk.now()))

    bumper._sleep = step_sleep
    try:
        assert bumper.execute() is True
    finally:
        bumper.destroy()

    align_goals = [
        g for g in node.goals
        if g['cmd_type'] == BasicMotion.Goal.SET and g['axes'] == 'rz' and g['update_only']
    ]
    assert len(align_goals) == 30
    # Forward bump reaches past the flare, then BMOVE retreats -1.2m
    bmove_goals = [g for g in node.goals if g['cmd_type'] == BasicMotion.Goal.BMOVE]
    assert len(bmove_goals) == 1
    assert bmove_goals[0]['target'][0] == pytest.approx(-1.2)
    # Safe transit depth 1.15m first, then dives to bump_depth 1.45m before align/bump
    z_goals = [g for g in node.goals if g['axes'] == 'z']
    assert z_goals[0]['target'][2] == pytest.approx(1.15)
    assert z_goals[-1]['target'][2] == pytest.approx(1.45)


def test_surfacing_zone_travels_settles_and_surfaces():
    from uv_task.surfacing_zone import SurfacingZone

    node = _FakeTaskRunner(x=13.7, y=12.0, z=1.45, yaw=90.0)
    clk = _FakeClock()
    surf = SurfacingZone(
        node,
        {
            'target_x': 6.2,
            'target_y': -21.0,
            'transit_depth': 1.20,
            'surface_depth': 0.05,
            'pre_surface_settle_s': 0.5,
            'surface_hold_s': 1.0,
        },
        clock=clk.now,
        sleep=clk.sleep,
    )
    try:
        assert surf.execute() is True
    finally:
        surf.destroy()

    wtravels = [g for g in node.goals if g['cmd_type'] == BasicMotion.Goal.WTRAVEL]
    assert len(wtravels) == 1
    assert wtravels[0]['target'][:3] == pytest.approx([6.2, -21.0, 1.20])
    z_goals = [g for g in node.goals if g['cmd_type'] == BasicMotion.Goal.SET and g['axes'] == 'z']
    assert z_goals[0]['target'][2] == pytest.approx(1.20)
    assert z_goals[-1]['target'][2] == pytest.approx(0.05)


def test_drum_approacher_position_override_allows_large_prior_error():
    """High-confidence /perception/objects overrides max_drum_offset_from_preset (e.g. 4.5m)."""
    from uv_msgs.msg import ObjectPosition, ObjectPositionArray
    from uv_task.drum_approacher import DrumApproacher

    node = _FakeTaskRunner(x=10.0, y=0.0, z=1.2, yaw=0.0)
    clk = _FakeClock()
    # True drum is 4.5m off from preset (21.5, 0.0) -> (17.0, 0.0)
    drum_pos = np.array([17.0, 0.0, 1.80])

    approacher = DrumApproacher(
        node,
        {
            'drum_class_id': 0,
            'target_x': 21.5,
            'target_y': 0.0,
            'search_depth': 1.45,
            'lift_depth': 1.20,
            'lift_before_dist': 2.0,
            'align_trigger_dist': 4.5,
            'max_drum_offset_from_preset': 4.0,
            'position_override_enabled': True,
            'position_override_min_quality': 0.45,
            'position_override_min_obs': 6,
            'position_override_max_offset': 8.0,
            'position_override_agree_radius': 1.5,
            'filter_window': 6,
            'filter_min_hits': 3,
            'align_observations': 15,
            'align_interval': 0.05,
        },
        clock=clk.now,
        sleep=clk.sleep,
    )

    # Without /perception/objects, 4.5m offset is rejected
    assert approacher._is_valid_drum_3d((17.0, 0.0, 1.80), 13.0, 0.0) is False

    # Low-quality object must NOT override
    low_arr = ObjectPositionArray()
    low_obj = ObjectPosition()
    low_obj.class_id = 0
    low_obj.world_x, low_obj.world_y, low_obj.world_z = 17.05, -0.05, 1.80
    low_obj.localization_quality = 0.25
    low_obj.num_observations = 10
    low_arr.objects = [low_obj]
    approacher._obj_cb(low_arr)
    assert approacher._is_valid_drum_3d((17.0, 0.0, 1.80), 13.0, 0.0) is False

    # High-confidence object DOES override for agreeing stereo point, still rejects far outlier
    hi_arr = ObjectPositionArray()
    hi_obj = ObjectPosition()
    hi_obj.class_id = 0
    hi_obj.world_x, hi_obj.world_y, hi_obj.world_z = 17.05, -0.05, 1.80
    hi_obj.localization_quality = 0.65
    hi_obj.num_observations = 12
    hi_arr.objects = [hi_obj]
    approacher._obj_cb(hi_arr)
    assert approacher._is_valid_drum_3d((17.0, 0.0, 1.80), 13.0, 0.0) is True
    assert approacher._is_valid_drum_3d((17.0, 3.0, 1.80), 13.0, 0.0) is False

    # End-to-end approach converges onto true drum (17.0, 0.0), not preset (21.5, 0.0)
    orig_sleep = clk.sleep

    def step_sleep(dt: float):
        orig_sleep(dt)
        pose = node._robot_pose
        approacher._obj_cb(hi_arr)
        l_px = _project_front(drum_pos, pose, -0.05)
        r_px = _project_front(drum_pos, pose, +0.05)
        approacher._det_cb('front_left', _make_array([_make_det(0, *l_px)], clk.now()))
        approacher._det_cb('front_right', _make_array([_make_det(0, *r_px)], clk.now()))

    approacher._sleep = step_sleep
    try:
        assert approacher.execute() is True
    finally:
        approacher.destroy()

    wmove = [g for g in node.goals if g['cmd_type'] == BasicMotion.Goal.WMOVE][-1]
    assert math.hypot(wmove['target'][0] - drum_pos[0], wmove['target'][1] - drum_pos[1]) < 0.35


def test_drop_beacon_fallback_search_depth_and_post_open_wait(monkeypatch):
    """drop_beacon runs depth-adjusted fallback search on align failure, dives deeper before drop,
    and holds position for drop_post_open_wait_s after opening servo."""
    from uv_task.task_runner import TaskRunnerNode

    events = []
    align_calls = [0]

    class _DummyLogger:
        def info(self, msg): pass
        def warn(self, msg): pass
        def error(self, msg): pass

    class _MockDropRunner:
        ANGLE_DROP_BEACON = math.pi / 2
        ANGLE_INIT = 0.0
        _SEARCH_DIRS = TaskRunnerNode._SEARCH_DIRS

        def __init__(self):
            self.stopped = False
            self._cmd_x, self._cmd_y, self._cmd_z, self._cmd_yaw = 10.0, 0.0, 1.2, 0.0
            self._robot_pose = [10.0, 0.0, 1.2, 0.0, 0.0, 0.0]
            self._det_seen = False

        def get_logger(self):
            return _DummyLogger()

        def _send_action_goal(self, cmd_type, target, axes='', timeout=10.0, quiet=False, update_only=False):
            events.append(('goal', cmd_type, list(target), axes))
            if cmd_type == BasicMotion.Goal.SET:
                if 'z' in axes:
                    self._robot_pose[2] = target[2]
                if 'x' in axes:
                    self._robot_pose[0] = target[0]
                if 'y' in axes:
                    self._robot_pose[1] = target[1]
            elif cmd_type == BasicMotion.Goal.BMOVE:
                self._robot_pose[0] += target[0]
                self._robot_pose[1] += target[1]
            return True, 'OK'

        def _align_to_class(self, class_id, label):
            align_calls[0] += 1
            events.append(('align', align_calls[0], self._cmd_z))
            return align_calls[0] >= 2

        def _best_down_detection(self, class_id):
            # Target becomes visible once fallback search moves to x >= 10.7
            if self._robot_pose[0] >= 10.7:
                return _make_det(class_id, 640.0, 480.0, 0.9)
            return None

        def set_servo(self, angle, label, servo_id):
            events.append(('servo', round(angle, 3), label, servo_id, self._cmd_z))

        _downward_fallback_search = TaskRunnerNode._downward_fallback_search
        _task_drop_beacon = TaskRunnerNode._task_drop_beacon

    t_now = [0.0]
    monkeypatch.setattr('uv_task.task_runner.time.monotonic', lambda: t_now[0])
    monkeypatch.setattr('uv_task.task_runner.time.sleep', lambda dt: t_now.__setitem__(0, t_now[0] + dt))

    runner = _MockDropRunner()
    ok = runner._task_drop_beacon({
        'align_class_id': 0,
        'align_depth': 0.65,
        'down_search_enabled': True,
        'down_search_radius': 1.5,
        'down_search_step': 0.75,
        'down_search_depth': 0.95,
        'down_search_min_hits': 2,
        'down_search_timeout': 10.0,
        'down_search_hold_s': 0.1,
        'drop_depth': 1.20,
        'drop_offset_x': 0.30,
        'drop_offset_y': -0.045,
        'drop_settle_s': 0.5,
        'drop_post_open_wait_s': 3.5,
        'servo_id': 1,
        'angle_rad': 1.5708,
        'servo_reset_delay': 2.0,
        'servo_reset_angle': 0.0,
    })
    assert ok is True
    # Align called twice: initial at 0.65m (failed) -> fallback search at 0.95m -> retry align at 0.95m (succeeded)
    assert ('align', 1, 0.65) in events
    assert ('align', 2, 0.95) in events
    # BMOVE happens before descending to drop_depth=1.20m, and servo opens at z=1.20m
    bmove_idx = next(i for i, e in enumerate(events) if e[0] == 'goal' and e[1] == BasicMotion.Goal.BMOVE)
    drop_z_idx = next(
        i for i, e in enumerate(events)
        if e[0] == 'goal' and e[1] == BasicMotion.Goal.SET and e[3] == 'z' and abs(e[2][2] - 1.20) < 1e-3
    )
    open_idx = next(i for i, e in enumerate(events) if e[0] == 'servo' and e[2] == 'drop beacon')
    reset_idx = next(i for i, e in enumerate(events) if e[0] == 'servo' and e[2] == 'reset dropper servo')
    assert bmove_idx < drop_z_idx < open_idx < reset_idx
    assert events[open_idx][4] == pytest.approx(1.20)
    # Total elapsed time includes drop_settle_s (0.5) + post_open_wait_s (3.5) >= 4.0s
    assert t_now[0] >= 4.0
