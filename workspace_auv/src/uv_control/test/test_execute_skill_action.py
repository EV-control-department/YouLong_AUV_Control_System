"""``uv_msgs`` MVP 接口契约：``ExecuteSkill`` 新 action + ``BasicMotion`` 追加字段。

这部分测试**不依赖 ROS 运行时**（除了生成的消息包本身），所以能在没有
simulator/robot 的机器上跑。它们钉住三件事：

1. ``ExecuteSkill.action`` 存在且字段/类型与
   ``docs/agent/mvp_interfaces.md`` §1 完全一致（``/skill/execute`` 与
   ``/task/execute`` 两个 server 复用同一类型，字段一改两边都受影响）；
2. 它确实被 ``uv_msgs/CMakeLists.txt`` 注册（否则 import 会拿到旧包）；
3. ``BasicMotion.action`` 的追加字段是**纯追加**：旧字段顺序不变、新字段只在
   末尾、旧的 ``cmd_type`` 常量一个不少。跨包 rebuild 时最怕的就是有人"顺手"
   把旧字段挪位置 —— ROS 的 action 兼容性按字段顺序，挪了就是静默错位。
"""

from __future__ import annotations

from pathlib import Path

import pytest

from uv_msgs.action import BasicMotion, ExecuteSkill

PACKAGE_ROOT = Path(__file__).resolve().parents[2]      # .../workspace_auv/src
UV_MSGS_ROOT = PACKAGE_ROOT / "uv_msgs"
ACTION_ROOT = UV_MSGS_ROOT / "action"


# --------------------------------------------------------------------------- #
# ExecuteSkill.action（MVP §1）
# --------------------------------------------------------------------------- #
def test_execute_skill_action_fields_and_types() -> None:
    assert ExecuteSkill.Goal.get_fields_and_field_types() == {
        'skill_name': 'string',
        'params_json': 'string',
        'timeout': 'float',
    }
    assert ExecuteSkill.Result.get_fields_and_field_types() == {
        'success': 'boolean',
        'message': 'string',
        'data_json': 'string',
    }
    assert ExecuteSkill.Feedback.get_fields_and_field_types() == {
        'progress': 'float',
        'state': 'string',
        'detail_json': 'string',
    }


def test_execute_skill_defaults_match_the_contract() -> None:
    goal = ExecuteSkill.Goal()
    assert goal.skill_name == ""
    assert goal.params_json == "", '契约："" = {}'
    assert goal.timeout == pytest.approx(0.0), "契约：≤0 = 技能默认/按距离计算"
    result = ExecuteSkill.Result()
    assert result.success is False
    assert result.message == ""
    assert result.data_json == ""
    feedback = ExecuteSkill.Feedback()
    assert feedback.progress == pytest.approx(0.0)
    assert feedback.state == ""
    assert feedback.detail_json == ""


def test_execute_skill_action_is_registered_in_cmake() -> None:
    """没进 CMakeLists 就根本不会生成消息类（而且旧 install 会静默顶替）。"""
    text = (UV_MSGS_ROOT / "CMakeLists.txt").read_text(encoding="utf-8")
    assert '"action/ExecuteSkill.action"' in text, (
        "ExecuteSkill.action 没有加入 uv_msgs/CMakeLists.txt 的 "
        "rosidl_generate_interfaces")
    assert (ACTION_ROOT / "ExecuteSkill.action").is_file()


# --------------------------------------------------------------------------- #
# BasicMotion.action 追加字段（MVP §2）
# --------------------------------------------------------------------------- #
def _sections() -> list:
    text = (ACTION_ROOT / "BasicMotion.action").read_text(encoding="utf-8")
    sections = text.split("---")
    assert len(sections) == 3, "BasicMotion.action 必须恰好有 Goal/Result/Feedback 三段"
    return [s.splitlines() for s in sections]


def _field_line(name: str, lines) -> int:
    """在段内找字段定义行（``类型 名字``，忽略注释/常量）。"""
    for index, line in enumerate(lines):
        stripped = line.strip()
        if stripped.startswith("#") or not stripped:
            continue
        tokens = stripped.split()
        if len(tokens) >= 2 and tokens[1].split("=")[0] == name:
            return index
    raise AssertionError(f"字段 {name} 不在这一段里")


def test_basic_motion_goal_preserves_fields_and_appends_update_only() -> None:
    """Goal 旧字段顺序不变，新字段只追加，默认仍等待到位。"""
    goal = _sections()[0]
    assert list(BasicMotion.Goal.get_fields_and_field_types()) == [
        'cmd_type', 'axes', 'target', 'timeout', 'duration', 'hold_on_timeout', 'update_only',
    ], "Goal 只能追加字段，旧字段顺序不能动"
    assert BasicMotion.Goal().update_only is False
    assert _field_line("hold_on_timeout", goal) < _field_line("update_only", goal)
    assert BasicMotion.Goal().hold_on_timeout is False, (
        "默认 False = 旧行为（超时不停船）")
    assert _field_line("duration", goal) < _field_line("hold_on_timeout", goal)


def test_basic_motion_result_appends_codes_elapsed_and_final_pose() -> None:
    """Result：OK..INTERNAL 常量 + code/elapsed_s/final_pose，全部追加。"""
    result_section = _sections()[1]
    assert list(BasicMotion.Result.get_fields_and_field_types()) == [
        'success', 'message', 'code', 'elapsed_s', 'final_pose',
    ], "Result 只能追加字段，success/message 必须仍在最前"
    assert _field_line("message", result_section) < _field_line(
        "code", result_section) < _field_line("elapsed_s", result_section)

    expected = ["OK", "TIMEOUT", "CANCELLED", "SUPERSEDED",
                "NOT_READY", "REJECTED", "INVALID", "INTERNAL"]
    text = "\n".join(result_section)
    for value, name in enumerate(expected):
        assert f"uint8 {name}={value}" in text, f"Result 缺少常量 {name}={value}"
        assert getattr(BasicMotion.Result, name) == value, (
            f"生成类里的 {name} 与 .action 不一致")


def test_basic_motion_feedback_appends_agent_fields() -> None:
    """Feedback：elapsed_s/eta_s/target_active 追加在旧字段之后。"""
    feedback_section = _sections()[2]
    assert list(BasicMotion.Feedback.get_fields_and_field_types()) == [
        'distance_remaining', 'velocity_current', 'velocity_target',
        'control_level', 'elapsed_s', 'eta_s', 'target_active',
    ]
    assert _field_line("control_level", feedback_section) < _field_line(
        "elapsed_s", feedback_section) < _field_line("eta_s", feedback_section)
    assert _field_line("eta_s", feedback_section) < _field_line(
        "target_active", feedback_section)


def test_basic_motion_cmd_type_constants_survive_the_append() -> None:
    """追加字段不能碰旧的命令常量（task_runner 的 task_map 依赖这些数值）。"""
    assert {value: name for name, value in {
        "WMOVE": 1, "BMOVE": 2, "SET": 3, "WTRAVEL": 4, "BTRAVEL": 5,
        "START": 6, "WVELOCITY": 7, "BVELOCITY": 8,
        "WFORCE": 9, "BFORCE": 10, "STAY": 11,
    }.items()} == {
        value: name
        for name in dir(BasicMotion.Goal)
        if name.isupper() and isinstance(
            (value := getattr(BasicMotion.Goal, name)), int)
    }
