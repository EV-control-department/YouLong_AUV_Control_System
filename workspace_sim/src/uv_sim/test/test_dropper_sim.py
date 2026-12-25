"""Static and unit tests for the temporary Stonefish ball dropper mechanism."""

from __future__ import annotations

import math
import re
from pathlib import Path
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import pytest
from std_msgs.msg import Float64
from zit6_interfaces.msg import ZitServo, ZitServoState

from uv_sim.mcu_sim import McuSimNode

REPO_ROOT = Path(__file__).resolve().parents[4]
DATA_DIR = REPO_ROOT / "workspace_sim" / "src" / "stonefish_ros2" / "Data"
DROPPER_VEHICLE_SCN = DATA_DIR / "xunyun_dropper.scn"
DROPPER_FINALS_SCN = DATA_DIR / "sauvc_2027_finals_dropper.scn"

GOLF_BALL_RADIUS = 0.02135
HULL_MAX_Z = 0.21


def _preprocess_stonefish_xml(path: Path, args: dict[str, str]) -> ET.Element:
    """Mirror Stonefish ScenarioParser::PreProcess: $(arg ...) then ${...}."""
    root = ET.parse(path).getroot()
    arg_re = re.compile(r"\$\(arg ([^)]+)\)")
    math_re = re.compile(r"\$\{([^}]+)\}")

    for elem in root.iter():
        for key, value in list(elem.attrib.items()):
            def _sub_arg(m: re.Match[str]) -> str:
                name = m.group(1)
                assert name in args, f"Missing Stonefish <include> arg {name!r} in {path.name}"
                return args[name]

            replaced = arg_re.sub(_sub_arg, value)

            def _sub_math(m: re.Match[str]) -> str:
                expr = m.group(1)
                val = eval(expr, {"__builtins__": {}}, {"pi": math.pi})
                return str(float(val))

            replaced = math_re.sub(_sub_math, replaced)
            elem.set(key, replaced)
    return root


def _vec3(text: str) -> tuple[float, float, float]:
    parts = [float(v) for v in text.split()]
    assert len(parts) == 3
    return parts[0], parts[1], parts[2]


def test_sauvc_2027_finals_dropper_includes_vehicle_and_args():
    finals = ET.parse(DROPPER_FINALS_SCN).getroot()
    include = finals.find("include")
    assert include is not None
    assert include.get("file") == "xunyun_dropper.scn"

    args = {a.get("name"): a.get("value") for a in include.findall("arg")}
    for required in (
        "robot_name", "robot_position", "robot_orientation",
        "dropper_offset_x", "dropper_offset_y", "dropper_offset_z",
    ):
        assert required in args and args[required] is not None

    # Preprocess xunyun_dropper.scn with the exact args passed by finals scene
    vehicle = _preprocess_stonefish_xml(DROPPER_VEHICLE_SCN, args)

    # Check joint, servo actuator, and ROS joint subscriber wiring
    joint = vehicle.find('.//joint[@name="DropperDoorJoint"]')
    assert joint is not None
    assert joint.get("type") == "revolute"
    assert joint.find("parent").get("name") == "Vehicle"
    assert joint.find("child").get("name") == "DropperDoor"

    limits = joint.find("limits")
    assert limits is not None
    lim_min, lim_max = float(limits.get("min")), float(limits.get("max"))
    assert lim_min <= 0.0 <= lim_max
    assert lim_min <= math.pi / 2 <= lim_max

    actuator = vehicle.find('.//actuator[@name="DropperServo"]')
    assert actuator is not None
    assert actuator.get("type") == "servo"
    assert actuator.find("joint").get("name") == "DropperDoorJoint"

    sub = vehicle.find('.//ros_joint_subscriber[@joint_name="DropperDoorJoint"]')
    assert sub is not None
    assert sub.get("topic") == "/auv/dropper_servo"
    assert sub.get("control_mode") == "position"


def test_dropper_geometry_clearance_and_downward_opening():
    finals = ET.parse(DROPPER_FINALS_SCN).getroot()
    include = finals.find("include")
    args = {a.get("name"): a.get("value") for a in include.findall("arg")}
    vehicle = _preprocess_stonefish_xml(DROPPER_VEHICLE_SCN, args)

    ox = float(args["dropper_offset_x"])
    oy = float(args["dropper_offset_y"])
    oz = float(args["dropper_offset_z"])

    # Verify all 5 bay walls exist and clear the hull + golf ball
    parts = {
        p.get("name"): (
            _vec3(p.find("dimensions").get("xyz")),
            _vec3(p.find("compound_transform").get("xyz")),
        )
        for p in vehicle.findall('.//base_link/external_part')
        if p.get("name", "").startswith("Dropper")
    }
    assert set(parts) == {
        "DropperTop", "DropperWallFront", "DropperWallBack",
        "DropperWallLeft", "DropperWallRight",
    }

    top_dims, top_pos = parts["DropperTop"]
    assert top_pos[2] - top_dims[2] / 2 > HULL_MAX_Z, "Dropper must sit cleanly below hull"

    # Compute inner bay bounds in Vehicle FRD
    x_min = parts["DropperWallBack"][1][0] + parts["DropperWallBack"][0][0] / 2
    x_max = parts["DropperWallFront"][1][0] - parts["DropperWallFront"][0][0] / 2
    y_min = parts["DropperWallLeft"][1][1] + parts["DropperWallLeft"][0][1] / 2
    y_max = parts["DropperWallRight"][1][1] - parts["DropperWallRight"][0][1] / 2
    z_min = top_pos[2] + top_dims[2] / 2

    joint = vehicle.find('.//joint[@name="DropperDoorJoint"]')
    hinge = _vec3(joint.find("origin").get("xyz"))
    axis = _vec3(joint.find("axis").get("xyz"))
    door = vehicle.find('.//link[@name="DropperDoor"]')
    door_dims = _vec3(door.find("dimensions").get("xyz"))
    door_rel = _vec3(door.find("origin").get("xyz"))

    # At q=0 (closed), door top surface is the bay floor
    z_max = hinge[2] + door_rel[2] - door_dims[2] / 2

    # Ball centered at (ox, oy, oz) must fit strictly inside with >= 5 mm margin
    margin = 0.005
    assert ox - GOLF_BALL_RADIUS >= x_min + margin
    assert ox + GOLF_BALL_RADIUS <= x_max - margin
    assert oy - GOLF_BALL_RADIUS >= y_min + margin
    assert oy + GOLF_BALL_RADIUS <= y_max - margin
    assert oz - GOLF_BALL_RADIUS >= z_min + margin
    assert oz + GOLF_BALL_RADIUS <= z_max - margin

    # Rotating door by +pi/2 around joint axis (0, -1, 0) must swing door downward (+z)
    assert axis == pytest.approx((0.0, -1.0, 0.0))
    # Rodrigues formula for v = door_rel around unit axis k = (0, -1, 0) by theta = +pi/2:
    # k x v = (0, -1, 0) x (dx, 0, 0) = (0, 0, +dx) -> swings straight downward (+z)!
    kx, ky, kz = axis
    vx, vy, vz = door_rel
    cross = (ky * vz - kz * vy, kz * vx - kx * vz, kx * vy - ky * vx)
    door_open_center_z = hinge[2] + cross[2]
    assert door_open_center_z > hinge[2] + 0.02, "Door must swing downward (+z) when opened"

    # Verify drop_ball in finals scene spawns inside the bay cavity
    ball = finals.find('.//dynamic[@name="drop_ball"]')
    assert ball is not None
    ball_pos = _vec3(ball.find("world_transform").get("xyz"))
    robot_pos = _vec3(args["robot_position"])
    assert ball_pos == pytest.approx((robot_pos[0] + ox, robot_pos[1] + oy, robot_pos[2] + oz))


def test_mcu_sim_bridges_servo1_to_dropper_topic():
    published: list[float] = []
    fake_pub = SimpleNamespace(publish=lambda msg: published.append(msg.data))
    node = SimpleNamespace(_servo=ZitServoState(), _dropper_servo_pub=fake_pub)

    # servo_id=1 -> publishes Float64 to /auv/dropper_servo
    McuSimNode._servo_cb(node, ZitServo(servo_id=1, angle=math.pi / 2))
    assert published == [pytest.approx(math.pi / 2)]
    assert node._servo.servo1_angle == pytest.approx(math.pi / 2)

    # servo_id=2 -> updates servo2 state only, does NOT actuate dropper
    McuSimNode._servo_cb(node, ZitServo(servo_id=2, angle=0.7))
    assert len(published) == 1
    assert node._servo.servo2_angle == pytest.approx(0.7)

    # non-finite / invalid channel -> ignored
    McuSimNode._servo_cb(node, ZitServo(servo_id=1, angle=math.nan))
    McuSimNode._servo_cb(node, ZitServo(servo_id=0, angle=1.0))
    assert len(published) == 1


def test_mcu_sim_bridges_servo2_to_arm_linkage():
    arm3, arm2, arm1 = [], [], []
    node = SimpleNamespace(
        _servo=ZitServoState(),
        _sauv_arm3_pub=SimpleNamespace(publish=lambda m: arm3.append(m.data)),
        _sauv_arm2_pub=SimpleNamespace(publish=lambda m: arm2.append(m.data)),
        _sauv_arm1_pub=SimpleNamespace(publish=lambda m: arm1.append(m.data)),
        _arm_target_rad=0.0,
        _arm_current_rad=0.0,
        _arm3_actual_rad=None,
        _arm_max_rate_rad_s=1.0,
    )
    node._publish_arm_joints = lambda v: McuSimNode._publish_arm_joints(node, v)

    # servo_id=2 deploys arm, clamped within [-1.60, 0.10]
    McuSimNode._servo_cb(node, ZitServo(servo_id=2, angle=-2.5))
    assert node._servo.servo2_angle == pytest.approx(-2.5)
    assert node._arm_target_rad == pytest.approx(-1.60)

    # Smooth ramp step advances at 1.0 rad/s and drives parallel four-bar links symmetrically
    McuSimNode._step_arm_linkage(node, 0.5)
    assert node._arm_current_rad == pytest.approx(-0.5)
    assert arm3[-1] == pytest.approx(-0.5)
    assert arm1[-1] == pytest.approx(-0.5)
    assert arm2[-1] == pytest.approx(+0.5)

    # Virtual-pin lock blends toward measured ArmLink3Joint position
    node._arm3_actual_rad = -0.4
    McuSimNode._step_arm_linkage(node, 0.1)
    assert arm3[-1] == pytest.approx(-0.6)
    expected_slave = 0.7 * (-0.4) + 0.3 * (-0.6)
    assert arm1[-1] == pytest.approx(expected_slave)
    assert arm2[-1] == pytest.approx(-expected_slave)
