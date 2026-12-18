"""Regression checks for the a41f8db ZIT6 wire format."""
import math
from types import SimpleNamespace

import pytest
from std_msgs.msg import Float32MultiArray
from zit6_interfaces.msg import ZitServo, ZitServoState
from zit6_interfaces.srv import SetOrigin

from uv_sim.mcu_sim import McuSimNode
from uv_sim.zit_odom import Navigation


def controller():
    return SimpleNamespace(armed=False,
        pos=dict(x=2., y=3., z=4., rx=10., ry=-5., rz=90.),
        vel=dict(x=.4, y=.2, z=0., rx=0., ry=0., rz=45.))


def test_origin_rotates_only_horizontal_position_and_yaw():
    nav, c = Navigation(), controller()
    nav.update(c, 1.)
    receipt = nav.set_origin(c, 1.1, SetOrigin.Response())
    assert receipt.success and receipt.origin_generation == 1
    assert list(receipt.origin_nav) == pytest.approx([2, 3, 4, 0, 0, math.pi/2])
    c.pos.update(x=2., y=4., z=4.5, rz=-175.)
    nav.update(c, 1.2)
    msg = nav.snapshot(1.3)
    assert msg.nav_valid and msg.origin_initialized
    assert msg.origin_generation == receipt.origin_generation
    assert list(msg.pose_odom) == pytest.approx([1, 0, .5, *map(math.radians, (10, -5, 95))])
    assert list(msg.twist_body) == pytest.approx([.4, .2, 0, 0, 0, math.pi/4])
    assert c.pos['rz'] == pytest.approx(95)
    assert not nav.snapshot(12.).nav_valid


def test_origin_rejects_missing_stale_armed_and_invalid_samples():
    nav, c = Navigation(), controller()
    assert not nav.set_origin(c, 0., SetOrigin.Response()).success
    nav.update(c, 1.)
    assert not nav.set_origin(c, 1.201, SetOrigin.Response()).success
    c.armed = True
    assert not nav.set_origin(c, 1.1, SetOrigin.Response()).success
    c.armed = False
    c.pos['x'] = math.nan
    nav.update(c, 2.)
    assert not nav.set_origin(c, 2., SetOrigin.Response()).success
    assert nav.generation == 0


def test_hil_yaw_is_sixth_component():
    output = []
    node = SimpleNamespace(_publish_thrust_from_4dof=lambda *args: output.append(args))
    McuSimNode._thrust_cb(node, Float32MultiArray(data=[.1, .2, .3, .4, .5, -.6]))
    assert output[0] == pytest.approx((.1, .2, .3, -.6))


def test_two_servo_channels_are_independent():
    node = SimpleNamespace(_servo=ZitServoState())
    for channel, angle in [(1, .3), (2, .8), (0, .5), (1, math.nan)]:
        McuSimNode._servo_cb(node, ZitServo(servo_id=channel, angle=angle))
    assert node._servo.servo1_angle == pytest.approx(.3)
    assert node._servo.servo2_angle == pytest.approx(.8)
