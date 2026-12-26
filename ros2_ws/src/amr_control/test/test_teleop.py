import math

from amr_control import settings as S
from amr_control.teleop import command, stick, trigger01
from amr_control.robot_driver import throttle_to_speed

REST = -32767.0
FULL = 32767.0


def test_rest_is_stopped_and_straight():
    steer, thr = command({S.TELEOP_AXIS_STEER: 0.0, S.TELEOP_AXIS_FORWARD: REST, S.TELEOP_AXIS_REVERSE: REST})
    assert steer == 0.0 and thr == 0.0


def test_no_axes_yet_is_safe():
    assert command({}) == (0.0, 0.0)


def test_r2_forward_l2_reverse():
    _, fwd = command({S.TELEOP_AXIS_FORWARD: FULL, S.TELEOP_AXIS_REVERSE: REST})
    _, rev = command({S.TELEOP_AXIS_FORWARD: REST, S.TELEOP_AXIS_REVERSE: FULL})
    _, both = command({S.TELEOP_AXIS_FORWARD: FULL, S.TELEOP_AXIS_REVERSE: FULL})
    assert math.isclose(fwd, S.TELEOP_MAX_SPEED)
    assert math.isclose(rev, -S.TELEOP_MAX_REVERSE)
    assert math.isclose(both, S.TELEOP_MAX_SPEED - S.TELEOP_MAX_REVERSE)


def test_stick_left_steers_left():
    left, _ = command({S.TELEOP_AXIS_STEER: -FULL})
    right, _ = command({S.TELEOP_AXIS_STEER: FULL})
    assert math.isclose(left, math.radians(S.STEERING_MAX_DEG))
    assert math.isclose(right, -math.radians(S.STEERING_MAX_DEG))


def test_deadzone():
    assert stick(0.05 * FULL) == 0.0
    assert trigger01(REST) == 0.0 and trigger01(FULL) == 1.0


def test_driver_allows_limited_reverse():
    assert throttle_to_speed(-1.0) == -S.MAX_REVERSE_THROTTLE * S.HIWONDER_MAX_SPEED
    assert throttle_to_speed(2.0) == S.HIWONDER_MAX_SPEED
