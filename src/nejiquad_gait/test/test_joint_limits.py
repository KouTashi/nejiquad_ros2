import math

from nejiquad_gait.joint_limits import JointLimits

L = JointLimits()
R = math.radians


def test_front_leg_back_swing_reduced_with_outward_roll():
    # left front leg: positive roll = outward
    q, changed = L.clamp(True, 1, (R(25), R(55), 0.0))
    assert changed and q[1] <= R(35)
    # inward roll does not reduce the range
    q, changed = L.clamp(True, 1, (R(-20), R(55), 0.0))
    assert not changed
    # right front leg: negative roll = outward
    q, _ = L.clamp(True, -1, (R(-25), R(55), 0.0))
    assert q[1] <= R(35)


def test_rear_leg_not_reduced():
    q, changed = L.clamp(False, 1, (R(20), R(55), 0.0))
    assert not changed


def test_ranges():
    q, _ = L.clamp(False, 1, (R(90), R(-90), R(-90)))
    assert q[0] < R(25) and q[1] > R(-75) and q[2] > R(-60)
    q, _ = L.clamp(True, 1, (0.0, R(-90), R(90)))
    assert q[1] > R(-60) and q[2] < R(45)
