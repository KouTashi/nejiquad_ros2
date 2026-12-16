import math

from nejiquad_gait.joint_limits import JointLimits

L = JointLimits()
R = math.radians


def test_front_leg_back_swing_reduced_with_outward_roll():
    # left front leg: positive roll = outward. C body: clash above 30 deg roll + 30 deg back swing
    q, changed = L.clamp(True, 1, (R(35), R(55), 0.0))
    assert changed and q[1] <= R(30)
    q, changed = L.clamp(True, 1, (R(55), R(55), 0.0))
    assert changed and q[1] <= R(30)
    # small outward roll keeps the full range
    q, changed = L.clamp(True, 1, (R(15), R(55), 0.0))
    assert not changed
    # inward roll does not reduce the range
    q, changed = L.clamp(True, 1, (R(-50), R(55), 0.0))
    assert not changed
    # right front leg: negative roll = outward
    q, _ = L.clamp(True, -1, (R(-35), R(55), 0.0))
    assert q[1] <= R(30)


def test_front_limit_is_continuous():
    prev = None
    for i in range(0, 601):
        hi = L.pitch_range(True, 1, R(i / 10))[1]
        if prev is not None:
            assert abs(hi - prev) < R(1.0)
        prev = hi


def test_rear_leg_not_reduced():
    q, changed = L.clamp(False, 1, (R(50), R(55), 0.0))
    assert not changed


def test_ranges():
    q, _ = L.clamp(False, 1, (R(90), R(-90), R(-90)))
    assert R(55) < q[0] < R(60) and q[1] > R(-75) and q[2] > R(-60)
    q, _ = L.clamp(True, 1, (0.0, R(-90), R(90)))
    assert q[1] > R(-60) and q[2] < R(45)
