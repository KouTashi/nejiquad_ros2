import itertools
import math

import pytest

from nejiquad_gait.leg_kinematics import LegGeometry, forward_kinematics, inverse_kinematics

G = LegGeometry()


def test_zero_is_straight_down():
    x, y, z = forward_kinematics(G, 1, (0.0, 0.0, 0.0))
    assert x == pytest.approx(0.0)
    assert y == pytest.approx(G.roll_to_pitch_y)
    assert z == pytest.approx(G.roll_to_pitch_z - (G.thigh + G.shank))


@pytest.mark.parametrize('side', [1, -1])
def test_round_trip(side):
    rolls = [-0.4, -0.2, 0.0, 0.2, 0.4]
    pitches = [-0.9, -0.3, 0.0, 0.3, 0.9]
    knees = [-1.0, -0.6, -0.2]
    for q in itertools.product(rolls, pitches, knees):
        sol = inverse_kinematics(G, side, forward_kinematics(G, side, q))
        assert sol is not None
        for a, b in zip(sol, q):
            assert a == pytest.approx(b, abs=1e-9)


@pytest.mark.parametrize('side', [1, -1])
def test_round_trip_wide_roll(side):
    # ext20: roll up to +-60 deg
    for roll in (-1.0, -0.6, 0.6, 1.0):
        q = (roll, 0.4, -1.2)
        sol = inverse_kinematics(G, side, forward_kinematics(G, side, q))
        assert sol is not None
        for a, b in zip(sol, q):
            assert a == pytest.approx(b, abs=1e-9)


def test_roll_rotates_about_roll_axis():
    # The pitch axis sits below and outside the roll axis: rolling by 90 deg moves the leg plane
    # offset into -z (left leg) and the pitch-axis drop into +y.
    x, y, z = forward_kinematics(G, 1, (math.pi / 2, 0.0, 0.0))
    L = G.thigh + G.shank
    assert y == pytest.approx(-(G.roll_to_pitch_z - L))
    assert z == pytest.approx(G.roll_to_pitch_y)


def test_out_of_reach():
    assert inverse_kinematics(G, 1, (0.0, 0.04, -0.5)) is None


def test_stand_pose_is_symmetric():
    left = inverse_kinematics(G, 1, (0.0, G.roll_to_pitch_y, -0.18))
    right = inverse_kinematics(G, -1, (0.0, -G.roll_to_pitch_y, -0.18))
    assert left[0] == pytest.approx(0.0, abs=1e-12)
    assert right[0] == pytest.approx(0.0, abs=1e-12)
    assert left[1] == pytest.approx(right[1])
    assert left[2] == pytest.approx(right[2])
    assert left[2] < 0.0 and not math.isnan(left[1])


def test_neutral_pose_is_standing_below_hip():
    from nejiquad_gait.leg_kinematics import ik_to_joint, neutral_foot
    x, y, z = neutral_foot(G, 1)
    assert x == pytest.approx(0.0, abs=3e-3)       # foot below the hip
    # CAD (C2): roll axis 191.6 mm above the ground, foot radius 8 mm
    assert z + (-0.008) == pytest.approx(-0.1916, abs=1e-3)
    q = inverse_kinematics(G, 1, (x, y, z))
    for a in ik_to_joint(G, q):
        assert a == pytest.approx(0.0, abs=1e-9)
