import math

import pytest

from nejiquad_gait.gait import BodyPose, GaitController, GaitParams, LEG_FRONT, LEG_SIDE
from nejiquad_gait.joint_limits import JointLimits

DT = 0.02


def run(ctrl, seconds, cmd=(0.0, 0.0, 0.0), pose=BodyPose()):
    outs = []
    for _ in range(int(round(seconds / DT))):
        outs.append(ctrl.update(DT, cmd, pose))
    return outs


def standing():
    c = GaitController()
    run(c, c.p.stand_up_time + 0.1)
    assert c.state == 'stand'
    return c


def test_stand_up_ends_at_neutral():
    c = GaitController()
    first = c.update(DT, (0, 0, 0))
    assert first.state == 'stand_up'
    out = run(c, c.p.stand_up_time + 0.5)[-1]
    assert out.state == 'stand'
    for a in out.joints:
        assert a == pytest.approx(0.0, abs=1e-3)  # standing = all servos at 1500 us


def test_cmd_ignored_while_standing_up():
    c = GaitController()
    out = run(c, 1.0, (0.15, 0, 0))[-1]
    assert out.state == 'stand_up'
    assert c.vel == [0.0, 0.0, 0.0]


@pytest.mark.parametrize('cmd', [(0.15, 0, 0), (-0.15, 0, 0), (0, 0.08, 0), (0, 0, 0.8),
                                 (0.15, -0.08, -0.8)])
def test_walk_stays_in_limits_and_reaches_feet(cmd):
    c = standing()
    lim = JointLimits()
    outs = run(c, 4.0, cmd)
    assert outs[-1].state == 'walk'
    for o in outs:
        assert not any(o.ik_failed) and not any(o.clamped)
        for i in range(4):
            assert lim.within(LEG_FRONT[i], LEG_SIDE[i], o.joints[3 * i:3 * i + 3])


def test_trot_pairs_alternate():
    c = standing()
    outs = run(c, 2.0, (0.1, 0, 0))
    nom_z = -c.stand_height
    lifted = [[o.feet[i][2] > nom_z + 5e-3 for i in range(4)] for o in outs]
    for fl, fr, rl, rr in lifted:
        assert fl == rr and fr == rl
        assert not (fl and fr)  # never both pairs in the air
    assert any(r[0] for r in lifted) and any(r[1] for r in lifted)


def test_stops_and_returns_home():
    c = standing()
    run(c, 3.0, (0.15, 0.05, 0.5))
    outs = run(c, 3.0)
    assert outs[-1].state == 'stand'
    for a in outs[-1].joints:
        assert a == pytest.approx(0.0, abs=1e-3)


def test_odometry_follows_command():
    c = standing()
    run(c, 5.0, (0.1, 0, 0))
    run(c, 2.0)
    assert c.odom[0] == pytest.approx(0.1 * 5.0, rel=0.1)
    assert c.odom[1] == pytest.approx(0.0, abs=1e-9)


def test_cmd_is_clamped():
    c = standing()
    run(c, 3.0, (5.0, -5.0, 50.0))
    assert c.vel == pytest.approx([c.p.max_vx, -c.p.max_vy, c.p.max_wz])
    run(c, 1.0, (math.nan, 0, 0))
    assert math.isfinite(c.vel[0])


def test_body_height_moves_all_feet():
    c = standing()
    out = run(c, 2.0, pose=BodyPose(z=-0.03))[-1]
    for f in out.feet:
        assert f[2] == pytest.approx(-c.stand_height + 0.03, abs=1e-6)


def test_body_pitch_nose_down():
    c = standing()
    # positive pitch about +y = nose down: front feet get closer to the body
    out = run(c, 2.0, pose=BodyPose(pitch=math.radians(10)))[-1]
    assert out.feet[0][2] > out.feet[2][2]


def test_body_pose_is_limited_and_never_jumps():
    c = standing()
    p = c.p
    outs = run(c, 3.0, pose=BodyPose(1, 1, 1, 1, 1, 1))
    assert c.pose.z == pytest.approx(p.max_pose_z_up)
    assert c.pose.roll == pytest.approx(p.max_pose_rp)
    step = p.max_joint_speed * DT + 1e-9
    for a, b in zip(outs, outs[1:]):
        assert max(abs(x - y) for x, y in zip(a.joints, b.joints)) <= step
    lim = JointLimits()
    for i in range(4):
        assert lim.within(LEG_FRONT[i], LEG_SIDE[i], outs[-1].joints[3 * i:3 * i + 3])


def test_walk_with_lowered_and_tilted_body():
    c = standing()
    outs = run(c, 4.0, (0.15, 0.0, 0.5), BodyPose(z=-0.03, roll=0.15, pitch=-0.15))
    assert not any(any(o.ik_failed) for o in outs)


def test_stand_height_parameter():
    c = GaitController(params=GaitParams(stand_height=0.15))
    assert c.stand_height == 0.15
    out = run(c, c.p.stand_up_time + 0.1)[-1]
    assert out.feet[0][2] == pytest.approx(-0.15)


def test_rear_height_offset_lowers_rear_feet_only():
    c = GaitController(params=GaitParams(rear_height_offset=0.01))
    run(c, c.p.stand_up_time + 0.1)
    out = c.update(DT, (0, 0, 0))
    front_z = [out.feet[i][2] for i in range(4) if LEG_FRONT[i]]
    rear_z = [out.feet[i][2] for i in range(4) if not LEG_FRONT[i]]
    for f, r in zip(front_z, rear_z):
        assert r == pytest.approx(f - 0.01)


def test_rear_step_height_lifts_rear_feet_higher():
    c = GaitController(params=GaitParams(step_height=0.03, rear_step_height=0.05))
    run(c, c.p.stand_up_time + 0.1)
    outs = run(c, 2.0, (0.1, 0, 0))
    ground = c._nominal(0)[2]
    lift = [max(o.feet[i][2] for o in outs) - ground for i in range(4)]
    assert lift[0] == pytest.approx(0.03, abs=2e-3)
    assert lift[2] == pytest.approx(0.05, abs=2e-3)
