import math

import pytest

from nejiquad_gait.gait import BodyPose, GaitController, GaitParams, LEG_FRONT, LEG_SIDE, LEG_NAMES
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


def test_body_x_offset_shifts_feet_back_without_a_jump():
    c = GaitController(params=GaitParams(body_x_offset=0.015))
    ref = GaitController()
    outs = run(c, c.p.stand_up_time + 0.5)
    refs = run(ref, ref.p.stand_up_time + 0.5)
    assert outs[0].feet[0][0] == pytest.approx(refs[0].feet[0][0], abs=1e-4)  # starts at 0
    for a, b in zip(outs[-1].feet, refs[-1].feet):
        assert a[0] == pytest.approx(b[0] - 0.015, abs=1e-6)
        assert a[1:] == pytest.approx(b[1:], abs=1e-6)
    for a, b in zip(outs, outs[1:]):
        assert max(abs(p - q) for p, q in zip(a.joints, b.joints)) < 0.05
    assert not any(any(o.ik_failed) or any(o.clamped) for o in outs)


def test_body_x_offset_out_of_range_is_rejected():
    for v in (0.031, -0.031, float('nan')):
        with pytest.raises(ValueError):
            GaitController(params=GaitParams(body_x_offset=v))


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
    nom_z = c.p.hip_z - c.stand_height  # feet are in base_link, stand_height from the roll axis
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
        assert f[2] == pytest.approx(c.p.hip_z - c.stand_height + 0.03, abs=1e-6)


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
    assert out.feet[0][2] == pytest.approx(c.p.hip_z - 0.15)


def test_swing_lifts_with_the_ground():
    """In the first swing_vertical_fraction of a swing the foot keeps the stance velocity
    (stays over the same ground point) while it rises."""
    p = GaitParams(max_accel=100.0)
    ctrl = standing()
    run(ctrl, 3.0, cmd=(p.max_vx, 0.0, 0.0))  # steady walking
    dt = 0.002
    prev = None
    seen = 0
    for _ in range(int(p.period / dt)):
        ctrl.update(dt, (p.max_vx, 0.0, 0.0))
        s = ctrl.phase % 0.5 / 0.5  # fl and rr swing in the second half of the cycle
        i = 0 if ctrl.phase >= 0.5 else 1
        foot = ctrl.feet[i]
        if prev is not None and prev[0] == i and 0.01 < s < p.swing_vertical_fraction - 0.01:
            assert (foot[0] - prev[1][0]) / dt == pytest.approx(-p.max_vx, rel=1e-6)
            assert foot[2] > prev[1][2]
            seen += 1
        prev = (i, foot)
    assert seen > 10


def crawl_standing():
    c = GaitController(params=GaitParams(gait='crawl'))
    run(c, c.p.stand_up_time + 0.1)
    return c


def test_crawl_lifts_one_foot_at_a_time_and_sways_away_from_it():
    c = crawl_standing()
    a = c.p.crawl_sway
    seen = set()
    for _ in range(int(3 * c.p.crawl_period / DT)):
        c.update(DT, (0.05, 0, 0))
        up = [i for i in range(4) if c.swinging[i]]
        assert len(up) <= 1
        for i in up:
            seen.add(LEG_NAMES[i])
            # body shifted to the other side (a left foot up -> body right, y < 0)
            assert -LEG_SIDE[i] * c.sway > 0.8 * a
    assert seen == set(LEG_NAMES)


def test_crawl_caps_the_stride_and_returns_to_stand():
    c = crawl_standing()
    p = c.p
    run(c, 4.0, (1.0, 0, 0))
    v_cap = p.crawl_max_stride / ((1 - p.crawl_swing) * p.crawl_period)
    assert c.vel[0] == pytest.approx(v_cap)
    run(c, 3 * p.crawl_period)
    assert c.state == 'stand'
    run(c, 0.5)
    assert c.sway == pytest.approx(0.0)


def test_walking_trot_has_four_foot_phases():
    c = GaitController(params=GaitParams(gait='walking_trot'))
    run(c, c.p.stand_up_time + 0.1)
    counts = set()
    for _ in range(int(2 * c.p.period / DT)):
        c.update(DT, (0.08, 0, 0))
        counts.add(sum(c.swinging))
        assert [c.swinging[0], c.swinging[1]] != [True, True]  # never both front feet
    assert counts == {0, 2}


def test_gait_switch_waits_until_the_robot_stands():
    c = standing()
    run(c, 1.0, (0.1, 0, 0))
    assert c.set_gait('crawl') is False
    assert c.gait == 'trot' and c.pending_gait == 'crawl'
    run(c, 4.0)
    assert c.state == 'stand' and c.gait == 'crawl' and c.pending_gait is None
    assert GaitParams().gait == 'trot'  # the shared default is untouched
    with pytest.raises(ValueError):
        c.set_gait('gallop')
