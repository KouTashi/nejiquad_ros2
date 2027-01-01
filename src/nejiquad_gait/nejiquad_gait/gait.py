"""Trot gait and body pose for NejiQuad, independent of ROS (testable with plain pytest).

Pipeline per control step:
  cmd_vel (vx, vy, wz) --accel limit--> foot targets in the body frame (trot, Bezier swing)
  body pose (x, y, z, roll, pitch, yaw) --rate limit--> feet moved into the posed body frame
  -> per-leg IK -> joint angles (neutral = 0) -> software joint limits.

Trot: diagonal pairs FL+RR and FR+RL alternate, duty 0.5. Stance feet move opposite to the body
velocity; swing feet go from lift-off to a Raibert-style touchdown point
(nominal + v * T_stance / 2) along a cubic Bezier in x/y with a smooth lift profile in z.
When the command returns to zero the robot keeps stepping until every foot has swung back to its
nominal position, then stands still.

Gaits (GaitParams.gait, switchable at run time with set_gait; a switch requested while walking
takes effect the next time the robot stands still):
  trot          diagonal pairs, duty ``duty`` (0.5: two feet down, no four-foot phase)
  walking_trot  diagonal pairs, duty ``walking_trot_duty`` (0.6: four feet down between swings)
  crawl         one foot at a time, RL -> FL -> RR -> FR, three or four feet always down.
                The body sways right (``crawl_sway``) while the left legs swing and left while
                the right legs swing; it moves during the two four-foot phases. Cycle
                ``crawl_period``; the stride is capped at ``crawl_max_stride``.

Open loop: there is no foot contact sensing and no IMU feedback yet.
TODO: IMU levelling, sit-down command.
"""

from __future__ import annotations

import dataclasses
import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

from nejiquad_gait.joint_limits import JointLimits
from nejiquad_gait.leg_kinematics import (
    LegGeometry,
    ik_to_joint,
    inverse_kinematics,
    neutral_foot,
)

Vec3 = Tuple[float, float, float]

LEG_NAMES = ('fl', 'fr', 'rl', 'rr')  # must match the controller joint order
LEG_FRONT = (True, True, False, False)
LEG_SIDE = (1, -1, 1, -1)
TROT_OFFSET = (0.0, 0.5, 0.5, 0.0)  # FL+RR together, FR+RL half a cycle later
GAITS = ('trot', 'walking_trot', 'crawl')
# Crawl order (lateral sequence): RL, FL, then the body moves left, RR, FR, body moves right.
CRAWL_ORDER = (2, 0, 3, 1)
JOINT_NAMES = [f'{leg}_{j}_joint' for leg in LEG_NAMES for j in ('hip_roll', 'hip_pitch', 'knee')]


@dataclass
class GaitParams:
    hip_x: float = 0.1012         # roll axis position from base_link (URDF hip_x / hip_y / hip_z)
    hip_y: float = 0.050          # (base_link = pitch axis height; CAD C2 assembly, 2026-12-17)
    hip_z: float = 0.010
    stand_height: Optional[float] = None  # roll axis -> foot centre; None = neutral (all 1500 us)
    sit_height: float = 0.13      # roll axis -> foot centre at start-up
    stand_up_time: float = 3.0
    # Constant forward body shift over the feet [m], on top of the body_pose command. Blended in
    # while standing up. Not reversed when walking backward: it corrects the centre of mass.
    body_x_offset: float = 0.0
    period: float = 0.5           # one full trot cycle [s]
    duty: float = 0.5
    step_height: float = 0.030
    # Fraction of the swing at each end in which the foot moves with the ground (vertical in the
    # world frame): it keeps the stance velocity while lifting and matches it again before touchdown.
    # Before, the foot stopped relative to the body at lift-off, so it was pulled forward over the
    # ground while still low; on the real robot (2027-01-02) the trailing legs dragged.
    swing_vertical_fraction: float = 0.15
    max_vx: float = 0.15          # [m/s]
    max_vy: float = 0.08
    max_wz: float = 0.8           # [rad/s]
    max_accel: float = 0.5        # [m/s^2]
    max_ang_accel: float = 3.0    # [rad/s^2]
    max_pose_xy: float = 0.03     # body shift [m]
    max_pose_z_up: float = 0.015  # height change from stand_height [m]; legs near full stretch
    max_pose_z_down: float = 0.040
    max_pose_rp: float = math.radians(15.0)   # body roll / pitch [rad]
    max_pose_yaw: float = math.radians(15.0)
    pose_rate_lin: float = 0.10   # body pose rate limit [m/s]
    pose_rate_ang: float = 1.0    # body pose rate limit [rad/s]
    max_joint_speed: float = 7.0  # [rad/s], DS3218 no-load ~8 rad/s (0.13 s/60 deg @ 6.8 V)
    gait: str = 'trot'            # one of GAITS
    walking_trot_duty: float = 0.6
    crawl_period: float = 3.0     # full cycle (each foot swings once)
    crawl_swing: float = 0.2      # swing of one foot, fraction of the cycle (< 0.25)
    crawl_sway: float = 0.025     # sideways body shift away from the swinging side [m]
    crawl_max_stride: float = 0.08  # caps the crawl speed: stride = v * stance time [m]
    crawl_sway_rate: float = 0.2  # body sway speed limit [m/s]


@dataclass
class BodyPose:
    """Body pose relative to the standing pose. z = height change (+ = higher)."""
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0

    def as_list(self) -> List[float]:
        return [self.x, self.y, self.z, self.roll, self.pitch, self.yaw]


@dataclass
class GaitOutput:
    joints: List[float]                   # 12 joint angles, JOINT_NAMES order
    feet: List[Vec3]                      # foot targets in the posed body frame (base_link)
    state: str
    clamped: List[bool] = field(default_factory=lambda: [False] * 4)
    ik_failed: List[bool] = field(default_factory=lambda: [False] * 4)  # target out of reach


def validate_gait_params(p: 'GaitParams') -> None:
    """Raise ValueError for values the gait cannot use."""
    if p.gait not in GAITS:
        raise ValueError(f'gait must be one of {GAITS}: {p.gait!r}')
    if not 0.0 < p.period:
        raise ValueError(f'period must be > 0: {p.period}')
    if not 0.0 < p.duty < 1.0:
        raise ValueError(f'duty must be in (0, 1): {p.duty}')
    if not 0.5 <= p.walking_trot_duty < 0.9:
        raise ValueError(f'walking_trot_duty must be in [0.5, 0.9): {p.walking_trot_duty}')
    if not abs(p.body_x_offset) <= 0.03:
        raise ValueError(f'body_x_offset must be within +-0.03 m: {p.body_x_offset}')
    if not 0.0 < p.crawl_period:
        raise ValueError(f'crawl_period must be > 0: {p.crawl_period}')
    if not 0.05 <= p.crawl_swing < 0.25:
        raise ValueError(f'crawl_swing must be in [0.05, 0.25): {p.crawl_swing}')
    if p.crawl_sway < 0.0 or p.crawl_max_stride <= 0.0 or p.crawl_sway_rate <= 0.0:
        raise ValueError('crawl_sway must be >= 0, crawl_max_stride and crawl_sway_rate > 0')


class GaitController:

    def __init__(self, geom: LegGeometry = LegGeometry(), params: GaitParams = GaitParams(),
                 limits: JointLimits = JointLimits()):
        validate_gait_params(params)
        self.g = geom
        self.p = params
        self.pending_gait: Optional[str] = None
        self.sway = 0.0                   # crawl body shift (y, + = left) [m]
        self.limits = limits
        nf = neutral_foot(geom, 1)
        neutral_h = -nf[2]
        self.foot_x = nf[0]  # neutral foot is slightly forward of the hip (2.5 mm in CAD)
        self.stand_height = params.stand_height if params.stand_height else neutral_h
        self.hips = [(fx * params.hip_x, s * params.hip_y, params.hip_z)
                     for fx, s in zip((1, 1, -1, -1), LEG_SIDE)]
        self.state = 'stand_up'
        self.t_state = 0.0
        self.height = params.sit_height
        self.x_offset = 0.0               # current part of body_x_offset [m]
        self.phase = 0.0
        self.vel = [0.0, 0.0, 0.0]        # smoothed vx, vy, wz
        self.pose = BodyPose()            # smoothed body pose
        self.odom = [0.0, 0.0, 0.0]       # dead-reckoned x, y, yaw (from the command)
        self.feet = [self._nominal(i) for i in range(4)]
        self.swinging = [False] * 4
        self.lift_off = list(self.feet)
        self.stop_crossings = 0
        self.last_joints: Optional[List[float]] = None

    # ------------------------------------------------------------------ public
    @property
    def gait(self) -> str:
        return self.p.gait

    def set_gait(self, gait: str) -> bool:
        """Switch the gait. Applied now if not walking (returns True), else at the next stop."""
        if gait not in GAITS:
            raise ValueError(f'gait must be one of {GAITS}: {gait!r}')
        if self.state == 'walk':
            self.pending_gait = None if gait == self.p.gait else gait
            return False
        self.pending_gait = None
        self.p = dataclasses.replace(self.p, gait=gait)  # params may be a shared default
        return True

    def update(self, dt: float, cmd: Sequence[float], pose: BodyPose = BodyPose()) -> GaitOutput:
        """Advance by dt seconds. cmd = (vx [m/s], vy [m/s], wz [rad/s]) in the body frame."""
        self._dt = dt
        target = self._clamp_cmd(cmd)
        if self.state == 'stand_up':
            target = [0.0, 0.0, 0.0]
            self.t_state += dt
            a = min(self.t_state / self.p.stand_up_time, 1.0) if self.p.stand_up_time > 0 else 1.0
            s = 0.5 - 0.5 * math.cos(math.pi * a)
            self.height = self.p.sit_height + (self.stand_height - self.p.sit_height) * s
            self.x_offset = self.p.body_x_offset * s
            self.feet = [self._nominal(i) for i in range(4)]
            if a >= 1.0:
                self.state = 'stand'
        self._smooth_vel(dt, target)
        self._smooth_pose(dt, pose if self.state != 'stand_up' else BodyPose())

        moving = any(abs(v) > 1e-6 for v in target) or any(abs(v) > 1e-6 for v in self.vel)
        if self.state == 'stand' and moving:
            self.state = 'walk'
            # crawl: start in the four-foot phase before RL lifts, so the body sways first
            self.phase = 1.0 - self._crawl_gap() if self.p.gait == 'crawl' else 0.0
            self.swinging = [False] * 4
            self.stop_crossings = 0
        if self.state == 'walk':
            self._step(dt, moving)
        if self.state != 'walk' and self.pending_gait is not None:
            self.set_gait(self.pending_gait)
        self._update_sway(dt)

        c, s = math.cos(self.odom[2]), math.sin(self.odom[2])
        self.odom[0] += (c * self.vel[0] - s * self.vel[1]) * dt
        self.odom[1] += (s * self.vel[0] + c * self.vel[1]) * dt
        self.odom[2] += self.vel[2] * dt
        return self._solve()

    def joint_names(self) -> List[str]:
        return list(JOINT_NAMES)

    # --------------------------------------------------------------- internals
    def _nominal(self, i: int) -> Vec3:
        hx, hy, hz = self.hips[i]
        return (hx + self.foot_x, hy + LEG_SIDE[i] * self.g.roll_to_pitch_y, hz - self.height)

    def _clamp_cmd(self, cmd: Sequence[float]) -> List[float]:
        p = self.p
        vx, vy, wz = (float(v) if math.isfinite(v) else 0.0 for v in cmd)
        r = 1.0
        if p.gait == 'crawl' and p.max_vx > 0.0:
            # a stance foot travels v * stance time: keep the stride within crawl_max_stride
            t_stance = (1.0 - p.crawl_swing) * p.crawl_period
            r = min(1.0, p.crawl_max_stride / t_stance / p.max_vx)
        return [_clip(vx, -p.max_vx * r, p.max_vx * r), _clip(vy, -p.max_vy * r, p.max_vy * r),
                _clip(wz, -p.max_wz * r, p.max_wz * r)]

    def _crawl_gap(self) -> float:
        """Length of each four-foot (body sway) phase of the crawl, fraction of the cycle."""
        return (1.0 - 4.0 * self.p.crawl_swing) / 2.0

    def _schedule(self) -> Tuple[float, Tuple[float, ...], float]:
        """(cycle time, swing start phase per leg, swing length as a fraction of the cycle)."""
        p = self.p
        if p.gait == 'crawl':
            w, g = p.crawl_swing, self._crawl_gap()
            starts = [0.0] * 4
            for k, leg in enumerate(CRAWL_ORDER):  # RL, FL | gap | RR, FR | gap
                starts[leg] = k * w + (g if k >= 2 else 0.0)
            return p.crawl_period, tuple(starts), w
        duty = p.walking_trot_duty if p.gait == 'walking_trot' else p.duty
        # old form: swing while (phase + TROT_OFFSET) % 1 >= duty
        return p.period, tuple((duty - o) % 1.0 for o in TROT_OFFSET), 1.0 - duty

    def _sway_target(self) -> float:
        """Crawl body shift for the current phase: right while the left legs swing."""
        p = self.p
        if self.state != 'walk' or p.gait != 'crawl':
            return 0.0
        w, g = p.crawl_swing, self._crawl_gap()
        ph = self.phase
        a = p.crawl_sway
        if ph < 2 * w:
            return -a
        if ph < 2 * w + g:                 # move left
            s = (ph - 2 * w) / g
            return -a * math.cos(math.pi * s)
        if ph < 4 * w + g:
            return a
        s = (ph - 4 * w - g) / g           # move right
        return a * math.cos(math.pi * s)

    def _update_sway(self, dt: float) -> None:
        d = self.p.crawl_sway_rate * dt
        self.sway += _clip(self._sway_target() - self.sway, -d, d)

    def _smooth_vel(self, dt: float, target: Sequence[float]) -> None:
        steps = (self.p.max_accel * dt, self.p.max_accel * dt, self.p.max_ang_accel * dt)
        self.vel = [v + _clip(t - v, -d, d) for v, t, d in zip(self.vel, target, steps)]

    def _smooth_pose(self, dt: float, pose: BodyPose) -> None:
        p = self.p
        lo = [-p.max_pose_xy, -p.max_pose_xy, -p.max_pose_z_down, -p.max_pose_rp, -p.max_pose_rp,
              -p.max_pose_yaw]
        hi = [p.max_pose_xy, p.max_pose_xy, p.max_pose_z_up, p.max_pose_rp, p.max_pose_rp,
              p.max_pose_yaw]
        rate = [p.pose_rate_lin] * 3 + [p.pose_rate_ang] * 3
        cur = self.pose.as_list()
        out = []
        for c, t, a, b, r in zip(cur, pose.as_list(), lo, hi, rate):
            t = _clip(t if math.isfinite(t) else 0.0, a, b)
            out.append(c + _clip(t - c, -r * dt, r * dt))
        self.pose = BodyPose(*out)

    def _foot_vel(self, p: Vec3) -> Tuple[float, float]:
        """Velocity of a ground-fixed point seen from the moving body (planar)."""
        vx, vy, wz = self.vel
        return (-(vx - wz * p[1]), -(vy + wz * p[0]))

    def _step(self, dt: float, moving: bool) -> None:
        p = self.p
        period, starts, w = self._schedule()
        old = self.phase
        self.phase = (self.phase + dt / period) % 1.0
        crossed = (old < 0.5 <= self.phase) or (self.phase < old)
        if moving:
            self.stop_crossings = 0
        elif crossed:
            self.stop_crossings += 1

        t_stance = (1.0 - w) * period
        for i in range(4):
            local = (self.phase - starts[i]) % 1.0
            swing = local < w
            nom = self._nominal(i)
            if swing:
                if not self.swinging[i]:
                    self.lift_off[i] = self.feet[i]
                s = local / w
                fv = self._foot_vel(nom)
                touch = (nom[0] - fv[0] * t_stance / 2, nom[1] - fv[1] * t_stance / 2)
                d = min(max(p.swing_vertical_fraction, 0.0), 0.45)
                t_sw = w * period
                t_edge = d * t_sw   # time of each ground-speed segment
                p0 = self.lift_off[i]
                pa = (p0[0] + fv[0] * t_edge, p0[1] + fv[1] * t_edge)        # end of the lift
                pb = (touch[0] - fv[0] * t_edge, touch[1] - fv[1] * t_edge)  # start of set-down
                if s < d:
                    xy = (p0[0] + fv[0] * s * t_sw, p0[1] + fv[1] * s * t_sw)
                elif s <= 1.0 - d:
                    sh = (s - d) / (1.0 - 2.0 * d)
                    b = sh * sh * (3.0 - 2.0 * sh)  # cubic Bezier with control points pa, pa, pb, pb
                    xy = (pa[0] + (pb[0] - pa[0]) * b, pa[1] + (pb[1] - pa[1]) * b)
                else:
                    te = (s - (1.0 - d)) * t_sw
                    xy = (pb[0] + fv[0] * te, pb[1] + fv[1] * te)
                # Quartic bump (was a 6th-power one that stayed below 1.5 mm for the first 10 %)
                lift = p.step_height * 16.0 * (s * (1.0 - s)) ** 2
                self.feet[i] = (xy[0], xy[1], nom[2] + lift)
            else:
                f = self.feet[i]
                fv = self._foot_vel(f)
                self.feet[i] = (f[0] + fv[0] * dt, f[1] + fv[1] * dt, nom[2])
            self.swinging[i] = swing

        if self.stop_crossings >= 2:
            home = all(math.dist(self.feet[i], self._nominal(i)) < 2e-3 for i in range(4))
            if home or self.stop_crossings >= 4:
                self.state = 'stand'
                self.feet = [self._nominal(i) for i in range(4)]
                self.swinging = [False] * 4

    def _solve(self) -> GaitOutput:
        q = self.pose
        rot = _rpy_matrix(q.roll, q.pitch, q.yaw)
        joints: List[float] = []
        posed: List[Vec3] = []
        clamped = [False] * 4
        failed = [False] * 4
        for i in range(4):
            f = self.feet[i]
            d = (f[0] - q.x - self.x_offset, f[1] - q.y - self.sway, f[2] - q.z)
            # foot in the posed body frame = R^T (foot - t)
            fb = tuple(sum(rot[r][k] * d[r] for r in range(3)) for k in range(3))
            posed.append(fb)
            hx, hy, hz = self.hips[i]
            ik = self._reachable_ik(i, (fb[0] - hx, fb[1] - hy, fb[2] - hz))
            if ik is None:
                failed[i] = True
                prev = self.last_joints or [0.0] * 12
                joints.extend(prev[3 * i:3 * i + 3])
                continue
            failed[i] = ik[1]
            ik = ik[0]
            qj, clamped[i] = self.limits.clamp(LEG_FRONT[i], LEG_SIDE[i],
                                               ik_to_joint(self.g, ik))
            joints.extend(qj)
        if self.last_joints is not None:
            # Servo speed limit: never ask for a jump the DS3218 cannot follow.
            d = self.p.max_joint_speed * self._dt
            joints = [a + _clip(b - a, -d, d) for a, b in zip(self.last_joints, joints)]
        self.last_joints = joints
        return GaitOutput(joints, posed, self.state, clamped, failed)

    def _reachable_ik(self, i: int, foot: Vec3):
        """IK for foot (hip frame). Out of reach: pull the foot towards the nominal foot until
        it is reachable instead of freezing the leg. Returns (angles, True if pulled) or None."""
        ik = inverse_kinematics(self.g, LEG_SIDE[i], foot)
        if ik is not None:
            return ik, False
        hx, hy, hz = self.hips[i]
        nom = self._nominal(i)
        home = (nom[0] - hx, nom[1] - hy, nom[2] - hz)
        lo, hi = 0.0, 1.0  # fraction of the way from home to foot
        best = inverse_kinematics(self.g, LEG_SIDE[i], home)
        if best is None:
            return None
        for _ in range(20):
            mid = 0.5 * (lo + hi)
            q = inverse_kinematics(self.g, LEG_SIDE[i],
                                   tuple(h + (f - h) * mid for h, f in zip(home, foot)))
            if q is None:
                hi = mid
            else:
                lo, best = mid, q
        return best, True


def _rpy_matrix(roll: float, pitch: float, yaw: float):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def _clip(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else hi if v > hi else v
