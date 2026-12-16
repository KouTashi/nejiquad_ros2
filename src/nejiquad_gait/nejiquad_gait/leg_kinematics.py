"""Kinematics of one 3-DOF NejiQuad leg.

Joints: hip_roll (about x) -> hip_pitch (about y) -> knee (about y).
Coordinates are in the hip (roll joint) frame, metres and radians, x forward, y left, z up.

Two angle conventions are used:
- IK angles: zero = thigh and shank pointing straight down. ``forward_kinematics`` and
  ``inverse_kinematics`` use these.
- Joint angles: zero = assembly neutral pose (all servos at 1500 us). URDF, ros2_control and the
  calibration use these. Convert with ``ik_to_joint`` / ``joint_to_ik``.

The neutral pose (all servos 1500 us) is thigh +38.0 deg, knee -72.1 deg (IK angles), checked
against the Fusion assembly Quadruped_v1_assembly_horn1.2 (2026-12-11). With the 114.35 mm shank
the foot cylinder centre is 173.6 mm below the pitch axis (2.5 mm forward); with the 8 mm foot
radius the pitch axis is 181.6 mm above the ground, as in CAD.

Roll axis -> pitch axis (Fusion assembly Quadruped_v1_assembly_C2 = ext20 U plates, 2026-12-17):
the pitch axis is 10 mm below the roll axis, and the leg plane (foot cylinder centre) is 73.2 mm
outward from it. The 20 deg inward tilt of the roll servo does not change the roll axis direction.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Tuple

Vec3 = Tuple[float, float, float]
Angles = Tuple[float, float, float]  # roll, pitch, knee


@dataclass(frozen=True)
class LegGeometry:
    roll_to_pitch_y: float = 0.0732  # roll axis -> leg plane (foot centre), outward (CAD C2)
    roll_to_pitch_z: float = -0.010  # roll axis -> pitch axis, vertical (pitch axis is lower)
    thigh: float = 0.100
    shank: float = 0.11435  # knee axis -> foot cylinder centre (CAD, horn1.2 assembly)
    neutral_pitch: float = math.radians(38.0)   # thigh at the neutral pose (IK angle)
    neutral_knee: float = math.radians(-72.1)   # knee at the neutral pose (IK angle)


def forward_kinematics(g: LegGeometry, side: int, q: Angles) -> Vec3:
    """Foot position for IK angles q. side = +1 for left legs, -1 for right."""
    roll, pitch, knee = q
    d = side * g.roll_to_pitch_y
    xr = -(g.thigh * math.sin(pitch) + g.shank * math.sin(pitch + knee))
    h = g.thigh * math.cos(pitch) + g.shank * math.cos(pitch + knee)
    zz = g.roll_to_pitch_z - h  # foot height in the roll frame before rolling
    c, s = math.cos(roll), math.sin(roll)
    return (xr, d * c - zz * s, d * s + zz * c)


def inverse_kinematics(g: LegGeometry, side: int, foot: Vec3) -> Optional[Angles]:
    """IK angles reaching foot (knee bends backward, knee <= 0). None if out of reach."""
    x, y, z = foot
    d = side * g.roll_to_pitch_y
    r2 = y * y + z * z
    if r2 < d * d:
        return None
    zz = -math.sqrt(r2 - d * d)  # foot height in the roll frame before rolling (below the axis)
    h = g.roll_to_pitch_z - zz      # pitch axis -> foot, along the leg plane
    if h <= 0.0:
        return None
    roll = math.atan2(z, y) - math.atan2(zz, d)
    roll = math.atan2(math.sin(roll), math.cos(roll))

    c3 = (x * x + h * h - g.thigh ** 2 - g.shank ** 2) / (2.0 * g.thigh * g.shank)
    if c3 < -1.0 or c3 > 1.0:
        return None
    knee = -math.acos(c3)
    pitch = math.atan2(-x, h) - math.atan2(g.shank * math.sin(knee),
                                            g.thigh + g.shank * math.cos(knee))
    return (roll, pitch, knee)


def ik_to_joint(g: LegGeometry, q: Angles) -> Angles:
    """IK angles -> joint angles (neutral = 0)."""
    return (q[0], q[1] - g.neutral_pitch, q[2] - g.neutral_knee)


def joint_to_ik(g: LegGeometry, q: Angles) -> Angles:
    """Joint angles (neutral = 0) -> IK angles."""
    return (q[0], q[1] + g.neutral_pitch, q[2] + g.neutral_knee)


def neutral_foot(g: LegGeometry, side: int) -> Vec3:
    """Foot position at the neutral pose (all joints 0)."""
    return forward_kinematics(g, side, joint_to_ik(g, (0.0, 0.0, 0.0)))
