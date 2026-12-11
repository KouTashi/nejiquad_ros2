"""Kinematics of one 3-DOF NejiQuad leg.

Joints: hip_roll (about x) -> hip_pitch (about y) -> knee (about y).
At zero angles the thigh and shank point straight down (-z) from the pitch axis.
Coordinates are in the hip (roll joint) frame, metres and radians.

TODO: add the neutral-pose offsets and the 20 deg roll-axis tilt from the Fusion model.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Tuple

Vec3 = Tuple[float, float, float]
Angles = Tuple[float, float, float]  # roll, pitch, knee


@dataclass(frozen=True)
class LegGeometry:
    roll_to_pitch_y: float = 0.040  # lateral offset roll axis -> pitch axis (outward)
    thigh: float = 0.100
    shank: float = 0.110


def forward_kinematics(g: LegGeometry, side: int, q: Angles) -> Vec3:
    """Foot position for joint angles q. side = +1 for left legs, -1 for right."""
    roll, pitch, knee = q
    d = side * g.roll_to_pitch_y
    xr = -(g.thigh * math.sin(pitch) + g.shank * math.sin(pitch + knee))
    h = g.thigh * math.cos(pitch) + g.shank * math.cos(pitch + knee)
    c, s = math.cos(roll), math.sin(roll)
    return (xr, d * c + h * s, d * s - h * c)


def inverse_kinematics(g: LegGeometry, side: int, foot: Vec3) -> Optional[Angles]:
    """Joint angles reaching foot (knee bends backward, knee <= 0). None if out of reach."""
    x, y, z = foot
    d = side * g.roll_to_pitch_y
    r2 = y * y + z * z
    if r2 < d * d:
        return None
    h = math.sqrt(r2 - d * d)
    roll = math.atan2(z, y) - math.atan2(-h, d)
    roll = math.atan2(math.sin(roll), math.cos(roll))

    c3 = (x * x + h * h - g.thigh ** 2 - g.shank ** 2) / (2.0 * g.thigh * g.shank)
    if c3 < -1.0 or c3 > 1.0:
        return None
    knee = -math.acos(c3)
    pitch = math.atan2(-x, h) - math.atan2(g.shank * math.sin(knee),
                                            g.thigh + g.shank * math.cos(knee))
    return (roll, pitch, knee)
