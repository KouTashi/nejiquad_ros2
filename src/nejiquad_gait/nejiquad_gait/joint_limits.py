"""Software joint limits for NejiQuad (joint angles, neutral = 0).

Ranges are the Fusion assembly limits in the URDF sign convention (all axes +x / +y, so left and
right legs share the same numbers; the right-leg servo reversal lives in calibration.yaml):
- hip roll: +-60 deg (positive = foot moves +y, i.e. outward for left legs, inward for right legs).
  +-60 since the ext20 U plates (2026-12-12; was +-25).
- hip pitch: front legs -60..+60 deg, rear legs -75..+60 deg (positive = foot swings backward)
- knee: -60 (fold) .. +45 (extend) deg

Front-leg interference (Fusion, C body = Quadruped_v1_assembly_C, 2026-12-12): with the roll more
than 30 deg outward and the pitch swung backward more than 30 deg, the front leg hits the front of
the wide centre section. User choice: limit it in software. The allowed backward pitch of the front
legs shrinks linearly from the normal limit at ``front_clash_roll_start`` outward roll to
``front_back_pitch_at_clash`` at ``front_clash_roll`` and stays there (conservative: below 30 deg
outward roll nothing collides). The older clash (roll 25 deg + back swing 40 deg, 2026-12-09) is
gone with the ext20 U plates.
TODO: confirm on hardware that "backward" in Fusion is positive pitch here.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Tuple

Angles = Tuple[float, float, float]


@dataclass(frozen=True)
class JointLimits:
    roll: float = math.radians(60.0)
    front_pitch: Tuple[float, float] = (math.radians(-60.0), math.radians(60.0))
    rear_pitch: Tuple[float, float] = (math.radians(-75.0), math.radians(60.0))
    knee: Tuple[float, float] = (math.radians(-60.0), math.radians(45.0))
    front_clash_roll_start: float = math.radians(20.0)
    front_clash_roll: float = math.radians(30.0)       # outward roll where the clash can start
    front_back_pitch_at_clash: float = math.radians(30.0)
    margin: float = math.radians(2.0)  # keep away from the mechanical stops

    def pitch_range(self, front: bool, side: int, roll: float) -> Tuple[float, float]:
        lo, hi = self.front_pitch if front else self.rear_pitch
        if front:
            outward = max(0.0, side * roll)
            span = self.front_clash_roll - self.front_clash_roll_start
            a = min(max((outward - self.front_clash_roll_start) / span, 0.0), 1.0)
            hi = min(hi, hi + (self.front_back_pitch_at_clash - hi) * a)
        return lo, hi

    def clamp(self, front: bool, side: int, q: Angles) -> Tuple[Angles, bool]:
        """Clamp joint angles q. Returns (clamped, True if anything was changed)."""
        m = self.margin
        roll = _clip(q[0], -self.roll + m, self.roll - m)
        lo, hi = self.pitch_range(front, side, roll)
        pitch = _clip(q[1], lo + m, hi - m)
        knee = _clip(q[2], self.knee[0] + m, self.knee[1] - m)
        out = (roll, pitch, knee)
        return out, any(abs(a - b) > 1e-9 for a, b in zip(out, q))

    def within(self, front: bool, side: int, q: Angles) -> bool:
        return not self.clamp(front, side, q)[1]


def _clip(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else hi if v > hi else v
