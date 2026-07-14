"""Phase 2: smooth pitch kickover from vertical toward target pitch."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from core.navigation import GuidanceCommand, GuidanceInterface
from core.state import State


def _smoothstep(x: float) -> float:
    x = float(np.clip(x, 0.0, 1.0))
    return x * x * (3.0 - 2.0 * x)


@dataclass
class PitchKickoverGuidance(GuidanceInterface):
    t_start: float
    duration: float
    pitch_start_rad: float = np.pi / 2.0
    pitch_end_rad: float = np.radians(45.0)
    yaw_rad: float = np.pi / 2.0
    roll_rad: float = 0.0

    def compute(self, state: State, t: float) -> GuidanceCommand:
        u = _smoothstep((t - self.t_start) / max(self.duration, 1e-6))
        pitch = self.pitch_start_rad + u * (self.pitch_end_rad - self.pitch_start_rad)
        return GuidanceCommand(
            pitch_rad=pitch,
            yaw_rad=self.yaw_rad,
            roll_rad=self.roll_rad,
            phase="kickover",
        )
