"""Phase 0: hold a fixed attitude (vertical)."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from core.navigation import GuidanceCommand, GuidanceInterface
from core.state import State


@dataclass
class HoldAttitudeGuidance(GuidanceInterface):
    pitch_rad: float = np.pi / 2.0
    yaw_rad: float = np.pi / 2.0  # east
    roll_rad: float = 0.0

    def compute(self, state: State, t: float) -> GuidanceCommand:
        return GuidanceCommand(
            pitch_rad=self.pitch_rad,
            yaw_rad=self.yaw_rad,
            roll_rad=self.roll_rad,
            phase="vertical",
        )
