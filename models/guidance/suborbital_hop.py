"""Suborbital hop mission state machine."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from core.navigation import GuidanceCommand, GuidanceInterface
from core.state import State
from models.guidance.gravity_turn import GravityTurnGuidance
from models.guidance.hold_attitude import HoldAttitudeGuidance
from models.guidance.pitch_kickover import PitchKickoverGuidance
from models.guidance.roll_program import RollProgramGuidance


@dataclass
class SuborbitalHopGuidance(GuidanceInterface):
    t_roll: float = 3.0
    t_kickover: float = 6.0
    kickover_duration: float = 4.0
    kickover_target_pitch_deg: float = 45.0
    launch_azimuth_deg: float = 90.0
    target_roll_deg: float = 0.0
    burn_time_s: float = 75.0
    _phase: str = field(default="vertical", init=False)

    def __post_init__(self) -> None:
        yaw = np.radians(self.launch_azimuth_deg)
        roll = np.radians(self.target_roll_deg)
        pitch_end = np.radians(self.kickover_target_pitch_deg)
        self._hold = HoldAttitudeGuidance(yaw_rad=yaw, roll_rad=0.0)
        self._roll = RollProgramGuidance(target_roll_rad=roll, yaw_rad=yaw)
        self._kick = PitchKickoverGuidance(
            t_start=self.t_kickover,
            duration=self.kickover_duration,
            pitch_end_rad=pitch_end,
            yaw_rad=yaw,
            roll_rad=roll,
        )
        self._gt = GravityTurnGuidance(yaw_rad=yaw, roll_rad=roll)

    @property
    def phase(self) -> str:
        return self._phase

    def compute(self, state: State, t: float) -> GuidanceCommand:
        burning = t < self.burn_time_s
        if not burning:
            self._phase = "coast"
            # Hold current gravity-turn pitch command loosely
            cmd = self._gt.compute(state, t)
            cmd.phase = "coast"
            cmd.throttle = 0.0
            return cmd

        if t < self.t_roll:
            self._phase = "vertical"
            return self._hold.compute(state, t)
        if t < self.t_kickover:
            self._phase = "roll"
            return self._roll.compute(state, t)
        if t < self.t_kickover + self.kickover_duration:
            self._phase = "kickover"
            return self._kick.compute(state, t)

        self._phase = "gravity_turn"
        return self._gt.compute(state, t)


def load_mission(path: str | Path, burn_time_s: float | None = None) -> SuborbitalHopGuidance:
    with open(path, encoding="utf-8") as f:
        cfg: dict[str, Any] = yaml.safe_load(f)
    m = cfg.get("mission", cfg)
    return SuborbitalHopGuidance(
        t_roll=float(m.get("t_roll", 3.0)),
        t_kickover=float(m.get("t_kickover", 6.0)),
        kickover_duration=float(m.get("kickover_duration", 4.0)),
        kickover_target_pitch_deg=float(m.get("kickover_target_pitch_deg", 45.0)),
        launch_azimuth_deg=float(m.get("launch_azimuth_deg", 90.0)),
        target_roll_deg=float(m.get("target_roll_deg", 0.0)),
        burn_time_s=float(burn_time_s if burn_time_s is not None else m.get("burn_time_s", 75.0)),
    )
