"""Phase 3: gravity turn — align thrust with velocity vector."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from core.environment import eci_to_ecef, ecef_to_geodetic, ned_basis, earth_rotation_matrix
from core.navigation import GuidanceCommand, GuidanceInterface, local_vertical_eci
from core.state import State


@dataclass
class GravityTurnGuidance(GuidanceInterface):
    yaw_rad: float = np.pi / 2.0
    roll_rad: float = 0.0
    min_speed_m_s: float = 10.0

    def compute(self, state: State, t: float) -> GuidanceCommand:
        up = local_vertical_eci(state.position_eci, t)
        speed = float(np.linalg.norm(state.velocity_eci))
        if speed < self.min_speed_m_s:
            pitch = np.pi / 2.0
        else:
            v_hat = state.velocity_eci / speed
            # Pitch from local horizon: angle between velocity and local horizontal
            # sin(pitch) = v · up  → pitch = asin(v·up) measured from horizon
            pitch = float(np.arcsin(np.clip(np.dot(v_hat, up), -1.0, 1.0)))
            pitch = float(np.clip(pitch, np.radians(5.0), np.pi / 2.0))

            # Derive yaw from horizontal velocity if available
            r_ecef = eci_to_ecef(state.position_eci, t)
            lat, lon, _ = ecef_to_geodetic(r_ecef)
            ned = ned_basis(lat, lon)
            R = earth_rotation_matrix(t)
            # NED basis in ECI
            north_eci = R.T @ ned[0]
            east_eci = R.T @ ned[1]
            v_h = state.velocity_eci - np.dot(state.velocity_eci, up) * up
            if np.linalg.norm(v_h) > 1.0:
                self.yaw_rad = float(np.arctan2(np.dot(v_h, east_eci), np.dot(v_h, north_eci)))

        return GuidanceCommand(
            pitch_rad=pitch,
            yaw_rad=self.yaw_rad,
            roll_rad=self.roll_rad,
            phase="gravity_turn",
        )
