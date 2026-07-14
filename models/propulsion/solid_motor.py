"""Solid rocket motor propulsion model."""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from numpy.typing import NDArray


@dataclass
class ThrustOutput:
    thrust_n: float
    mdot_kg_s: float
    force_body: NDArray[np.float64]
    moment_body: NDArray[np.float64]


@dataclass
class SolidMotor:
    """Constant or piecewise-linear thrust curve along body +z."""

    thrust_vacuum_n: float = 10000.0
    burn_time_s: float = 75.0
    propellant_mass_kg: float = 150.0
    isp_s: float = 220.0
    gimbal_pitch_rad: float = 0.0
    gimbal_yaw_rad: float = 0.0
    # Thrust application point relative to CG (m); negative z = aft of CG
    thrust_offset_body: NDArray[np.float64] = field(
        default_factory=lambda: np.array([0.0, 0.0, -2.0], dtype=np.float64)
    )
    g0: float = 9.80665

    def is_burning(self, t: float) -> bool:
        return 0.0 <= t < self.burn_time_s

    def thrust_magnitude(self, t: float) -> float:
        if not self.is_burning(t):
            return 0.0
        return self.thrust_vacuum_n

    def mass_flow(self, t: float) -> float:
        if not self.is_burning(t) or self.propellant_mass_kg <= 0.0:
            return 0.0
        # Prefer Isp consistency if available
        thrust = self.thrust_magnitude(t)
        if self.isp_s > 0.0:
            return thrust / (self.isp_s * self.g0)
        return self.propellant_mass_kg / self.burn_time_s

    def evaluate(self, t: float) -> ThrustOutput:
        thrust = self.thrust_magnitude(t)
        mdot = self.mass_flow(t)
        # Gimbal: small angles pitch about y, yaw about x
        gp = self.gimbal_pitch_rad
        gy = self.gimbal_yaw_rad
        direction = np.array(
            [np.sin(gy), -np.sin(gp), np.cos(gp) * np.cos(gy)],
            dtype=np.float64,
        )
        direction = direction / max(np.linalg.norm(direction), 1e-12)
        force = thrust * direction
        moment = np.cross(self.thrust_offset_body, force)
        return ThrustOutput(
            thrust_n=thrust,
            mdot_kg_s=mdot,
            force_body=force,
            moment_body=moment,
        )
