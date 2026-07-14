"""Vehicle definition loaded from YAML."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
import yaml
from numpy.typing import NDArray

from models.aero.analytical_coeffs import AeroForces, AnalyticalAero
from models.propulsion.solid_motor import SolidMotor, ThrustOutput


@dataclass
class Vehicle:
    """Configurable sounding-rocket vehicle."""

    name: str
    dry_mass_kg: float
    propellant_mass_kg: float
    inertia_dry: NDArray[np.float64]  # principal Ixx, Iyy, Izz
    body_diameter_m: float
    body_length_m: float
    cg_offset_m: float
    aero: AnalyticalAero
    propulsion: SolidMotor
    _propellant_remaining: float = field(init=False)

    def __post_init__(self) -> None:
        self._propellant_remaining = self.propellant_mass_kg
        self.propulsion.propellant_mass_kg = self.propellant_mass_kg
        self._control_moment_body = np.zeros(3, dtype=np.float64)

    @property
    def mass(self) -> float:
        return self.dry_mass_kg + self._propellant_remaining

    @property
    def propellant_remaining(self) -> float:
        return self._propellant_remaining

    def inertia(self) -> NDArray[np.float64]:
        """Diagonal inertia tensor; scales lightly with propellant fraction."""
        frac = self._propellant_remaining / max(self.propellant_mass_kg, 1e-9)
        # Propellant adds ~20% of dry inertia when full (rough)
        scale = 1.0 + 0.2 * frac
        I = self.inertia_dry * scale
        return np.diag(I)

    def burn(self, mdot: float, dt: float) -> None:
        dm = mdot * dt
        self._propellant_remaining = max(0.0, self._propellant_remaining - dm)

    def set_control_moment(self, moment_body: NDArray[np.float64]) -> None:
        """Ideal body-frame control torque [N·m] from the autopilot."""
        self._control_moment_body = np.asarray(moment_body, dtype=np.float64).copy()

    def control_moment(self) -> NDArray[np.float64]:
        return self._control_moment_body

    def set_actuators(
        self,
        fin_pitch_rad: float = 0.0,
        fin_yaw_rad: float = 0.0,
        gimbal_pitch_rad: float = 0.0,
        gimbal_yaw_rad: float = 0.0,
    ) -> None:
        """Legacy actuator hooks (unused by ideal moment controller)."""
        self.propulsion.gimbal_pitch_rad = gimbal_pitch_rad
        self.propulsion.gimbal_yaw_rad = gimbal_yaw_rad
        self._fin_pitch = fin_pitch_rad
        self._fin_yaw = fin_yaw_rad

    def thrust(self, t: float) -> ThrustOutput:
        return self.propulsion.evaluate(t)

    def aero_forces(
        self,
        velocity_body: NDArray[np.float64],
        omega_body: NDArray[np.float64],
        density: float,
        speed_of_sound: float,
    ) -> AeroForces:
        # Forces only for translational aero; attitude is handled by ideal moments.
        result = self.aero.evaluate(velocity_body, omega_body, density, speed_of_sound)
        result.moment_body = np.zeros(3, dtype=np.float64)
        return result

    def reset(self) -> None:
        self._propellant_remaining = self.propellant_mass_kg
        self.set_control_moment(np.zeros(3, dtype=np.float64))
        self.set_actuators(0.0, 0.0, 0.0, 0.0)


def load_vehicle(path: str | Path) -> Vehicle:
    with open(path, encoding="utf-8") as f:
        cfg: dict[str, Any] = yaml.safe_load(f)

    v = cfg["vehicle"]
    a = cfg.get("aero", {})
    p = cfg.get("propulsion", {})

    aero = AnalyticalAero(
        Cd0=float(a.get("Cd0", 0.35)),
        Cd_alpha=float(a.get("Cd_alpha", 0.05)),
        Cl_alpha=float(a.get("Cl_alpha", 2.5)),
        Cm_alpha=float(a.get("Cm_alpha", -1.2)),
        Cn_beta=float(a.get("Cn_beta", -1.2)),
        Cl_p=float(a.get("Cl_p", -0.5)),
        Cm_q=float(a.get("Cm_q", -2.0)),
        Cn_r=float(a.get("Cn_r", -2.0)),
        ref_area_m2=float(a.get("ref_area_m2", 0.0707)),
        ref_length_m=float(a.get("ref_length_m", v.get("body_length_m", 5.0))),
    )
    motor = SolidMotor(
        thrust_vacuum_n=float(p.get("thrust_n", 10000.0)),
        burn_time_s=float(p.get("burn_time_s", 75.0)),
        propellant_mass_kg=float(v["propellant_mass_kg"]),
        isp_s=float(p.get("isp_s", 220.0)),
        thrust_offset_body=np.array(p.get("thrust_offset_body", [0.0, 0.0, -2.0]), dtype=np.float64),
    )
    return Vehicle(
        name=str(v.get("name", "vehicle")),
        dry_mass_kg=float(v["dry_mass_kg"]),
        propellant_mass_kg=float(v["propellant_mass_kg"]),
        inertia_dry=np.array(v["inertia_dry"], dtype=np.float64),
        body_diameter_m=float(v.get("body_diameter_m", 0.3)),
        body_length_m=float(v.get("body_length_m", 5.0)),
        cg_offset_m=float(v.get("cg_offset_m", 2.5)),
        aero=aero,
        propulsion=motor,
    )
