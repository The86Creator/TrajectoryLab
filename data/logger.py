"""CSV logger for Godot visualization and analysis."""

from __future__ import annotations

import csv
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray

from core.environment import (
    MU_EARTH,
    ecef_to_geodetic,
    eci_to_ecef,
    ned_basis,
    velocity_eci_to_ecef,
)
from core.state import State, euler_zyx_from_quaternion


def osculating_elements(
    r_eci: NDArray[np.float64],
    v_eci: NDArray[np.float64],
) -> dict[str, float]:
    """Classical osculating orbital elements from ECI r, v."""
    r = float(np.linalg.norm(r_eci))
    v = float(np.linalg.norm(v_eci))
    eps = 0.5 * v * v - MU_EARTH / r
    if abs(eps) < 1e-12:
        sma = np.inf
    else:
        sma = -MU_EARTH / (2.0 * eps)

    h_vec = np.cross(r_eci, v_eci)
    h = float(np.linalg.norm(h_vec))
    n_vec = np.cross(np.array([0.0, 0.0, 1.0]), h_vec)
    n = float(np.linalg.norm(n_vec))

    e_vec = ((v * v - MU_EARTH / r) * r_eci - np.dot(r_eci, v_eci) * v_eci) / MU_EARTH
    ecc = float(np.linalg.norm(e_vec))

    inc = float(np.arccos(np.clip(h_vec[2] / max(h, 1e-12), -1.0, 1.0)))

    if n > 1e-12:
        raan = float(np.arccos(np.clip(n_vec[0] / n, -1.0, 1.0)))
        if n_vec[1] < 0:
            raan = 2.0 * np.pi - raan
    else:
        raan = 0.0

    if n > 1e-12 and ecc > 1e-8:
        argp = float(np.arccos(np.clip(np.dot(n_vec, e_vec) / (n * ecc), -1.0, 1.0)))
        if e_vec[2] < 0:
            argp = 2.0 * np.pi - argp
    else:
        argp = 0.0

    if ecc > 1e-8:
        nu = float(np.arccos(np.clip(np.dot(e_vec, r_eci) / (ecc * r), -1.0, 1.0)))
        if np.dot(r_eci, v_eci) < 0:
            nu = 2.0 * np.pi - nu
    else:
        nu = 0.0

    if np.isfinite(sma) and ecc < 1.0:
        apogee = sma * (1.0 + ecc)
        perigee = sma * (1.0 - ecc)
    elif np.isfinite(sma) and ecc >= 1.0:
        perigee = -sma * (ecc - 1.0) if sma < 0 else sma * (1.0 - ecc)
        apogee = float("nan")
    else:
        apogee = float("nan")
        perigee = float("nan")

    return {
        "sma_m": float(sma) if np.isfinite(sma) else float("nan"),
        "ecc": ecc,
        "inc_deg": float(np.degrees(inc)),
        "raan_deg": float(np.degrees(raan)),
        "argp_deg": float(np.degrees(argp)),
        "nu_deg": float(np.degrees(nu)),
        "apogee_m": float(apogee) if np.isfinite(apogee) else float("nan"),
        "perigee_m": float(perigee) if np.isfinite(perigee) else float("nan"),
        "specific_energy_j_kg": float(eps),
    }


COLUMNS = [
    "time_s",
    "pos_ecef_x", "pos_ecef_y", "pos_ecef_z",
    "vel_ecef_x", "vel_ecef_y", "vel_ecef_z",
    "pos_eci_x", "pos_eci_y", "pos_eci_z",
    "vel_eci_x", "vel_eci_y", "vel_eci_z",
    "quat_w", "quat_x", "quat_y", "quat_z",
    "euler_roll", "euler_pitch", "euler_yaw",
    "omega_x", "omega_y", "omega_z",
    "altitude_m", "lat_deg", "lon_deg", "ground_range_m",
    "mach", "q_bar_pa", "alpha_deg", "beta_deg",
    "mass_kg", "thrust_n", "thrust_mdot_kg_s",
    "fin_pitch_deg", "fin_yaw_deg", "gimbal_pitch_deg", "gimbal_yaw_deg",
    "guidance_phase", "cmd_pitch_deg", "cmd_yaw_deg", "cmd_roll_deg",
    "accel_body_x", "accel_body_y", "accel_body_z",
    "drag_n", "lift_n", "side_force_n",
    "sma_m", "ecc", "inc_deg", "raan_deg", "argp_deg", "nu_deg",
    "apogee_m", "perigee_m", "specific_energy_j_kg",
]


@dataclass
class Logger:
    path: Path
    _rows: list[dict[str, Any]] = field(default_factory=list, init=False)
    _file: Any = field(default=None, init=False)
    _writer: Any = field(default=None, init=False)

    def open(self) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._file = open(self.path, "w", newline="", encoding="utf-8")
        self._writer = csv.DictWriter(self._file, fieldnames=COLUMNS)
        self._writer.writeheader()

    def close(self) -> None:
        if self._file is not None:
            self._file.close()
            self._file = None

    def log(self, row: dict[str, Any]) -> None:
        out = {c: row.get(c, "") for c in COLUMNS}
        if self._writer is None:
            self._rows.append(out)
        else:
            self._writer.writerow(out)

    def log_state(
        self,
        state: State,
        *,
        phase: str = "",
        cmd_pitch_deg: float = 0.0,
        cmd_yaw_deg: float = 0.0,
        cmd_roll_deg: float = 0.0,
        fin_pitch_deg: float = 0.0,
        fin_yaw_deg: float = 0.0,
        gimbal_pitch_deg: float = 0.0,
        gimbal_yaw_deg: float = 0.0,
        mach: float = 0.0,
        q_bar_pa: float = 0.0,
        alpha_deg: float = 0.0,
        beta_deg: float = 0.0,
        thrust_n: float = 0.0,
        mdot: float = 0.0,
        accel_body: NDArray[np.float64] | None = None,
        drag_n: float = 0.0,
        lift_n: float = 0.0,
        side_force_n: float = 0.0,
        ground_range_m: float = 0.0,
    ) -> None:
        t = state.time
        r_ecef = eci_to_ecef(state.position_eci, t)
        v_ecef = velocity_eci_to_ecef(state.position_eci, state.velocity_eci, t)
        lat, lon, alt = ecef_to_geodetic(r_ecef)
        euler = euler_zyx_from_quaternion(state.quaternion)
        elems = osculating_elements(state.position_eci, state.velocity_eci)
        ab = accel_body if accel_body is not None else np.zeros(3)

        self.log(
            {
                "time_s": t,
                "pos_ecef_x": r_ecef[0],
                "pos_ecef_y": r_ecef[1],
                "pos_ecef_z": r_ecef[2],
                "vel_ecef_x": v_ecef[0],
                "vel_ecef_y": v_ecef[1],
                "vel_ecef_z": v_ecef[2],
                "pos_eci_x": state.position_eci[0],
                "pos_eci_y": state.position_eci[1],
                "pos_eci_z": state.position_eci[2],
                "vel_eci_x": state.velocity_eci[0],
                "vel_eci_y": state.velocity_eci[1],
                "vel_eci_z": state.velocity_eci[2],
                "quat_w": state.quaternion[0],
                "quat_x": state.quaternion[1],
                "quat_y": state.quaternion[2],
                "quat_z": state.quaternion[3],
                "euler_roll": euler[0],
                "euler_pitch": euler[1],
                "euler_yaw": euler[2],
                "omega_x": state.angular_velocity_body[0],
                "omega_y": state.angular_velocity_body[1],
                "omega_z": state.angular_velocity_body[2],
                "altitude_m": alt,
                "lat_deg": np.degrees(lat),
                "lon_deg": np.degrees(lon),
                "ground_range_m": ground_range_m,
                "mach": mach,
                "q_bar_pa": q_bar_pa,
                "alpha_deg": alpha_deg,
                "beta_deg": beta_deg,
                "mass_kg": state.mass,
                "thrust_n": thrust_n,
                "thrust_mdot_kg_s": mdot,
                "fin_pitch_deg": fin_pitch_deg,
                "fin_yaw_deg": fin_yaw_deg,
                "gimbal_pitch_deg": gimbal_pitch_deg,
                "gimbal_yaw_deg": gimbal_yaw_deg,
                "guidance_phase": phase,
                "cmd_pitch_deg": cmd_pitch_deg,
                "cmd_yaw_deg": cmd_yaw_deg,
                "cmd_roll_deg": cmd_roll_deg,
                "accel_body_x": ab[0],
                "accel_body_y": ab[1],
                "accel_body_z": ab[2],
                "drag_n": drag_n,
                "lift_n": lift_n,
                "side_force_n": side_force_n,
                **elems,
            }
        )
