"""Analytical aerodynamic coefficient model (v1).

Body frame (rocket):
  +z  nose / thrust axis
  +x  right
  +y  down (right-handed)

Moments about CG:
  Mx  pitch
  My  yaw
  Mz  roll
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray


@dataclass
class AeroForces:
    force_body: NDArray[np.float64]  # N
    moment_body: NDArray[np.float64]  # N·m
    drag_n: float
    lift_n: float
    side_force_n: float
    alpha_rad: float
    beta_rad: float
    mach: float
    q_bar_pa: float


@dataclass
class AnalyticalAero:
    """Cd = Cd0 + Cd_alpha * α²; Cl = Cl_alpha * α; Cm = Cm_alpha * α."""

    Cd0: float = 0.35
    Cd_alpha: float = 0.05
    Cl_alpha: float = 2.5
    Cm_alpha: float = -1.2
    Cn_beta: float = -1.2
    Cy_beta: float = -1.0
    Cl_p: float = -0.5  # roll damping about z
    Cm_q: float = -2.0  # pitch damping about x
    Cn_r: float = -2.0  # yaw damping about y
    ref_area_m2: float = 0.0707
    ref_length_m: float = 5.0

    def evaluate(
        self,
        velocity_body: NDArray[np.float64],
        omega_body: NDArray[np.float64],
        density: float,
        speed_of_sound: float,
    ) -> AeroForces:
        v = float(np.linalg.norm(velocity_body))
        if v < 1e-3 or density <= 0.0:
            z = np.zeros(3, dtype=np.float64)
            return AeroForces(z, z, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

        u, v_y, w = velocity_body
        # y-down: positive alpha (nose up) ⇒ air from +y
        alpha = float(np.arctan2(v_y, max(w, 1e-6)))
        beta = float(np.arctan2(u, max(w, 1e-6)))

        mach = v / max(speed_of_sound, 1.0)
        q_bar = 0.5 * density * v * v
        S = self.ref_area_m2
        L = self.ref_length_m

        Cd = self.Cd0 + self.Cd_alpha * (alpha * alpha + beta * beta)
        Cl = self.Cl_alpha * alpha
        Cy = self.Cy_beta * beta

        drag = q_bar * S * Cd
        lift = q_bar * S * Cl
        side = q_bar * S * Cy

        vel_hat = velocity_body / v
        force_body = (
            -drag * vel_hat
            + np.array([0.0, -lift, 0.0], dtype=np.float64)
            + np.array([-side, 0.0, 0.0], dtype=np.float64)
        )

        # Rates: p=roll(z), q=pitch(x), r=yaw(y)
        p_hat = 0.5 * omega_body[2] * L / v
        q_hat = 0.5 * omega_body[0] * L / v
        r_hat = 0.5 * omega_body[1] * L / v

        # Pitch about x: Cm_alpha < 0 is stabilizing (YAML convention)
        Mx = self.Cm_alpha * alpha + self.Cm_q * q_hat
        # Yaw about y: aircraft-style Cn_beta < 0 in YAML; body-y sense needs a flip
        My = -self.Cn_beta * beta + self.Cn_r * r_hat
        Mz = self.Cl_p * p_hat

        moment_body = q_bar * S * L * np.array([Mx, My, Mz], dtype=np.float64)

        return AeroForces(
            force_body=force_body,
            moment_body=moment_body,
            drag_n=float(drag),
            lift_n=float(lift),
            side_force_n=float(side),
            alpha_rad=alpha,
            beta_rad=beta,
            mach=float(mach),
            q_bar_pa=float(q_bar),
        )
