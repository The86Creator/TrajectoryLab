"""Navigation, low-level autopilot, and guidance interface."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field

import numpy as np
from numpy.typing import NDArray

from core.state import State, rotate_eci_to_body


@dataclass
class GuidanceCommand:
    """High-level attitude / thrust command from guidance."""

    pitch_rad: float  # from local horizon (π/2 = vertical)
    yaw_rad: float  # launch azimuth / heading
    roll_rad: float
    throttle: float = 1.0  # 0–1 (solid motors ignore)
    phase: str = ""


@dataclass
class ActuatorCommand:
    """Low-level control output.

    v1 uses an ideal body-frame control moment (ACS / TVC / fins abstracted away).
    Fin/gimbal fields remain for CSV compatibility and future actuator models.
    """

    control_moment_body: NDArray[np.float64] = field(
        default_factory=lambda: np.zeros(3, dtype=np.float64)
    )
    fin_pitch_rad: float = 0.0
    fin_yaw_rad: float = 0.0
    gimbal_pitch_rad: float = 0.0
    gimbal_yaw_rad: float = 0.0


class GuidanceInterface(ABC):
    """Swappable guidance strategy contract."""

    @abstractmethod
    def compute(self, state: State, t: float) -> GuidanceCommand:
        raise NotImplementedError


@dataclass
class PIDGains:
    kp: float
    ki: float
    kd: float
    integral_limit: float = 1.0


@dataclass
class Autopilot:
    """Ideal moment controller: point body +z at a desired ECI direction.

    Control law (body frame):
      att_err  = ẑ × d_des          (small-angle attitude error)
      ω_cmd    = Kp_att · att_err    (rate command; roll channel → 0)
      ω_err    = ω_cmd − ω
      α_cmd    = Kp · ω_err + Ki · ∫ω_err + Kd · d(ω_err)/dt
      M_cmd    = I · α_cmd + ω × (I ω)   (inertia-scaled + gyro feedforward)

    This abstracts fins/ACS/TVC. Atmosphere still applies drag/lift forces, but
    attitude is driven by commanded moments rather than surface aerodynamics.
    """

    att_gains: PIDGains = field(
        default_factory=lambda: PIDGains(kp=2.0, ki=0.0, kd=0.0, integral_limit=0.5)
    )
    rate_gains: PIDGains = field(
        default_factory=lambda: PIDGains(kp=4.0, ki=0.2, kd=0.1, integral_limit=2.0)
    )
    max_rate_rad_s: float = np.radians(30.0)
    max_accel_rad_s2: float = 5.0
    max_moment_nm: float = 5.0e3
    _rate_integral: NDArray[np.float64] = field(
        default_factory=lambda: np.zeros(3, dtype=np.float64), init=False
    )
    _prev_rate_err: NDArray[np.float64] = field(
        default_factory=lambda: np.zeros(3, dtype=np.float64), init=False
    )

    def reset(self) -> None:
        self._rate_integral[:] = 0.0
        self._prev_rate_err[:] = 0.0

    def update(
        self,
        state: State,
        command: GuidanceCommand,
        desired_body_z_eci: NDArray[np.float64],
        dt: float,
        inertia: NDArray[np.float64],
    ) -> ActuatorCommand:
        des_body = rotate_eci_to_body(state.quaternion, desired_body_z_eci)
        n = float(np.linalg.norm(des_body))
        if n < 1e-12:
            return ActuatorCommand()
        des_body = des_body / n

        z_hat = np.array([0.0, 0.0, 1.0], dtype=np.float64)
        # Error rotation vector that aligns +z with desired thrust axis
        att_err = np.cross(z_hat, des_body)

        rate_cmd = self.att_gains.kp * att_err
        rate_cmd[2] = 0.0  # hold roll-rate command at zero
        rate_cmd = np.clip(rate_cmd, -self.max_rate_rad_s, self.max_rate_rad_s)

        rate_err = rate_cmd - state.angular_velocity_body
        # Explicit roll damping toward zero
        rate_err[2] = -state.angular_velocity_body[2]

        self._rate_integral += rate_err * dt
        lim = self.rate_gains.integral_limit
        self._rate_integral = np.clip(self._rate_integral, -lim, lim)

        deriv = (rate_err - self._prev_rate_err) / max(dt, 1e-6)
        self._prev_rate_err = rate_err.copy()

        alpha_cmd = (
            self.rate_gains.kp * rate_err
            + self.rate_gains.ki * self._rate_integral
            + self.rate_gains.kd * deriv
        )
        alpha_cmd = np.clip(alpha_cmd, -self.max_accel_rad_s2, self.max_accel_rad_s2)

        omega = state.angular_velocity_body
        h = inertia @ omega
        # M = I α + ω × h  (Euler equation inverse)
        moment = inertia @ alpha_cmd + np.cross(omega, h)
        moment = np.clip(moment, -self.max_moment_nm, self.max_moment_nm)

        return ActuatorCommand(control_moment_body=moment.astype(np.float64))


def local_vertical_eci(position_eci: NDArray[np.float64], t: float = 0.0) -> NDArray[np.float64]:
    """Geodetic up expressed in ECI."""
    from core.environment import ecef_to_geodetic, eci_to_ecef, earth_rotation_matrix, ned_basis

    r_ecef = eci_to_ecef(position_eci, t)
    lat, lon, _ = ecef_to_geodetic(r_ecef)
    up_ecef = -ned_basis(lat, lon)[2]
    return earth_rotation_matrix(t).T @ up_ecef


def pitch_yaw_to_eci_direction(
    position_eci: NDArray[np.float64],
    pitch_from_horizon_rad: float,
    yaw_azimuth_rad: float,
    east_eci: NDArray[np.float64],
    north_eci: NDArray[np.float64],
    t: float = 0.0,
) -> NDArray[np.float64]:
    """Build desired thrust unit vector from pitch (horizon) and azimuth."""
    up = local_vertical_eci(position_eci, t)
    horiz = np.cos(yaw_azimuth_rad) * north_eci + np.sin(yaw_azimuth_rad) * east_eci
    horiz = horiz / max(np.linalg.norm(horiz), 1e-12)
    direction = np.sin(pitch_from_horizon_rad) * up + np.cos(pitch_from_horizon_rad) * horiz
    return direction / max(np.linalg.norm(direction), 1e-12)
