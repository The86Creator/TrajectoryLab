"""6DOF rigid-body dynamics."""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from numpy.typing import NDArray

from core.environment import OMEGA_EARTH, Environment
from core.state import State, quaternion_derivative, rotate_body_to_eci, rotate_eci_to_body
from models.vehicle import Vehicle


@dataclass
class DynamicsResult:
    force_eci: NDArray[np.float64]
    moment_body: NDArray[np.float64]
    accel_body: NDArray[np.float64]
    alpha_deg: float = 0.0
    beta_deg: float = 0.0
    mach: float = 0.0
    q_bar_pa: float = 0.0
    drag_n: float = 0.0
    lift_n: float = 0.0
    side_force_n: float = 0.0
    thrust_n: float = 0.0
    mdot_kg_s: float = 0.0


def air_relative_velocity_eci(
    position_eci: NDArray[np.float64],
    velocity_eci: NDArray[np.float64],
) -> NDArray[np.float64]:
    """Velocity relative to co-rotating atmosphere (no wind)."""
    omega = np.array([0.0, 0.0, OMEGA_EARTH], dtype=np.float64)
    return velocity_eci - np.cross(omega, position_eci)


@dataclass
class Dynamics:
    """Assemble forces/moments and return state derivatives."""

    vehicle: Vehicle
    environment: Environment
    last_result: DynamicsResult | None = field(default=None, init=False)

    def evaluate(self, state: State) -> DynamicsResult:
        atm = self.environment.atmosphere(state.position_eci, state.time)
        gravity = self.environment.gravity(state.position_eci)

        v_air_eci = air_relative_velocity_eci(state.position_eci, state.velocity_eci)
        v_body = rotate_eci_to_body(state.quaternion, v_air_eci)
        aero = self.vehicle.aero_forces(
            v_body, state.angular_velocity_body, atm.density, atm.speed_of_sound
        )
        thrust = self.vehicle.thrust(state.time)

        force_body = aero.force_body + thrust.force_body
        # Ideal autopilot moments replace fin/ACS actuator models for v1.
        moment_body = (
            aero.moment_body + thrust.moment_body + self.vehicle.control_moment()
        )
        force_eci = rotate_body_to_eci(state.quaternion, force_body) + state.mass * gravity

        accel_eci = force_eci / state.mass
        accel_body = rotate_eci_to_body(state.quaternion, accel_eci)

        result = DynamicsResult(
            force_eci=force_eci,
            moment_body=moment_body,
            accel_body=accel_body,
            alpha_deg=np.degrees(aero.alpha_rad),
            beta_deg=np.degrees(aero.beta_rad),
            mach=aero.mach,
            q_bar_pa=aero.q_bar_pa,
            drag_n=aero.drag_n,
            lift_n=aero.lift_n,
            side_force_n=aero.side_force_n,
            thrust_n=thrust.thrust_n,
            mdot_kg_s=thrust.mdot_kg_s,
        )
        self.last_result = result
        return result

    def derivatives(self, state: State) -> NDArray[np.float64]:
        """Return dy/dt for [pos(3), vel(3), quat(4), omega(3)]."""
        result = self.evaluate(state)
        accel_eci = result.force_eci / state.mass

        I = self.vehicle.inertia()
        I_inv = np.linalg.inv(I)
        omega = state.angular_velocity_body
        h = I @ omega
        omega_dot = I_inv @ (result.moment_body - np.cross(omega, h))

        q_dot = quaternion_derivative(state.quaternion, omega)

        return np.concatenate(
            [
                state.velocity_eci,
                accel_eci,
                q_dot,
                omega_dot,
            ]
        )
