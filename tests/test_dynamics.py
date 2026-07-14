"""Tests for dynamics and vehicle."""

from pathlib import Path

import numpy as np

from core.dynamics import Dynamics
from core.environment import Environment, geodetic_to_ecef
from core.state import State, identity_quaternion
from models.propulsion.solid_motor import SolidMotor
from models.vehicle import load_vehicle


ROOT = Path(__file__).resolve().parents[1]


def test_load_vehicle():
    v = load_vehicle(ROOT / "configs" / "suborbital_hop.yaml")
    assert v.mass == v.dry_mass_kg + v.propellant_mass_kg
    assert v.propulsion.thrust_magnitude(0.0) > 0
    assert v.propulsion.thrust_magnitude(1000.0) == 0.0


def test_mass_decreases_with_burn():
    v = load_vehicle(ROOT / "configs" / "suborbital_hop.yaml")
    m0 = v.mass
    thrust = v.thrust(0.0)
    v.burn(thrust.mdot_kg_s, 1.0)
    assert v.mass < m0


def test_thrust_along_body_z():
    motor = SolidMotor(thrust_vacuum_n=1000.0, burn_time_s=10.0, propellant_mass_kg=10.0)
    out = motor.evaluate(0.0)
    assert np.isclose(out.force_body[2], 1000.0)
    assert np.isclose(out.force_body[0], 0.0)
    assert np.isclose(out.force_body[1], 0.0)


def test_dynamics_derivative_shape():
    v = load_vehicle(ROOT / "configs" / "suborbital_hop.yaml")
    env = Environment(use_j2=False)
    dyn = Dynamics(vehicle=v, environment=env)
    r = geodetic_to_ecef(0.0, 0.0, 1000.0)
    state = State(
        position_eci=r,
        velocity_eci=np.array([0.0, 0.0, 100.0]),
        quaternion=identity_quaternion(),
        angular_velocity_body=np.zeros(3),
        mass=v.mass,
        time=0.0,
    )
    # Point body +z along radial for a sensible thrust direction
    from core.state import quaternion_from_two_vectors

    state.quaternion = quaternion_from_two_vectors(
        np.array([0.0, 0.0, 1.0]), r / np.linalg.norm(r)
    )
    dydt = dyn.derivatives(state)
    assert dydt.shape == (13,)
    assert np.all(np.isfinite(dydt))
