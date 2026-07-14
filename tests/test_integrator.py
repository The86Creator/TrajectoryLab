"""Tests for RK4 integrator."""

import numpy as np

from core.environment import MU_EARTH, gravity_point_mass
from core.integrator import RK4Integrator, rk4_step


def test_exponential_decay():
    def f(t, y):
        return -y

    y = np.array([1.0])
    t = 0.0
    dt = 0.01
    for _ in range(100):
        y = rk4_step(f, t, y, dt)
        t += dt
    assert np.isclose(y[0], np.exp(-1.0), rtol=1e-4)


def test_free_fall_energy_conservation():
    """Point-mass gravity, no drag — specific energy should stay nearly constant."""
    r0 = np.array([6378137.0 + 200_000.0, 0.0, 0.0])
    # Circular-ish velocity
    v0 = np.array([0.0, np.sqrt(MU_EARTH / r0[0]), 0.0])
    y = np.concatenate([r0, v0])

    def f(t, y):
        r = y[0:3]
        v = y[3:6]
        a = gravity_point_mass(r)
        return np.concatenate([v, a])

    integ = RK4Integrator(dt=0.1)
    e0 = 0.5 * np.dot(v0, v0) - MU_EARTH / np.linalg.norm(r0)
    t = 0.0
    for _ in range(1000):
        y = integ.step(f, t, y)
        t += integ.dt
    e1 = 0.5 * np.dot(y[3:6], y[3:6]) - MU_EARTH / np.linalg.norm(y[0:3])
    assert abs(e1 - e0) / abs(e0) < 1e-6
