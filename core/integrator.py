"""Fixed-timestep RK4 integrator."""

from __future__ import annotations

from typing import Callable

import numpy as np
from numpy.typing import NDArray

DerivativeFn = Callable[[float, NDArray[np.float64]], NDArray[np.float64]]


def rk4_step(
    f: DerivativeFn,
    t: float,
    y: NDArray[np.float64],
    dt: float,
) -> NDArray[np.float64]:
    """Advance state vector y by one RK4 step of size dt."""
    k1 = f(t, y)
    k2 = f(t + 0.5 * dt, y + 0.5 * dt * k1)
    k3 = f(t + 0.5 * dt, y + 0.5 * dt * k2)
    k4 = f(t + dt, y + dt * k3)
    return y + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)


class RK4Integrator:
    """Simple fixed-step RK4 wrapper."""

    def __init__(self, dt: float = 0.01) -> None:
        if dt <= 0.0:
            raise ValueError("dt must be positive")
        self.dt = dt

    def step(
        self,
        f: DerivativeFn,
        t: float,
        y: NDArray[np.float64],
    ) -> NDArray[np.float64]:
        return rk4_step(f, t, y, self.dt)
