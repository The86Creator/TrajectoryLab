"""State vector and quaternion helpers.

Frame conventions (SI units throughout):
- Internal dynamics: ECI (Earth-Centered Inertial)
- Quaternion: scalar-first (w, x, y, z), rotates body → ECI
  v_eci = R(q) @ v_body
- Angular rates: body frame (rad/s)
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from numpy.typing import NDArray


Array3 = NDArray[np.float64]
Array4 = NDArray[np.float64]


@dataclass
class State:
    """6DOF rigid-body state in ECI."""

    position_eci: Array3
    velocity_eci: Array3
    quaternion: Array4  # body → ECI, (w, x, y, z)
    angular_velocity_body: Array3
    mass: float
    time: float = 0.0

    def copy(self) -> State:
        return State(
            position_eci=self.position_eci.copy(),
            velocity_eci=self.velocity_eci.copy(),
            quaternion=self.quaternion.copy(),
            angular_velocity_body=self.angular_velocity_body.copy(),
            mass=self.mass,
            time=self.time,
        )

    def as_vector(self) -> NDArray[np.float64]:
        """Pack state into a flat integration vector (13 elements + mass separate)."""
        return np.concatenate(
            [
                self.position_eci,
                self.velocity_eci,
                self.quaternion,
                self.angular_velocity_body,
            ]
        )

    @classmethod
    def from_vector(cls, y: NDArray[np.float64], mass: float, time: float = 0.0) -> State:
        return cls(
            position_eci=y[0:3].copy(),
            velocity_eci=y[3:6].copy(),
            quaternion=normalize_quaternion(y[6:10]),
            angular_velocity_body=y[10:13].copy(),
            mass=mass,
            time=time,
        )


def normalize_quaternion(q: Array4) -> Array4:
    """Return unit quaternion; raise if near-zero."""
    n = float(np.linalg.norm(q))
    if n < 1e-15:
        raise ValueError("Cannot normalize near-zero quaternion")
    return (q / n).astype(np.float64)


def quaternion_multiply(q1: Array4, q2: Array4) -> Array4:
    """Hamilton product q1 ⊗ q2 (compose rotations)."""
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return np.array(
        [
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        ],
        dtype=np.float64,
    )


def quaternion_conjugate(q: Array4) -> Array4:
    return np.array([q[0], -q[1], -q[2], -q[3]], dtype=np.float64)


def rotation_matrix(q: Array4) -> NDArray[np.float64]:
    """3×3 rotation matrix body → ECI from unit quaternion."""
    q = normalize_quaternion(q)
    w, x, y, z = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def rotate_body_to_eci(q: Array4, v_body: Array3) -> Array3:
    return rotation_matrix(q) @ v_body


def rotate_eci_to_body(q: Array4, v_eci: Array3) -> Array3:
    return rotation_matrix(q).T @ v_eci


def quaternion_from_dcm(dcm: NDArray[np.float64]) -> Array4:
    """Convert body→ECI DCM to quaternion (Shepperd method)."""
    tr = float(np.trace(dcm))
    if tr > 0.0:
        s = 0.5 / np.sqrt(tr + 1.0)
        w = 0.25 / s
        x = (dcm[2, 1] - dcm[1, 2]) * s
        y = (dcm[0, 2] - dcm[2, 0]) * s
        z = (dcm[1, 0] - dcm[0, 1]) * s
    elif dcm[0, 0] > dcm[1, 1] and dcm[0, 0] > dcm[2, 2]:
        s = 2.0 * np.sqrt(1.0 + dcm[0, 0] - dcm[1, 1] - dcm[2, 2])
        w = (dcm[2, 1] - dcm[1, 2]) / s
        x = 0.25 * s
        y = (dcm[0, 1] + dcm[1, 0]) / s
        z = (dcm[0, 2] + dcm[2, 0]) / s
    elif dcm[1, 1] > dcm[2, 2]:
        s = 2.0 * np.sqrt(1.0 + dcm[1, 1] - dcm[0, 0] - dcm[2, 2])
        w = (dcm[0, 2] - dcm[2, 0]) / s
        x = (dcm[0, 1] + dcm[1, 0]) / s
        y = 0.25 * s
        z = (dcm[1, 2] + dcm[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + dcm[2, 2] - dcm[0, 0] - dcm[1, 1])
        w = (dcm[1, 0] - dcm[0, 1]) / s
        x = (dcm[0, 2] + dcm[2, 0]) / s
        y = (dcm[1, 2] + dcm[2, 1]) / s
        z = 0.25 * s
    return normalize_quaternion(np.array([w, x, y, z], dtype=np.float64))


def quaternion_from_two_vectors(from_vec: Array3, to_vec: Array3) -> Array4:
    """Shortest rotation taking from_vec onto to_vec."""
    a = from_vec / np.linalg.norm(from_vec)
    b = to_vec / np.linalg.norm(to_vec)
    c = float(np.dot(a, b))
    if c < -0.999999:
        axis = np.cross(a, np.array([1.0, 0.0, 0.0]))
        if np.linalg.norm(axis) < 1e-6:
            axis = np.cross(a, np.array([0.0, 1.0, 0.0]))
        axis = axis / np.linalg.norm(axis)
        return np.array([0.0, axis[0], axis[1], axis[2]], dtype=np.float64)
    axis = np.cross(a, b)
    q = np.array([1.0 + c, axis[0], axis[1], axis[2]], dtype=np.float64)
    return normalize_quaternion(q)


def euler_zyx_from_quaternion(q: Array4) -> Array3:
    """Extract roll (x), pitch (y), yaw (z) from body→ECI quaternion (ZYX convention)."""
    r = rotation_matrix(q)
    pitch = np.arcsin(np.clip(-r[2, 0], -1.0, 1.0))
    if abs(np.cos(pitch)) > 1e-6:
        roll = np.arctan2(r[2, 1], r[2, 2])
        yaw = np.arctan2(r[1, 0], r[0, 0])
    else:
        roll = 0.0
        yaw = np.arctan2(-r[0, 1], r[1, 1])
    return np.array([roll, pitch, yaw], dtype=np.float64)


def quaternion_derivative(q: Array4, omega_body: Array3) -> Array4:
    """q_dot = 0.5 * q ⊗ [0, ω]."""
    omega_q = np.array([0.0, omega_body[0], omega_body[1], omega_body[2]], dtype=np.float64)
    return 0.5 * quaternion_multiply(q, omega_q)


def identity_quaternion() -> Array4:
    return np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
