"""Earth environment: WGS-84 gravity, J2, atmosphere, frame transforms.

At simulation epoch t=0, ECI and ECEF are defined to coincide (Greenwich at
X-axis). Earth rotation is applied for ECEF transforms as a function of time.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

# WGS-84 / Earth constants (SI)
WGS84_A = 6378137.0  # equatorial radius [m]
WGS84_F = 1.0 / 298.257223563
WGS84_B = WGS84_A * (1.0 - WGS84_F)
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)
MU_EARTH = 3.986004418e14  # [m^3/s^2]
J2 = 1.08262668e-3
OMEGA_EARTH = 7.2921159e-5  # [rad/s]
R_EARTH_MEAN = 6371000.0


@dataclass
class AtmosphereState:
    density: float  # kg/m^3
    pressure: float  # Pa
    temperature: float  # K
    speed_of_sound: float  # m/s


def geodetic_to_ecef(lat_rad: float, lon_rad: float, alt_m: float) -> NDArray[np.float64]:
    """Convert geodetic lat/lon/alt to ECEF position."""
    sin_lat = np.sin(lat_rad)
    cos_lat = np.cos(lat_rad)
    n = WGS84_A / np.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    x = (n + alt_m) * cos_lat * np.cos(lon_rad)
    y = (n + alt_m) * cos_lat * np.sin(lon_rad)
    z = (n * (1.0 - WGS84_E2) + alt_m) * sin_lat
    return np.array([x, y, z], dtype=np.float64)


def ecef_to_geodetic(r_ecef: NDArray[np.float64]) -> tuple[float, float, float]:
    """Convert ECEF to geodetic (lat, lon, alt). Bowring iterative method."""
    x, y, z = r_ecef
    lon = np.arctan2(y, x)
    p = np.sqrt(x * x + y * y)
    if p < 1e-12:
        lat = np.pi / 2.0 if z >= 0 else -np.pi / 2.0
        return float(lat), float(lon), float(abs(z) - WGS84_B)

    lat = np.arctan2(z, p * (1.0 - WGS84_E2))
    for _ in range(8):
        sin_lat = np.sin(lat)
        n = WGS84_A / np.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
        lat = np.arctan2(z + WGS84_E2 * n * sin_lat, p)
    sin_lat = np.sin(lat)
    n = WGS84_A / np.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    alt = p / np.cos(lat) - n
    return float(lat), float(lon), float(alt)


def earth_rotation_matrix(t: float) -> NDArray[np.float64]:
    """ECEF ← ECI rotation about Z (epoch coincidence at t=0)."""
    theta = OMEGA_EARTH * t
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def eci_to_ecef(r_eci: NDArray[np.float64], t: float) -> NDArray[np.float64]:
    return earth_rotation_matrix(t) @ r_eci


def ecef_to_eci(r_ecef: NDArray[np.float64], t: float) -> NDArray[np.float64]:
    return earth_rotation_matrix(t).T @ r_ecef


def velocity_eci_to_ecef(
    r_eci: NDArray[np.float64],
    v_eci: NDArray[np.float64],
    t: float,
) -> NDArray[np.float64]:
    """Transform inertial velocity to ECEF-relative velocity."""
    R = earth_rotation_matrix(t)
    omega = np.array([0.0, 0.0, OMEGA_EARTH], dtype=np.float64)
    return R @ (v_eci - np.cross(omega, r_eci))


def velocity_ecef_to_eci(
    r_ecef: NDArray[np.float64],
    v_ecef: NDArray[np.float64],
    t: float,
) -> NDArray[np.float64]:
    R_T = earth_rotation_matrix(t).T
    r_eci = R_T @ r_ecef
    omega = np.array([0.0, 0.0, OMEGA_EARTH], dtype=np.float64)
    return R_T @ v_ecef + np.cross(omega, r_eci)


def ned_basis(lat_rad: float, lon_rad: float) -> NDArray[np.float64]:
    """Rows are N, E, D unit vectors in ECEF."""
    s_lat, c_lat = np.sin(lat_rad), np.cos(lat_rad)
    s_lon, c_lon = np.sin(lon_rad), np.cos(lon_rad)
    north = np.array([-s_lat * c_lon, -s_lat * s_lon, c_lat], dtype=np.float64)
    east = np.array([-s_lon, c_lon, 0.0], dtype=np.float64)
    down = np.array([-c_lat * c_lon, -c_lat * s_lon, -s_lat], dtype=np.float64)
    return np.vstack([north, east, down])


def gravity_point_mass(r_eci: NDArray[np.float64]) -> NDArray[np.float64]:
    r = float(np.linalg.norm(r_eci))
    return -MU_EARTH * r_eci / (r**3)


def gravity_j2(r_eci: NDArray[np.float64]) -> NDArray[np.float64]:
    """Point-mass + J2 acceleration in ECI (approximate; uses position as ECEF-like)."""
    x, y, z = r_eci
    r = float(np.linalg.norm(r_eci))
    r2 = r * r
    z2 = z * z
    fac = 1.5 * J2 * (WGS84_A / r) ** 2
    ax = -MU_EARTH * x / (r**3) * (1.0 + fac * (1.0 - 5.0 * z2 / r2))
    ay = -MU_EARTH * y / (r**3) * (1.0 + fac * (1.0 - 5.0 * z2 / r2))
    az = -MU_EARTH * z / (r**3) * (1.0 + fac * (3.0 - 5.0 * z2 / r2))
    return np.array([ax, ay, az], dtype=np.float64)


def altitude_from_eci(r_eci: NDArray[np.float64], t: float = 0.0) -> float:
    r_ecef = eci_to_ecef(r_eci, t)
    _, _, alt = ecef_to_geodetic(r_ecef)
    return alt


def geodetic_surface_distance(
    lat1_rad: float,
    lon1_rad: float,
    lat2_rad: float,
    lon2_rad: float,
    radius_m: float = R_EARTH_MEAN,
) -> float:
    """Great-circle surface distance between two geodetic points [m]."""
    dlat = lat2_rad - lat1_rad
    dlon = lon2_rad - lon1_rad
    a = (
        np.sin(dlat / 2.0) ** 2
        + np.cos(lat1_rad) * np.cos(lat2_rad) * np.sin(dlon / 2.0) ** 2
    )
    c = 2.0 * np.arctan2(np.sqrt(a), np.sqrt(max(1.0 - a, 0.0)))
    return float(radius_m * c)


def exponential_atmosphere(altitude_m: float) -> AtmosphereState:
    """Simple exponential atmosphere (sea-level ISA reference)."""
    rho0 = 1.225
    p0 = 101325.0
    t0 = 288.15
    h_scale = 8500.0
    h = max(altitude_m, -500.0)
    if h > 86000.0:
        return AtmosphereState(0.0, 0.0, 180.0, 275.0)
    density = rho0 * np.exp(-h / h_scale)
    # Rough isothermal pressure / temperature model
    temperature = max(t0 - 0.0065 * min(h, 11000.0), 180.0)
    pressure = p0 * np.exp(-h / h_scale)
    a = np.sqrt(1.4 * 287.05 * temperature)
    return AtmosphereState(float(density), float(pressure), float(temperature), float(a))


@dataclass
class Environment:
    """Environment model used by the dynamics engine."""

    use_j2: bool = True

    def gravity(self, r_eci: NDArray[np.float64]) -> NDArray[np.float64]:
        return gravity_j2(r_eci) if self.use_j2 else gravity_point_mass(r_eci)

    def atmosphere(self, r_eci: NDArray[np.float64], t: float) -> AtmosphereState:
        alt = altitude_from_eci(r_eci, t)
        return exponential_atmosphere(alt)

    def altitude(self, r_eci: NDArray[np.float64], t: float) -> float:
        return altitude_from_eci(r_eci, t)
