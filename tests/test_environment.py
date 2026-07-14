"""Tests for environment models."""

import numpy as np

from core.environment import (
    MU_EARTH,
    WGS84_A,
    Environment,
    ecef_to_geodetic,
    exponential_atmosphere,
    geodetic_to_ecef,
    gravity_j2,
    gravity_point_mass,
)


def test_geodetic_round_trip():
    lat, lon, alt = np.radians(28.5), np.radians(-80.6), 100.0
    r = geodetic_to_ecef(lat, lon, alt)
    lat2, lon2, alt2 = ecef_to_geodetic(r)
    assert np.isclose(lat, lat2, atol=1e-8)
    assert np.isclose(lon, lon2, atol=1e-8)
    assert np.isclose(alt, alt2, atol=1e-4)


def test_gravity_magnitude_surface():
    r = np.array([WGS84_A, 0.0, 0.0])
    g = gravity_point_mass(r)
    mag = np.linalg.norm(g)
    assert 9.7 < mag < 9.9


def test_j2_differs_from_point_mass():
    r = np.array([0.0, 0.0, WGS84_A + 400_000.0])
    g0 = gravity_point_mass(r)
    g2 = gravity_j2(r)
    assert not np.allclose(g0, g2)


def test_atmosphere_decreases_with_altitude():
    a0 = exponential_atmosphere(0.0)
    a1 = exponential_atmosphere(20_000.0)
    assert a1.density < a0.density
    assert a0.density > 1.0


def test_environment_altitude():
    env = Environment(use_j2=True)
    r = geodetic_to_ecef(0.0, 0.0, 50_000.0)
    # At t=0, ECI=ECEF
    assert abs(env.altitude(r, 0.0) - 50_000.0) < 1.0
