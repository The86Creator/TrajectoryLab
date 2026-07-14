"""Tests for state and quaternion helpers."""

import numpy as np
import pytest

from core.state import (
    identity_quaternion,
    normalize_quaternion,
    quaternion_from_two_vectors,
    quaternion_multiply,
    rotate_body_to_eci,
    rotate_eci_to_body,
    rotation_matrix,
)


def test_identity_rotation():
    q = identity_quaternion()
    v = np.array([1.0, 2.0, 3.0])
    assert np.allclose(rotate_body_to_eci(q, v), v)


def test_quaternion_normalize():
    q = normalize_quaternion(np.array([2.0, 0.0, 0.0, 0.0]))
    assert np.isclose(np.linalg.norm(q), 1.0)


def test_quaternion_compose_inverse():
    q = normalize_quaternion(np.array([0.7, 0.1, 0.2, 0.3]))
    q_inv = np.array([q[0], -q[1], -q[2], -q[3]])
    q_id = quaternion_multiply(q, q_inv)
    assert np.allclose(q_id, identity_quaternion(), atol=1e-10)


def test_round_trip_body_eci():
    q = normalize_quaternion(np.array([0.8, 0.2, 0.3, 0.4]))
    v = np.array([1.0, -2.0, 0.5])
    assert np.allclose(rotate_eci_to_body(q, rotate_body_to_eci(q, v)), v)


def test_two_vector_alignment():
    a = np.array([0.0, 0.0, 1.0])
    b = np.array([1.0, 0.0, 0.0])
    q = quaternion_from_two_vectors(a, b)
    assert np.allclose(rotate_body_to_eci(q, a), b / np.linalg.norm(b), atol=1e-10)


def test_rotation_matrix_orthonormal():
    q = normalize_quaternion(np.array([0.5, 0.5, 0.5, 0.5]))
    R = rotation_matrix(q)
    assert np.allclose(R @ R.T, np.eye(3), atol=1e-10)
    assert np.isclose(np.linalg.det(R), 1.0)
