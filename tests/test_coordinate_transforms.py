import numpy as np

from drone_sim.coordinate_transforms import (
    rotation_matrix,
    body_to_world,
    world_to_body,
    body_rates_to_euler_rates
)


# Check that Euler angles produce valid rotation matrices.
def test_zero_rotation():
    R = rotation_matrix(0, 0, 0)
    assert np.allclose(R, np.eye(3))


def test_rotation_orthogonality():
    R = rotation_matrix(0.3, 0.5, 0.7)
    assert np.allclose(R.T @ R, np.eye(3))


def test_rotation_determinant():
    R = rotation_matrix(0.3, 0.5, 0.7)
    assert np.isclose(np.linalg.det(R), 1)


# Check that frame conversions preserve vector length and invert each other.
def test_vector_magnitude():
    vector = np.array([1, 2, 3])
    rotated = body_to_world(vector, 0.3, 0.5, 0.7)

    assert np.isclose(
        np.linalg.norm(vector),
        np.linalg.norm(rotated)
    )


def test_inverse_transformation():
    original = np.array([1, 2, 3])
    world = body_to_world(original, 0.3, 0.5, 0.7)
    recovered = world_to_body(world, 0.3, 0.5, 0.7)

    assert np.allclose(original, recovered)


# Check expected axis behavior and body-rate conversion at level attitude.
def test_pitch_rotation():
    thrust = np.array([0, 0, 10])
    rotated = body_to_world(thrust, 0, np.deg2rad(30), 0)
    expected = np.array([5, 0, 5 * np.sqrt(3)])

    assert np.allclose(rotated, expected)


def test_yaw_does_not_change_vertical_thrust():
    thrust = np.array([0, 0, 10])
    rotated = body_to_world(thrust, 0, 0, np.pi / 2)

    assert np.allclose(rotated, thrust)


def test_body_rates_at_level_attitude():

    omega = np.array([0.1, 0.2, 0.3])
    euler_rates = body_rates_to_euler_rates(omega, 0, 0)

    assert np.allclose(omega, euler_rates)
