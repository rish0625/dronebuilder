import numpy as np
import pytest

from drone_sim.drone import Battery, Drone, FlightController, Frame, Motor, Propeller
from drone_sim.dynamics import equations_of_motion
from drone_sim.forces import calculate_hover_rpm


# Build a balanced test quad without starting the desktop editor.
@pytest.fixture
def drone():
    arm = 0.25 / np.sqrt(2)
    positions = [
        (arm, arm, 0.0),
        (-arm, arm, 0.0),
        (-arm, -arm, 0.0),
        (arm, -arm, 0.0),
    ]
    frame = Frame(150.0, (0.5, 0.5, 0.02), positions)
    motors = [
        Motor(50.0, p, 1e-6, 1e-7, 12.0, 20000,
              1 if i % 2 == 0 else -1)
        for i, p in enumerate(positions)
    ]
    battery = Battery(200.0, (0.0, 0.0, 0.0), 0.0, 12.0)
    controller = FlightController(30.0, (0.0, 0.0, 0.0), [])
    propellers = [Propeller(20.0, p, 0.13, 0.05) for p in positions]
    return Drone(frame, motors, battery, controller, propellers, [], [])


@pytest.fixture
def state():
    result = np.zeros(12)
    result[2] = 10.0
    return result


# Check free fall, hover, thrust direction, and attitude response.
def test_free_fall_acceleration(drone, state):
    result = equations_of_motion(0, state, drone, [0] * 4)
    np.testing.assert_allclose(result[3:6], [0, 0, -9.81])
    np.testing.assert_allclose(result[9:12], 0)


def test_hover_has_zero_state_derivative(drone, state):
    hover_rpm = calculate_hover_rpm(drone)
    result = equations_of_motion(0, state, drone, [hover_rpm] * 4)
    np.testing.assert_allclose(result, np.zeros(12), atol=1e-8)


def test_high_throttle_accelerates_upward(drone, state):
    result = equations_of_motion(0, state, drone, [15000] * 4)
    assert result[5] > 0
    np.testing.assert_allclose(result[9:12], 0)


def test_tilted_drone_thrust_has_horizontal_component(drone, state):
    hover_rpm = calculate_hover_rpm(drone)
    tilted_state = state.copy()
    tilted_state[7] = np.deg2rad(30)
    result = equations_of_motion(0, tilted_state, drone, [hover_rpm] * 4)
    assert result[3] > 0
    assert result[5] < 0


def test_motor_imbalance_causes_positive_roll(drone, state):
    result = equations_of_motion(0, state, drone, [14000, 14000, 10000, 10000])
    assert result[9] > 0
    np.testing.assert_allclose(result[10:12], 0, atol=1e-12)
