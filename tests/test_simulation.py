import numpy as np
import pytest

from drone_sim.drone import Battery, Drone, FlightController, Frame, Motor, Propeller
from drone_sim.forces import calculate_hover_rpm
from drone_sim.simulation import simulate_flight


# Keep simulation tests independent of the GUI and hardware.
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


# Check normal trajectories, callable commands, and invalid input handling.
def test_simulate_free_fall_to_requested_duration(drone):
    state = np.zeros(12)
    state[2] = 100.0
    result = simulate_flight(drone, state, [0] * 4, duration=1.0, dt=0.1)

    assert result.success
    assert result.t[-1] == pytest.approx(1.0)
    assert result.y[2, -1] == pytest.approx(100 - 0.5 * 9.81, abs=1e-5)
    assert result.y[5, -1] == pytest.approx(-9.81, abs=1e-5)


def test_simulate_hover_stays_at_initial_altitude(drone):
    state = np.zeros(12)
    state[2] = 10.0
    hover_rpm = calculate_hover_rpm(drone)
    result = simulate_flight(drone, state, [hover_rpm] * 4, duration=1.0)

    np.testing.assert_allclose(result.y[2], 10.0, atol=1e-7)
    np.testing.assert_allclose(result.y[3:6], 0.0, atol=1e-7)


def test_callable_motor_command_receives_time(drone):
    state = np.zeros(12)
    state[2] = 100.0
    command_times = []

    def motor_command(time):
        command_times.append(time)
        return [0] * 4

    result = simulate_flight(drone, state, motor_command, duration=0.2, dt=0.1)

    assert result.success
    assert command_times
    assert result.t[-1] == pytest.approx(0.2)


@pytest.mark.parametrize("duration, dt", [(0, 0.1), (1, 0), (np.inf, 0.1), (1, np.nan)])
def test_simulation_rejects_invalid_time_settings(drone, duration, dt):
    with pytest.raises(ValueError, match="finite and positive"):
        simulate_flight(drone, np.zeros(12), [0] * 4, duration, dt)


def test_simulation_rejects_invalid_initial_state(drone):
    with pytest.raises(ValueError, match="12 elements"):
        simulate_flight(drone, np.zeros(11), [0] * 4)

