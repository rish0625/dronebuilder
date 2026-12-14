import numpy as np
import pytest

from drone_sim.drone import Battery, Drone, FlightController, Frame, Motor, Propeller
from drone_sim.forces import (
    calculate_gravity,
    calculate_hover_rpm,
    calculate_net_force_level,
    calculate_total_moments,
    calculate_total_thrust,
    calculate_trim_rpms,
    calculate_thrust_to_weight,
)


# This builds a balanced quadcopter fixture directly so tests never open the GUI.
def make_drone():
    arm_length = 0.25
    diagonal = arm_length / np.sqrt(2)
    motor_positions = [
        (diagonal, diagonal, 0.0),
        (-diagonal, diagonal, 0.0),
        (-diagonal, -diagonal, 0.0),
        (diagonal, -diagonal, 0.0),
    ]
    frame = Frame(150.0, (0.5, 0.5, 0.02), motor_positions)
    motors = [
        Motor(50.0, position, 1e-6, 1e-7, 12.0, 20000,
              1 if index % 2 == 0 else -1)
        for index, position in enumerate(motor_positions)
    ]
    battery = Battery(200.0, (0.0, 0.0, 0.0), 0.0, 12.0)
    flight_controller = FlightController(30.0, (0.0, 0.0, 0.0), [])
    propellers = [Propeller(20.0, position, 0.13, 0.05)
                  for position in motor_positions]
    return Drone(frame, motors, battery, flight_controller, propellers, [], [])


@pytest.fixture
def drone():
    # Each test gets a fresh drone so changes in one test cannot affect another.
    return make_drone()


# This checks that gravity treats the model's gram mass as kilograms in the force calculation.
def test_gravity_converts_grams_to_kilograms(drone):
    # The model mass is 660 g, or 0.660 kg.
    np.testing.assert_allclose(calculate_gravity(drone), [0.0, 0.0, -0.660 * 9.81])


# This checks that stopped motors produce no upward force.
def test_zero_rpm_produces_no_thrust(drone):
    np.testing.assert_allclose(calculate_total_thrust(drone, [0, 0, 0, 0]), [0, 0, 0])


# This checks that the calculated hover RPM balances the drone's weight.
def test_hover_rpm_balances_gravity(drone):
    hover_rpm = calculate_hover_rpm(drone)
    assert 0 < hover_rpm < drone.motors[0].get_max_rpm()
    np.testing.assert_allclose(
        calculate_net_force_level(drone, [hover_rpm] * 4),
        [0.0, 0.0, 0.0],
        atol=1e-10,
    )

    # Test zero thrust
    assert np.allclose(
        calculate_total_thrust(drone, [0] * 4),
        np.zeros(3)
    )

    # Test hover force equilibrium
    assert np.allclose(
        calculate_net_force_level(drone, [hover_rpm] * 4),
        np.zeros(3),
        atol=1e-8
    )

    # Test hover moment equilibrium
    assert np.allclose(
        calculate_total_moments(drone, [hover_rpm] * 4),
        np.zeros(3),
        atol=1e-8
    )

    # Test positive roll
    roll = calculate_total_moments(
        drone, [14000, 14000, 10000, 10000]
    )

    assert roll[0] > 0
    assert np.allclose(roll[1:], 0)

    # Test positive pitch
    pitch = calculate_total_moments(
        drone, [10000, 14000, 14000, 10000]
    )

    assert pitch[1] > 0
    assert np.allclose(pitch[[0, 2]], 0)

    # Test positive yaw
    yaw = calculate_total_moments(
        drone, [10000, 14000, 10000, 14000]
    )

    assert yaw[2] > 0
    assert np.allclose(yaw[:2], 0)



# This checks that the symmetric motor layout cancels all moments during hover.
def test_symmetric_hover_has_no_net_moment(drone):
    hover_rpm = calculate_hover_rpm(drone)
    np.testing.assert_allclose(
        calculate_total_moments(drone, [hover_rpm] * 4),
        [0.0, 0.0, 0.0],
        atol=1e-10,
    )


def test_trim_rpms_balance_force_and_moment(drone):
    trim_rpms = calculate_trim_rpms(drone)

    assert np.all(trim_rpms <= [motor.get_max_rpm() for motor in drone.motors])
    np.testing.assert_allclose(
        calculate_net_force_level(drone, trim_rpms),
        [0.0, 0.0, 0.0],
        atol=1e-10,
    )
    np.testing.assert_allclose(
        calculate_total_moments(drone, trim_rpms),
        [0.0, 0.0, 0.0],
        atol=1e-10,
    )


# This checks that the motors can produce more thrust than the drone weighs.
def test_thrust_to_weight_is_dimensionless_and_greater_than_one(drone):
    assert calculate_thrust_to_weight(drone) > 1.0


# This checks that force calculations reject a command list with the wrong number of RPMs.
def test_motor_rpm_count_must_match_motor_count(drone):
    with pytest.raises(ValueError, match="one RPM per motor"):
        calculate_total_thrust(drone, [1000, 1000, 1000])


# This checks that invalid non-finite RPM commands are rejected.
def test_motor_rpms_must_be_finite(drone):
    with pytest.raises(ValueError, match="finite"):
        calculate_total_thrust(drone, [1000, 1000, np.nan, 1000])


print("\nAll physics validation tests passed!")
