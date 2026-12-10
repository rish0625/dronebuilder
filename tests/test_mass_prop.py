import numpy as np

from drone_sim.drone import Battery, Drone, FlightController, Frame, Motor, Propeller
from drone_sim.mass_properties import (
    calculate_center_of_mass,
    calculate_inertia_tensor,
    calculate_total_mass,
)


# This builds a symmetric drone with simple masses and positions for expected results.
def make_symmetric_drone():
    positions = [
        (1.0, 0.0, 0.0),
        (0.0, 1.0, 0.0),
        (-1.0, 0.0, 0.0),
        (0.0, -1.0, 0.0),
    ]
    frame = Frame(100.0, (2.0, 2.0, 0.02), positions)
    motors = [Motor(100.0, p, 1e-6, 1e-7, 12.0, 10000,
                    1 if i % 2 == 0 else -1)
              for i, p in enumerate(positions)]
    battery = Battery(100.0, (0.0, 0.0, 0.0), 0.0, 12.0)
    flight_controller = FlightController(100.0, (0.0, 0.0, 0.0), [])
    propellers = [Propeller(0.0, p, 0.13, 0.05) for p in positions]
    return Drone(frame, motors, battery, flight_controller, propellers, [], [])


# This checks that the mass-property model reports the sum in grams.
def test_total_mass_is_reported_in_grams():
    assert calculate_total_mass(make_symmetric_drone()) == 700.0


# This checks that a balanced component layout has its center of gravity at the origin.
def test_center_of_gravity_of_symmetric_drone_is_origin():
    np.testing.assert_allclose(calculate_center_of_mass(make_symmetric_drone()), [0, 0, 0])


# This checks that inertia uses kilograms even though component masses are stored in grams.
def test_inertia_tensor_converts_component_grams_to_kilograms():
    expected = np.diag([0.2, 0.2, 0.4])
    np.testing.assert_allclose(
        calculate_inertia_tensor(make_symmetric_drone()), expected
    )
