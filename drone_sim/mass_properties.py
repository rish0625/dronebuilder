#This file serves to calculate the mass properties of a drone, including its total mass, center of mass, and moments of inertia.

"d -> drone, f -> frame, m -> motors, b -> battery, fc -> flight controller, p -> propellers, a -> antennas"


import numpy as np

#Logic for total mass: sum the masses of all components (drone, frame, motors, battery, flight controller, propellers, antennas).
def calculate_total_mass(drone):
    """Return total component mass in grams."""
    return sum(
        component.get_mass()
        for component in drone.get_components()
    )

#Logic for center of mass: calculate the weighted average position of all components, by multiplying each component's mass by its position, 
#summing these products, and dividing by the total mass.
def calculate_center_of_mass(drone):
    """Return center of gravity in metres; the gram scale cancels in the ratio."""

    total_mass = calculate_total_mass(drone)

    weighted_positions = np.zeros(3)

    for component in drone.get_components():

        mass = component.get_mass()
        position = np.array(component.get_position())

        weighted_positions += mass * position

    return weighted_positions / total_mass

# Logic for moments of inertia: calculate the inertia tensor of the drone by summing the contributions of each component,
# which are calculated using the parallel axis theorem. The inertia tensor is a 3x3 matrix that describes the distribution of mass in the drone and its resistance to rotational motion about different axes.
def calculate_inertia_tensor(drone):
    """Return the point-mass inertia tensor in kg*m^2.

    Component masses are stored in grams elsewhere in the project, so convert
    each one to kilograms before applying the parallel-axis formula.
    """

    center_of_mass = calculate_center_of_mass(drone)

    inertia_tensor = np.zeros((3, 3)) # Empty 3x3 matrix to store inertia tensor

    for component in drone.get_components():

        mass_kg = component.get_mass() / 1000.0
        position = np.array(component.get_position())

        # Position relative to center of mass
        r = position - center_of_mass

        # Point-mass contribution to inertia tensor - dot product of r with itself, multiplied by mass, minus the outer product of r with itself, multiplied by mass.
        inertia_tensor += mass_kg * (
            np.dot(r, r) * np.eye(3)
            - np.outer(r, r)
        )

    return inertia_tensor
