# Calculate total mass, center of mass, and inertia.

"d -> drone, f -> frame, m -> motors, b -> battery, fc -> flight controller, p -> propellers, a -> antennas"


import numpy as np

# Total mass is the sum of all component masses.
def calculate_total_mass(drone):
    """Return total component mass in grams."""
    return sum(
        component.get_mass()
        for component in drone.get_components()
    )

# Center of mass is the mass-weighted average of component positions.
def calculate_center_of_mass(drone):
    """Return center of gravity in metres; the gram scale cancels in the ratio."""

    total_mass = calculate_total_mass(drone)

    weighted_positions = np.zeros(3)

    for component in drone.get_components():

        mass = component.get_mass()
        position = np.array(component.get_position())

        weighted_positions += mass * position

    return weighted_positions / total_mass

# Add each component's inertia using the parallel axis theorem.
# The 3x3 tensor describes resistance to rotation around each axis.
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

        # Add this point mass's contribution to the inertia tensor.
        inertia_tensor += mass_kg * (
            np.dot(r, r) * np.eye(3)
            - np.outer(r, r)
        )

    return inertia_tensor
