"""Static motor and propeller force calculations using RPM and SI coefficients."""

# Thrust: T = k_t * omega^2. Torque: Q = k_q * omega^2.



import numpy as np

def rpm_to_rad_s(rpm):
    # Convert RPM to radians per second.
    return rpm * (2 * np.pi / 60)


def calculate_thrust(rpm, k_t):
    # Calculate thrust in newtons.
    omega = rpm_to_rad_s(rpm)
    thrust = k_t * omega**2

    return thrust

def calculate_torque(rpm, k_q):
    # Calculate torque in newton-metres.
    omega = rpm_to_rad_s(rpm)

    torque = k_q * omega**2

    return torque
