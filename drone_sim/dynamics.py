"""
Six-degree-of-freedom rigid-body dynamics.

Convention:
    Body frame: Forward, Left, Up
    Position and linear velocity: World frame
    Angular velocity and moments: Body frame
    All calculations use SI units.
"""

import numpy as np

from drone_sim.mass_properties import (
    calculate_total_mass,
    calculate_inertia_tensor
)

from drone_sim.forces import (
    calculate_net_force,
    calculate_total_moments
)

from drone_sim.coordinate_transforms import (
    body_rates_to_euler_rates
)

def calculate_linear_acceleration(drone, motor_rpms, roll, pitch, yaw):
    # Component masses are stored in grams; forces use newtons (SI units).
    mass = calculate_total_mass(drone) / 1000.0
    if mass <= 0:
        raise ValueError("Drone mass must be positive.")
    net_force = calculate_net_force(drone, motor_rpms, roll, pitch, yaw)
    return net_force / mass

def calculate_angular_acceleration(drone, motor_rpms, angular_velocity):
    # Calculating angular acceleration in the body frame.
    inertia = calculate_inertia_tensor(drone)
    moments = calculate_total_moments(drone, motor_rpms)

    omega = np.asarray(angular_velocity, dtype=float)
    if omega.shape != (3,):
        raise ValueError("Angular velocity must contain p, q, r.")

    if(np.any(np.linalg.eigvalsh(inertia) <= 0)):
        raise ValueError("Inertia tensor must be positive definite.")

    # Apply Euler's rigid-body equation, including gyroscopic coupling.
    angular_momentum = inertia @ omega
    coupling = np.cross(omega, angular_momentum)
    angular_acceleration = np.linalg.solve(inertia, moments - coupling)
    return angular_acceleration

def equations_of_motion(t, state, drone, motor_rpms):
    # Calculating the derivatives of the state vector for numerical integration.
    # State vector: [x, y, z, u, v, w, phi, theta, psi, p, q, r]
    state = np.asarray(state, dtype=float)

    if state.shape != (12,):
        raise ValueError("State vector must have 12 elements.")

    # Extracting the current state
    position = state[0:3]  # x, y, z
    velocity = state[3:6]  # u, v, w
    roll, pitch, yaw = state[6:9] # phi, theta, psi
    angular_velocity = state[9:12]

    # Position changes at the current world-frame velocity.
    position_dot = velocity
    # Forces determine world-frame linear acceleration.
    velocity_dot = calculate_linear_acceleration(drone, motor_rpms, roll, pitch, yaw)
    # Body rates map to roll, pitch, and yaw rates at the current attitude.
    attitude_dot = body_rates_to_euler_rates(angular_velocity, roll, pitch)
    # Moments determine body-frame angular acceleration.
    angular_velocity_dot = calculate_angular_acceleration(drone, motor_rpms, angular_velocity)

    # Combining all the state derivatives
    state_dot = np.concatenate([position_dot, velocity_dot, attitude_dot, angular_velocity_dot])
    return state_dot
