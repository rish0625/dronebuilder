"""
Coordinate transformations between the drone's body frame and the world frame.

Convention:
    +X: Forward
    +Y: Left
    +Z: Up

All angles are in radians.
"""

import numpy as np

def rotation_x(phi):
    #Rotation matrix about the X-axis.
    c = np.cos(phi)
    s = np.sin(phi)
    return np.array([
        [1, 0,  0],
        [0, c, -s],
        [0, s,  c]
    ])

def rotation_y(theta):
    #Rotation matrix about the Y-axis.
    c = np.cos(theta)
    s = np.sin(theta)
    return np.array([
        [ c, 0, s],
        [ 0, 1, 0],
        [-s, 0, c]
    ])

def rotation_z(psi):
    #Rotation matrix about the Z-axis.
    c = np.cos(psi)
    s = np.sin(psi)
    return np.array([
        [c, -s, 0],
        [s,  c, 0],
        [0,  0, 1]
    ])

def rotation_matrix(roll, pitch, yaw):
    #Return the body-to-world rotation matrix.
    R_x = rotation_x(roll)
    R_y = rotation_y(pitch)
    R_z = rotation_z(yaw)
    return R_z @ R_y @ R_x

def body_to_world(vector, roll, pitch, yaw):
    #Transform a vector from body to world frame.
    R = rotation_matrix(roll, pitch, yaw)
    vector = np.asarray(vector, dtype=float)
    return R @ vector

def world_to_body(vector, roll, pitch, yaw):
    #Transform a vector from world to body frame.
    R = rotation_matrix(roll, pitch, yaw)
    vector = np.asarray(vector, dtype=float)
    return R.T @ vector

def calculate_net_force_level(drone, motor_rpms):
    #Calculate the net force on the drone in the world frame.
    # Import here to avoid a cycle: forces uses body_to_world above.
    from drone_sim.forces import calculate_gravity, calculate_total_thrust

    thrust = calculate_total_thrust(drone, motor_rpms)
    gravity = calculate_gravity(drone)
    return thrust + gravity

def body_rates_to_euler_rates(angular_velocity, roll, pitch):
    #Convert body angular velocity to Euler angle rates.

    c_phi = np.cos(roll)
    s_phi = np.sin(roll)

    c_theta = np.cos(pitch)
    t_theta = np.tan(pitch)

    if abs(c_theta) < 1e-6:
        raise ValueError("Euler angle singularity near 90 degree pitch.")

    E = np.array([
        [1, s_phi * t_theta, c_phi * t_theta],
        [0, c_phi, -s_phi],
        [0, s_phi / c_theta, c_phi / c_theta]
    ])

    return E @ np.asarray(angular_velocity, dtype=float)
