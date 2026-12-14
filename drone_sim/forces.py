import numpy as np

from drone_sim.motor import (
    calculate_thrust,
    calculate_torque
)

from drone_sim.mass_properties import (
    calculate_total_mass,
    calculate_center_of_mass
)

from drone_sim.coordinate_transforms import body_to_world

GRAVITY = 9.81

# This checks each RPM command and clamps it to the motor's physical range.
def validate_motor_inputs(drone, motor_rpms):
    rpms = np.asarray(motor_rpms, dtype=float)

    if rpms.shape != (len(drone.motors),):
        raise ValueError("Provide one RPM per motor.")

    if not np.all(np.isfinite(rpms)):
        raise ValueError("Motor RPMs must be finite.")

    max_rpms = np.array([
        motor.get_max_rpm()
        for motor in drone.motors
    ])

    return np.clip(rpms, 0, max_rpms)

# This turns each motor's RPM into an upward force vector.
def calculate_motor_forces(drone, motor_rpms):
    rpms = validate_motor_inputs(drone, motor_rpms)
    forces = []

    for motor, rpm in zip(drone.motors, rpms):
        k_t = motor.get_thrust_coefficient()
        thrust = calculate_thrust(rpm, k_t)
        force = np.array([0.0, 0.0, thrust])
        forces.append(force)

    return np.array(forces)

# This adds the four individual motor forces into one total force vector.
def calculate_total_thrust(drone, motor_rpms):
    forces = calculate_motor_forces(drone, motor_rpms)
    return np.sum(forces, axis=0)

# This finds the torque caused by each motor's thrust acting away from the center of gravity.
def calculate_thrust_moments(drone, motor_rpms):
    cg = calculate_center_of_mass(drone)
    forces = calculate_motor_forces(drone, motor_rpms)
    total_moment = np.zeros(3)

    for motor, force in zip(drone.motors, forces):

        position = np.array(motor.get_position())

        # Moment arm relative to CG
        r = position - cg

        # Calculate moment using cross product
        moment = np.cross(r, force)
        total_moment += moment

    return total_moment

# This adds the propeller reaction torque from every spinning motor.
def calculate_reaction_moments(drone, motor_rpms):
    rpms = validate_motor_inputs(drone, motor_rpms)
    total_moment = np.zeros(3)

    for motor, rpm in zip(drone.motors, rpms):

        k_q = motor.get_torque_coefficient()
        spin = motor.get_spin_direction()
        torque = calculate_torque(rpm, k_q)

        reaction_moment = np.array([
            0.0,
            0.0,
            -spin * torque
        ])

        total_moment += reaction_moment

    return total_moment

# This combines thrust torque and propeller reaction torque into the total body moment.
def calculate_total_moments(drone, motor_rpms):
    thrust_moments = calculate_thrust_moments(drone, motor_rpms)
    reaction_moments = calculate_reaction_moments(drone, motor_rpms)
    return thrust_moments + reaction_moments

# This converts the drone's gram mass to kilograms before calculating its weight.
def calculate_gravity(drone):
    mass_kg = calculate_total_mass(drone) / 1000.0
    return np.array([0.0, 0.0, -mass_kg * GRAVITY])

# This returns thrust minus weight for a drone that is held level.
def calculate_net_force_level(drone, motor_rpms):
    thrust = calculate_total_thrust(drone, motor_rpms)
    gravity = calculate_gravity(drone)
    return thrust + gravity

# This solves for the shared RPM that makes total motor thrust equal the drone's weight.
def calculate_hover_rpm(drone):
    mass_kg = calculate_total_mass(drone) / 1000.0
    total_k_t = sum(
        motor.get_thrust_coefficient()
        for motor in drone.motors
    )
    
    if total_k_t <= 0:
        raise ValueError("Total thrust coefficient must be positive.")
    
    omega_hover = np.sqrt(
        mass_kg * GRAVITY / total_k_t
    )
    rpm_hover = omega_hover * 60 / (2 * np.pi)
    if any(rpm_hover > motor.get_max_rpm() for motor in drone.motors):
        raise ValueError("Insufficient motor thrust to hover.")
    return rpm_hover

# This calculates upward thrust with every motor running at its maximum RPM.
def calculate_max_thrust(drone):

    max_rpms = [
        motor.get_max_rpm()
        for motor in drone.motors
    ]

    thrust = calculate_total_thrust(drone, max_rpms)

    return thrust[2]


# This compares maximum upward thrust with the drone's weight to show its lift margin.
def calculate_thrust_to_weight(drone):
    max_thrust = calculate_max_thrust(drone)
    weight = calculate_total_mass(drone) / 1000.0 * GRAVITY
    return max_thrust / weight

def calculate_net_force(drone, motor_rpms, roll, pitch, yaw):
    #Calculate net force in the world frame.
    thrust_body = calculate_total_thrust(drone, motor_rpms) # Calculate thrust in the body frame
    thrust_world = body_to_world(thrust_body, roll, pitch, yaw) # Transform thrust into the world frame
    gravity_world = calculate_gravity(drone) # Gravity is already in the world frame
    return thrust_world + gravity_world

def calculate_net_force_level(drone, motor_rpms):
    return calculate_net_force(
        drone, motor_rpms,
        roll=0,
        pitch=0,
        yaw=0
    )

def calculate_altitude_hold_rpm(drone, roll, pitch):
    # Find equal motor RPM that offsets weight after tilt reduces vertical thrust.

    mass_kg = calculate_total_mass(drone) / 1000.0
    vertical_factor = np.cos(roll) * np.cos(pitch)
    if vertical_factor <= 1e-8:
        raise ValueError("Cannot maintain altitude at this orientation.")

    required_thrust = mass_kg * GRAVITY / vertical_factor
    total_k_t = sum(
        motor.get_thrust_coefficient()
        for motor in drone.motors
    )

    if total_k_t <= 0:
        raise ValueError("Invalid thrust coefficients.")

    omega = np.sqrt(required_thrust / total_k_t)
    rpm = omega * 60 / (2 * np.pi)
    if any(rpm > motor.get_max_rpm()
           for motor in drone.motors):
        raise ValueError("Insufficient motor thrust.")

    return rpm


def calculate_trim_rpms(drone):
    # Solve individual motor speeds that balance vertical force and all moments.

    cg = calculate_center_of_mass(drone)
    mass_kg = calculate_total_mass(drone) / 1000

    if len(drone.motors) != 4:
        raise ValueError("Trim solver requires four motors.")

    columns = []

    for motor in drone.motors:

        x, y, z = np.asarray(motor.get_position()) - cg

        kt = motor.get_thrust_coefficient()
        kq = motor.get_torque_coefficient()
        spin = motor.get_spin_direction()

        columns.append([kt, y * kt, -x * kt, -spin * kq])

    # Solve for squared rotor speeds, then convert the valid solution to RPM.
    B = np.array(columns).T
    target = np.array([mass_kg * GRAVITY, 0.0, 0.0, 0.0])

    try:
        omega_squared = np.linalg.solve(B, target)
    except np.linalg.LinAlgError:
        raise ValueError("Motor allocation matrix is singular.")

    if np.any(omega_squared < -1e-8):
        raise ValueError("Hover trim is not achievable.")

    rpms = np.sqrt(np.maximum(omega_squared, 0)) * 60 / (2 * np.pi)

    max_rpms = np.array([
        motor.get_max_rpm()
        for motor in drone.motors
    ])

    if np.any(rpms > max_rpms):
        raise ValueError("Insufficient motor authority.")

    return rpms
