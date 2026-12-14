#This is a drone simulation class that stores drone mass, dimensions, motor positions, and the additional component mass and positions outside of the main drone structure.
#Additionally, it contains classes for the frame, motor, battery, flight controller, and propeller, each with their own mass, position, and other relevant properties.

# Collection of physical components that make up a drone, including the frame, motors, battery, flight controller, propellers, antennas, and any additional components. Each component has its own mass and position, which are used to calculate the overall mass properties of the drone.
class Drone:
    # Group component objects so mass and inertia calculations can process them uniformly.
    def __init__(self, frame, motors, battery, flight_controller, propellers, antennas=None, additional_components=None):
        """Initialize the Drone class with its dimensions, motor positions, additional component masses, and their positions."""
        self.frame = frame
        self.motors = motors
        self.battery = battery
        self.flight_controller = flight_controller
        self.propellers = propellers
        self.antennas = antennas or []
        self.additional_components = additional_components or []

    # Return every installed part, including optional accessories.
    def get_components(self):
        return (
            [self.frame]
            + self.motors
            + [self.battery, self.flight_controller]
            + self.propellers
            + self.antennas
            + self.additional_components
        )

    def get_total_mass(self):
        return sum(
            component.get_mass()
            for component in self.get_components()
        )

    def get_motor_positions(self):
        return [
            motor.get_position()
            for motor in self.motors
        ]

# Component classes store the mass and location data used by the physics model.
# The frame also records the layout geometry; motors store their performance coefficients.
# The battery and other components carry the same mass-and-position interface for mass properties.
# The frame represents the central structure and motor mounting locations.
class Frame:
    def __init__(self, mass, dimensions, motor_positions,
                 position=(0.0, 0.0, 0.0)):

        self.mass = mass
        self.dimensions = dimensions
        self.motor_positions = motor_positions
        self.position = position

    def get_mass(self):
        return self.mass

    def get_dimensions(self):
        return self.dimensions

    def get_motor_positions(self):
        return self.motor_positions

    def get_position(self):
        return self.position

class Motor:
    def __init__(self, mass, position, k_t, k_q, input_voltage, max_rpm, spin_direction):
        self.mass = mass  # Mass of the motor
        self.position = position  # Position of the motor on the drone
        self.k_t = k_t  # Thrust coefficient
        self.k_q = k_q  # Torque coefficient
        self.input_voltage = input_voltage  # Input voltage to the motor
        self.max_rpm = max_rpm  # Maximum revolutions per minute
        self.spin_direction = spin_direction  # Spin direction of the motor (1 for CCW, -1 for CW when viewed from above)

    def get_input_voltage(self):
        return self.input_voltage

    def get_spin_direction(self):
        return self.spin_direction

    def get_max_rpm(self):
        return self.max_rpm

    def get_mass(self):
        return self.mass

    def get_position(self):
        return self.position

    def get_thrust_coefficient(self):
        return self.k_t

    def get_torque_coefficient(self):
        return self.k_q



class Battery:
    # Battery mass and placement affect the center of gravity and inertia.
    def __init__(self, mass, position, capacity, voltage):
        self.mass = mass  # Mass of the battery
        self.position = position  # Position of the battery on the drone
        self.capacity = capacity  # Capacity of the battery
        self.voltage = voltage  # Voltage of the battery

    def get_mass(self):
        return self.mass

    def get_position(self):
        return self.position

    def get_capacity(self):
        return self.capacity

    def get_voltage(self):
        return self.voltage


class FlightController:
    # Flight-controller properties are stored like other drone components.
    def __init__(self, mass, position, sensors):
        self.mass = mass  # Mass of the flight controller
        self.position = position  # Position of the flight controller on the drone
        self.sensors = sensors  # List of sensors on the flight controller

    def get_mass(self):
        return self.mass

    def get_position(self):
        return self.position

    def get_sensors(self):
        return self.sensors

class Propeller:
    # Propeller mass is modeled; diameter and pitch are retained as design data.
    def __init__(self, mass, position, diameter, pitch):
        self.mass = mass  # Mass of the propeller
        self.position = position  # Position of the propeller on the drone
        self.diameter = diameter  # Diameter of the propeller
        self.pitch = pitch  # Pitch of the propeller

    def get_mass(self):
        return self.mass

    def get_position(self):
        return self.position

    def get_diameter(self):
        return self.diameter

    def get_pitch(self):
        return self.pitch

class Antenna:
    # Optional antenna data lets accessories contribute to total mass properties.
    def __init__(self, mass, position, frequency_range, input_voltage):
        self.mass = mass  # Mass of the antenna
        self.position = position  # Position of the antenna on the drone
        self.frequency_range = frequency_range  # Frequency range of the antenna
        self.input_voltage = input_voltage  # Input voltage to the antenna

    def get_mass(self):
        return self.mass

    def get_position(self):
        return self.position

    def get_frequency_range(self):
        return self.frequency_range

    def get_input_voltage(self):
        return self.input_voltage

class Component:
    # Generic component for additional payloads such as wiring or electronics.
    def __init__(self, mass, position):
        self.mass = mass  # Mass of the component
        self.position = position  # Position of the component on the drone

    def get_mass(self):
        return self.mass

    def get_position(self):
        return self.position
