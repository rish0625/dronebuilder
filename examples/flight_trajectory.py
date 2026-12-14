# Run a sample powered flight and plot altitude over time.

import numpy as np
import matplotlib.pyplot as plt

from drone_sim.main import create_editor
from drone_sim.simulation import simulate_flight

# Reuse the desktop editor's default drone model without leaving its window open.
fig, drone, frame, motors, battery = create_editor()
plt.close(fig)

# Start 10 metres above ground with zero velocity and level attitude.
initial_state = np.zeros(12)
initial_state[2] = 10.0

# Apply the same fixed RPM command to all four motors for the full flight.
motor_rpms = [15000] * 4

solution = simulate_flight(
    drone,
    initial_state,
    motor_rpms,
    duration=3.0
)

# Plot the altitude state returned by the integrator.
time = solution.t
states = solution.y

plt.plot(time, states[2])

plt.xlabel("Time (s)")
plt.ylabel("Altitude (m)")
plt.title("Drone Vertical Flight")
plt.grid(True)
plt.show()
