#Plotting a sample vertical flight. 

import numpy as np
import matplotlib.pyplot as plt

from drone_sim.main import create_editor
from drone_sim.simulation import simulate_flight

fig, drone, frame, motors, battery = create_editor()
plt.close(fig)

initial_state = np.zeros(12)
initial_state[2] = 10.0

motor_rpms = [15000] * 4

solution = simulate_flight(
    drone,
    initial_state,
    motor_rpms,
    duration=3.0
)

time = solution.t
states = solution.y

plt.plot(time, states[2])

plt.xlabel("Time (s)")
plt.ylabel("Altitude (m)")
plt.title("Drone Vertical Flight")
plt.grid(True)
plt.show()
