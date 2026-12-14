#Code to plot thrust vs RPM for a given motor and propeller combination.

import numpy as np
import matplotlib.pyplot as plt

from drone_sim.motor import calculate_thrust

# Evaluate a range of motor speeds using an example thrust coefficient.
rpm_values = np.linspace(0, 20000, 100)
k_t = 1e-6

# Calculate the thrust at each RPM for the plotted curve.
thrust_values = [calculate_thrust(rpm, k_t) for rpm in rpm_values]

plt.figure(figsize=(10, 6))
plt.plot(rpm_values, thrust_values, label='Thrust')
plt.xlabel('RPM')
plt.ylabel('Thrust (N)')
plt.title('Thrust vs RPM')
plt.legend()
plt.grid(True)
plt.show()
