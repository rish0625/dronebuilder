*What the program does*
This project models a quadcopter’s mass properties and basic flight physics. It calculates total mass, center of gravity, inertia, motor thrust, gravity, hover RPM, and the forces and torques that cause the drone to move or rotate. It can also simulate a flight from motor RPM commands and plot altitude over time.

*How to use it for your drone*
Enter your parts’ masses in grams and their positions in metres. For your actual motors and propellers, update the thrust and torque coefficients and maximum RPM in the model; the editor currently lets you change arm length and some component masses, while other values are fixed in code. Then compare the estimated hover RPM and thrust-to-weight ratio, and try different motor commands in the simulation.