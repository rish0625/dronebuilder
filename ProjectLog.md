*ENAE380 DroneBuilder Project Log*

Goal: Developing a Python-based flight dynamics simulator for multirotor drones, starting with the mathematical and physics-based model rather than the graphical interface. The goal is to create a program where a user can define the physical characteristics of a drone, including its dimensions, mass, motor locations, propeller configuration, and other components. From these inputs, the program would calculate important properties such as the center of mass and moment of inertia tensor, and then use rigid-body dynamics to model the drone's six degrees of freedom.

*Day 1*
* Establishing project structure with a GitHub Repository
* Created a drone simulation folder to hold physics files that determine a potential drones physics characteristics and relative information
* Installed [numpy scipy matplotlib pytest] for this project, to run operations on arrays, vectors, tensors, differential equations, matlab plotting, and testing, all of which are essential to the basic physics and mapping for the drone
* Created some baseline functions for the motor in motor.py, and tested its baseline in the test_motor.py file.

*Day 2*
* Added torque calculations to motor.py
* Created more test criteria to test the motor.py function, criteria includes calculations 
in different scenarios of input
* Wrote a motor_demo display for user to input and test different RPMs and coefficients
* Created a thrust plot file to plot the drones information

*Day 3*
* Created classes in drone.py that holds each of the main components, the overall drone class accounts for some of the external components, and the following classes are particular to each main component (Frame, Motor, Battery, Flight Controller, Propellor, Antenna). I created a final class for the external components, jsut so they are accounted for.
* In mass_properties.py, I created functions to calculate total mass, center of mass, and the inertia tensor. These functions will be used in the drone dynamics that I will work on later.
* Created a test case for the mass_properties file and tested the total mass function.

*Day 4*
* Testing the other two mass_properties.py functions in the test_mass_prop.py file. Center of mass test and moment of inertia test failed because there is no default class, so that is a capability I will add
* Solved the first test case failure by adding extra component values so default case doesn't need to be called.

*Day 20*
* Designed a GUI interface with the goal of creating a slider that can update specific values and thus the drones characteristics
* Added total mass, center of gravity, and moment of inertia tensor calculations, and included them in the visual interface

*Day 21*
* Added a forces file that does the drone dynamics: motor, total and max thrust, reaction and total moment, gravitational force, net level force, hover rpm, and a ratio between thrust and weight.
* Developed a testing file for all flight physics, wheich creates a test dron object and compares force functions to correct output.

*Day 22*
* Created a coordinate transform script that translates forces into vertical and horizontal directions, going from World from to Body from and back. This includes rotations in all three axises, combined drone attitude, proper rotation validation, and rotation matrix validation.
* Devised a test program to check the math and physics calculations for all coordinate transform functions

*Day 24*
* Created a dynamics script that takes force calculations and calculates linear and angular dynamics, and follow into 4 governing equations solved in one function. 
* Debugged some issues in dynamics.py where mass wasn't calculated in g versus kg, in main.py I had initially limited motor RPM and for specific drone that I am working on, I had to increase the RPM limit, and in forces.py the hover calculation now can report whether motors can or can't produce enough thrust
* Also included a test_dynamics.py that creates a GUI through create_editor(), sending to pytest tests with self-contained drone values

*Goals for Final Project before Last Update*
--> I want this project to serve as a physics calculator for any drone that I intend to build, so I want it to be able to take frame, motor, and other characteristics from a user who bought the parts or are looking online to build one, and wants to see a simulated output.

*Day 25*
* Moved the drone’s settings into a dictionary and expanded the GUI to edit component masses and positions, motor performance, and individual spin directions, with live center of gravity and inertia updates. 
* Added a motor trim solver and made antennas default to an empty list.
* Matlib plot was very slow to load the entire simulation, I initially decided to switch to Streamlist as an browser to display the GUI, but that was incompatible with ARM64. Instead, I looked online and watched some tutorials on how to create a local browser with HTML, CSS and Java, and integrated that into the project.
* Went over all the code and made final comments to explain all code blocks.

*Day 26*
* Added more comments, and updated ReadMe