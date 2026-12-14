# dronebuilder
A working Python-based 6-DOF quadcopter flight dynamics simulator.

## Installation and Setup

DroneBuilder runs locally through your web browser, with Python handling all the physics calculations and simulations. You won't need to install any additional web development frameworks.

### 1. Prerequisites

Make sure you get the following installed:

- Python 3
- pip (Python package installer)
- Git (if cloning the repository)

### 2. Download the Repository

Clone this repository or download it as a ZIP file and extract it. Open the project folder in VS Code or any IDE. If you have Github Desktop, you can open it that way, I recommend using desktop as that is what I use to access repositories in general.

Make sure your terminal is in the root directory of the project.

### 3. Install Dependencies

Run the following command in your terminal to install the required Python libraries for this project:

```bash
python -m pip install -r requirements.txt
```
You can look through the requirements page to see some of the libraries used for this project.


### 4. Run DroneBuilder

Once all the dependencies are installed, run:

```bash
python app.py
```

The dashboard should automatically open in your default web browser. If it does not, navigate to:

```
http://127.0.0.1:8000
```

The dashboard should look like this:

![alt text](image.png)

### 5. Using the Simulator

Once the dashboard is open, you can:

- Input your own drone component specifications and mass distribution.
- Visualize your drone's component layout and center of gravity.
- Analyze mass properties, inertia, hover RPM, trim RPMs, and thrust-to-weight ratio.
- Adjust individual motor RPMs and simulate the drone's flight dynamics.

Feel free to experiment with different component configurations and see how your design choices affect the overall performance of the drone!

To stop the application, press `Ctrl + C` in the terminal.
