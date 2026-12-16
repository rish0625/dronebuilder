# Standard-library tools handle the command line, web server, and browser.
import argparse
import json
import threading
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

# NumPy validates inputs and creates arrays for the physics code.
import numpy as np

# Component classes used to build the drone model.
from drone_sim.drone import (
    Battery,
    Component,
    Drone,
    FlightController,
    Frame,
    Motor,
    Propeller,
)
# Helpers for thrust, moments, and motor speeds.
from drone_sim.forces import (
    calculate_hover_rpm,
    calculate_thrust_to_weight,
    calculate_total_moments,
    calculate_trim_rpms,
)
# Helpers for total mass, center of gravity, and inertia.
from drone_sim.mass_properties import (
    calculate_center_of_mass,
    calculate_inertia_tensor,
    calculate_total_mass,
)
# Flight simulation used by the trajectory plot.
from drone_sim.simulation import simulate_flight


# Find browser files relative to this script.
STATIC_DIR = Path(__file__).resolve().parent / "static"

# Starting values for the editor and model.
DEFAULTS = {
    "arm_length": 0.25,
    "frame_mass": 150.0,
    "motor_mass": 50.0,
    "battery_mass": 200.0,
    "fc_mass": 30.0,
    "propeller_mass": 20.0,
    "electronics_mass": 0.0,
    "battery_position": [0.0, 0.0, 0.0],
    "electronics_position": [0.0, 0.0, 0.0],
    "k_t": 1e-6,
    "k_q": 1e-7,
    "max_rpm": 20000.0,
    "spin_directions": [1, -1, 1, -1],
}


def build_drone(config):
    # Copy the settings so validation does not change the caller's data.
    if not isinstance(config, dict):
        raise ValueError("Drone configuration must be an object.")

    # Convert and validate settings before building the model.
    config = dict(config)
    scalar_keys = (
        "arm_length", "frame_mass", "motor_mass", "battery_mass", "fc_mass",
        "propeller_mass", "electronics_mass", "k_t", "k_q", "max_rpm",
    )
    for key in scalar_keys:
        try:
            config[key] = float(config[key])
        except (KeyError, TypeError, ValueError) as error:
            raise ValueError(f"Invalid or missing configuration value: {key}.") from error
        # Reject infinity and NaN; they cannot be used in the physics model.
        if not np.isfinite(config[key]):
            raise ValueError(f"{key} must be finite.")

    # Required sizes, masses, and motor values must be positive.
    # Optional electronics can have zero mass.
    if config["arm_length"] <= 0:
        raise ValueError("Arm length must be positive.")
    for key in ("frame_mass", "motor_mass", "battery_mass", "fc_mass", "propeller_mass"):
        if config[key] <= 0:
            raise ValueError(f"{key} must be positive.")
    if config["electronics_mass"] < 0:
        raise ValueError("Electronics mass cannot be negative.")
    for key in ("k_t", "k_q", "max_rpm"):
        if config[key] <= 0:
            raise ValueError(f"{key} must be positive.")

    for key in ("battery_position", "electronics_position"):
        try:
            config[key] = [float(value) for value in config[key]]
        except (KeyError, TypeError, ValueError) as error:
            raise ValueError(f"{key} must contain three coordinates.") from error
        # Each position needs three finite values: X, Y, and Z.
        if len(config[key]) != 3 or not np.all(np.isfinite(config[key])):
            raise ValueError(f"{key} must contain three finite coordinates.")

    try:
        spins = [float(value) for value in config["spin_directions"]]
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError("Spin directions must contain four values of +1 or -1.") from error
    # This layout has four motors. Their spin signs set the yaw torque direction.
    if len(spins) != 4 or any(value not in (-1, 1) for value in spins):
        raise ValueError("Spin directions must contain four values of +1 or -1.")
    config["spin_directions"] = spins

    # Place four motors on the diagonals. Arm length is the distance from the
    # center to each motor.
    arm = float(config["arm_length"])
    directions = np.array(
        [[1, 1], [-1, 1], [-1, -1], [1, -1]], dtype=float
    )
    directions /= np.linalg.norm(directions, axis=1)[:, None]
    positions = [
        (float(x * arm), float(y * arm), 0.0)
        for x, y in directions
    ]

    # Build the model. Motors and propellers share mount points; battery and
    # electronics positions can be set independently.
    frame = Frame(
        float(config["frame_mass"]),
        (arm * 2, arm * 2, 0.02),
        positions,
    )
    motors = [
        Motor(
            float(config["motor_mass"]),
            position,
            float(config["k_t"]),
            float(config["k_q"]),
            12.0,
            float(config["max_rpm"]),
            config["spin_directions"][index],
        )
        for index, position in enumerate(positions)
    ]
    battery = Battery(
        float(config["battery_mass"]),
        tuple(map(float, config["battery_position"])),
        0.0,
        12.0,
    )
    controller = FlightController(
        float(config["fc_mass"]), (0.0, 0.0, 0.0), []
    )
    propellers = [
        Propeller(float(config["propeller_mass"]), p, 0.13, 0.05)
        for p in positions
    ]
    electronics = Component(
        float(config["electronics_mass"]),
        tuple(map(float, config["electronics_position"])),
    )
    return Drone(
        frame,
        motors,
        battery,
        controller,
        propellers,
        antennas=[],
        additional_components=[electronics],
    )


def analyze(config):
    # Build the model and return results that can be sent as JSON.
    drone = build_drone(config)
    trim_rpms = calculate_trim_rpms(drone)
    return {
        "mass_g": calculate_total_mass(drone),
        "center_of_gravity_m": calculate_center_of_mass(drone).tolist(),
        "inertia_kg_m2": calculate_inertia_tensor(drone).tolist(),
        "hover_rpm": calculate_hover_rpm(drone),
        "trim_rpms": trim_rpms.tolist(),
        "trim_moments_nm": calculate_total_moments(drone, trim_rpms).tolist(),
        "thrust_to_weight": calculate_thrust_to_weight(drone),
    }


def run_simulation(request_data):
    # Start the drone at rest at the requested altitude, then run the simulation.
    config = request_data["config"]
    drone = build_drone(config)
    state = np.zeros(12)
    state[2] = float(request_data["initial_altitude"])
    solution = simulate_flight(
        drone,
        state,
        request_data["motor_rpms"],
        duration=float(request_data["duration"]),
        dt=float(request_data["dt"]),
    )
    times = solution.t.tolist()
    altitude = solution.y[2].tolist()
    # Add the touchdown point so the graph ends at zero altitude.
    landed = bool(solution.t_events and len(solution.t_events[0]) > 0)
    if landed:
        touchdown_time = float(solution.t_events[0][0])
        touchdown_altitude = 0.0
        if touchdown_time > times[-1]:
            times.append(touchdown_time)
            altitude.append(touchdown_altitude)
        else:
            altitude[-1] = touchdown_altitude
    return {
        "time_s": times,
        "altitude_m": altitude,
        "landed": landed,
    }





# Serve the browser files and API. Separate requests can run at the same time.
class DroneBuilderHandler(BaseHTTPRequestHandler):
    def _json_response(self, status, payload):
        # Send JSON that the browser can parse.
        body = json.dumps(payload, allow_nan=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        # Serve only the listed browser files.
        route = self.path.split("?", 1)[0]
        routes = {
            "/": ("index.html", "text/html; charset=utf-8"),
            "/index.html": ("index.html", "text/html; charset=utf-8"),
            "/static/styles.css": ("styles.css", "text/css; charset=utf-8"),
            "/static/app.js": ("app.js", "text/javascript; charset=utf-8"),
        }
        if route not in routes:
            # Return 404 for unknown paths.
            self.send_error(404)
            return

        filename, content_type = routes[route]
        try:
            body = (STATIC_DIR / filename).read_bytes()
        except OSError:
            self.send_error(404, "Static app file was not found.")
            return

        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        self.wfile.write(body)

    def do_POST(self):
        # Accept only the analysis and simulation endpoints.
        if self.path not in ("/api/analyze", "/api/simulate"):
            self.send_error(404)
            return
        try:
            # Limit request size before reading the body.
            length = int(self.headers.get("Content-Length", "0"))
            if length <= 0 or length > 65536:
                raise ValueError("Request body must be between 1 byte and 64 KB.")
            request_data = json.loads(self.rfile.read(length))
            # Run the requested operation and send its result as JSON.
            if self.path == "/api/analyze":
                result = analyze(request_data)
            else:
                result = run_simulation(request_data)
            self._json_response(200, result)
        # Invalid input gets a 400. Unexpected errors get a 500.
        except (KeyError, TypeError, ValueError, OverflowError, np.linalg.LinAlgError) as error:
            self._json_response(400, {"error": str(error)})
        except Exception as error:
            self._json_response(500, {"error": f"Unexpected simulation error: {error}"})

    def log_message(self, format, *args):
        # Print each request using the standard server log format.
        print(f"[{self.log_date_time_string()}] {format % args}")


def main():
    # Read launch options and start the local server.
    parser = argparse.ArgumentParser(description="Run the DroneBuilder browser editor.")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()

    # Read the assigned port (useful when --port 0 requests a free port).
    server = ThreadingHTTPServer((args.host, args.port), DroneBuilderHandler)
    url = f"http://{args.host}:{server.server_port}/"
    print(f"DroneBuilder is running at {url} (press Ctrl+C to stop).")
    # Open the page after the server starts, unless --no-browser was given.
    if not args.no_browser:
        threading.Timer(0.5, webbrowser.open, args=(url,)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nStopping DroneBuilder.")
    finally:
        # Close the socket so the port is available again.
        server.server_close()


if __name__ == "__main__":
    main()
