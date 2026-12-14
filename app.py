# Standard-library modules provide command-line parsing, JSON transport, the
# local HTTP server, and delayed browser launch; none of these do drone physics.
import argparse
import json
import threading
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

# NumPy is used here to validate numeric input and create arrays for the
# existing physics APIs, which expect numeric vectors rather than JSON lists.
import numpy as np

# These classes are the data model: build_drone translates browser settings
# into the component objects consumed by the calculations below.
from drone_sim.drone import (
    Battery,
    Component,
    Drone,
    FlightController,
    Frame,
    Motor,
    Propeller,
)
# Force helpers derive motor speeds, moments, and lift performance from a Drone.
from drone_sim.forces import (
    calculate_hover_rpm,
    calculate_thrust_to_weight,
    calculate_total_moments,
    calculate_trim_rpms,
)
# Mass-property helpers aggregate each component's mass and position.
from drone_sim.mass_properties import (
    calculate_center_of_mass,
    calculate_inertia_tensor,
    calculate_total_mass,
)
# The flight integrator advances the physics model through time for the plot.
from drone_sim.simulation import simulate_flight


# Resolve assets relative to this script so the server works from any cwd.
STATIC_DIR = Path(__file__).resolve().parent / "static"

# Shared starter values populate the editor and initial physics model.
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
    # Convert browser-submitted settings into the component model shared by
    # analysis and simulation. Copy first so normalization does not mutate the
    # caller's dictionary (which may be reused for another request).
    if not isinstance(config, dict):
        raise ValueError("Drone configuration must be an object.")

    # Normalize and validate browser inputs before creating physical components.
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
        # JSON can carry values like very large numbers; reject infinities
        # and NaNs because they break the later geometry and physics.
        if not np.isfinite(config[key]):
            raise ValueError(f"{key} must be finite.")

    # These checks encode physical constraints that depend on the field: sizes,
    # masses of required parts, and motor coefficients must be positive, while
    # optional electronics may be absent (zero mass).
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
        # Positions are three-dimensional xyz coordinates; validate both shape
        # and values before passing them to component constructors.
        if len(config[key]) != 3 or not np.all(np.isfinite(config[key])):
            raise ValueError(f"{key} must contain three finite coordinates.")

    try:
        spins = [float(value) for value in config["spin_directions"]]
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError("Spin directions must contain four values of +1 or -1.") from error
    # This app builds a four-motor layout, and each motor's sign determines
    # whether its propeller reaction torque adds or cancels the yaw moment.
    if len(spins) != 4 or any(value not in (-1, 1) for value in spins):
        raise ValueError("Spin directions must contain four values of +1 or -1.")
    config["spin_directions"] = spins

    # Place four motors symmetrically around the center at the selected arm
    # length. I normalized the diagonal vectors making arm_length the radial
    # distance from the center, not the x/y projection of that distance.
    arm = float(config["arm_length"])
    directions = np.array(
        [[1, 1], [-1, 1], [-1, -1], [1, -1]], dtype=float
    )
    directions /= np.linalg.norm(directions, axis=1)[:, None]
    positions = [
        (float(x * arm), float(y * arm), 0.0)
        for x, y in directions
    ]

    # Assemble all parts into the shared physics model. Motor and propeller
    # locations use the same points, so thrust forces act at the motor mounts;
    # battery/electronics positions remain independently configurable and
    # therefore affect center of mass and inertia.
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
    # This is the analysis API's single entry point: builds the model once, then
    # return plain Python values that can be serialized directly as JSON.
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
    # Convert one browser request into a flight simulation and plot data. The
    # 12-value state layout is defined by the dynamics module; start at rest and
    # let the user-provided altitude set its vertical position.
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
    # The integrator records ground contact as an event, separately from its
    # regular time samples. Add/replace the final sample so the graph visibly
    # reaches zero altitude at the actual touchdown time.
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





# Serve a small, fixed set of browser files and expose the two API operations.
# ThreadingHTTPServer lets a slow simulation request run without blocking
# unrelated requests from the browser.
class DroneBuilderHandler(BaseHTTPRequestHandler):
    def _json_response(self, status, payload):
        # Encode API results for fetch(). Disallow NaN/Infinity because they are
        # not valid JSON numbers and would make the browser response unparsable.
        body = json.dumps(payload, allow_nan=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        # Use an explicit route table instead of mapping arbitrary URL paths to
        # disk paths; this limits reads to the intended static app files.
        route = self.path.split("?", 1)[0]
        routes = {
            "/": ("index.html", "text/html; charset=utf-8"),
            "/index.html": ("index.html", "text/html; charset=utf-8"),
            "/static/styles.css": ("styles.css", "text/css; charset=utf-8"),
            "/static/app.js": ("app.js", "text/javascript; charset=utf-8"),
        }
        if route not in routes:
            # Unknown URLs should not fall through to filesystem lookup.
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
        # Accept only the two supported API operations before reading a body.
        if self.path not in ("/api/analyze", "/api/simulate"):
            self.send_error(404)
            return
        try:
            # Bound request size before reading it so malformed/oversized
            # browser input cannot consume unbounded memory in this server.
            length = int(self.headers.get("Content-Length", "0"))
            if length <= 0 or length > 65536:
                raise ValueError("Request body must be between 1 byte and 64 KB.")
            request_data = json.loads(self.rfile.read(length))
            # Both handlers return ordinary dictionaries/lists; serialization
            # and HTTP headers are centralized in _json_response above.
            if self.path == "/api/analyze":
                result = analyze(request_data)
            else:
                result = run_simulation(request_data)
            self._json_response(200, result)
        # Input and model validation failures are client errors (400), while an
        # unexpected bug in a calculation is reported as a server error (500).
        except (KeyError, TypeError, ValueError, OverflowError, np.linalg.LinAlgError) as error:
            self._json_response(400, {"error": str(error)})
        except Exception as error:
            self._json_response(500, {"error": f"Unexpected simulation error: {error}"})

    def log_message(self, format, *args):
        # Keep the standard request log format while sending it to the console.
        print(f"[{self.log_date_time_string()}] {format % args}")


def main():
    # Parse launch options, start the local server, and optionally open its URL.
    # Binding to loopback by default keeps this development UI on the local
    # machine unless the caller explicitly chooses another host.
    parser = argparse.ArgumentParser(description="Run the DroneBuilder browser editor.")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()

    # Read server_port after binding so --port 0 can request an available port.
    server = ThreadingHTTPServer((args.host, args.port), DroneBuilderHandler)
    url = f"http://{args.host}:{server.server_port}/"
    print(f"DroneBuilder is running at {url} (press Ctrl+C to stop).")
    # A short timer gives the listening socket time to start before the browser
    # sends its first page request; --no-browser supports headless use.
    if not args.no_browser:
        threading.Timer(0.5, webbrowser.open, args=(url,)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nStopping DroneBuilder.")
    finally:
        # Release the listening socket whether shutdown was requested normally
        # or by Ctrl+C, allowing the port to be reused promptly.
        server.server_close()


if __name__ == "__main__":
    main()
