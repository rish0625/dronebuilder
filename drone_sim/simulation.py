import numpy as np

from scipy.integrate import solve_ivp
from drone_sim.dynamics import equations_of_motion

def simulate_flight(drone, initial_state, motor_rpms, duration=5.0, dt=0.01):
    # Validate the state and time settings before passing them to the integrator.
    initial_state = np.asarray(initial_state, dtype=float)
    if initial_state.shape != (12,):
        raise ValueError("Initial state must have 12 elements.")
    if not np.all(np.isfinite(initial_state)):
        raise ValueError("Initial state values must be finite.")
    if initial_state[2] < 0:
        raise ValueError("Initial altitude cannot be below ground level.")

    if not np.isfinite(duration) or not np.isfinite(dt) or duration <= 0 or dt <= 0:
        raise ValueError("Duration and timestep must be finite and positive.")

    # Request output samples no farther apart than the selected timestep.
    time_points = np.linspace(0, duration, int(np.ceil(duration / dt)) + 1)

    # Evaluate either a constant RPM vector or a controller function of time.
    def dynamics(t, state):
        # Support constant or time-dependent RPM commands
        rpms = (
            motor_rpms(t)
            if callable(motor_rpms)
            else motor_rpms
        )

        return equations_of_motion(t, state, drone, rpms)

    # Stop integration on the descending crossing of ground altitude.
    def ground_contact(t, state):
        return state[2]

    ground_contact.terminal = True
    ground_contact.direction = -1

    # Integrate the 12-state equations with SciPy's adaptive RK45 solver.
    solution = solve_ivp(
        dynamics,
        (0, duration),
        initial_state,
        t_eval=time_points,
        method="RK45",
        rtol=1e-6,
        atol=1e-8,
        max_step=dt,
        events=ground_contact
    )

    if not solution.success:
        raise RuntimeError(solution.message)

    return solution
