import numpy as np

from scipy.integrate import solve_ivp
from drone_sim.dynamics import equations_of_motion

def simulate_flight(drone, initial_state, motor_rpms, duration=5.0, dt=0.01):
    """Integrate the 12-element flight state under constant or callable RPMs.

    ``motor_rpms`` may be an RPM sequence or a function of simulation time.
    The simulation stops at ``duration`` or when the drone reaches ground
    level while descending.
    """
    initial_state = np.asarray(initial_state, dtype=float)
    if initial_state.shape != (12,):
        raise ValueError("Initial state must have 12 elements.")
    if not np.all(np.isfinite(initial_state)):
        raise ValueError("Initial state values must be finite.")
    if initial_state[2] < 0:
        raise ValueError("Initial altitude cannot be below ground level.")

    if not np.isfinite(duration) or not np.isfinite(dt) or duration <= 0 or dt <= 0:
        raise ValueError("Duration and timestep must be finite and positive.")

    time_points = np.linspace(0, duration, int(np.ceil(duration / dt)) + 1)

    def dynamics(t, state):
        # Support constant or time-dependent RPM commands
        rpms = (
            motor_rpms(t)
            if callable(motor_rpms)
            else motor_rpms
        )

        return equations_of_motion(t, state, drone, rpms)

    def ground_contact(t, state):
        return state[2]

    ground_contact.terminal = True
    ground_contact.direction = -1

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
