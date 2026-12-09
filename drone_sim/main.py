"""Interactive quadcopter mass and layout editor.

Run with ``python -m drone_sim.main``. Lengths are in metres and masses in grams.
"""

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from matplotlib.widgets import TextBox

from drone_sim.drone import Battery, Drone, FlightController, Frame, Motor, Propeller

from drone_sim.mass_properties import (
    calculate_total_mass,
    calculate_center_of_mass,
    calculate_inertia_tensor
)

def create_editor():
    # These are the starting values. The text fields below update them while
    # the window is open.
    arm_length = 0.25
    motor_mass = 50.0
    battery_mass = 200.0
    frame_mass = 150.0

    # Each arm points toward a corner. Normalizing the directions keeps the
    # arm length equal to the center-to-motor distance.
    directions = np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]], dtype=float)
    directions /= np.linalg.norm(directions, axis=1)[:, None]

    def positions(distance):
        return [(float(x * distance), float(y * distance), 0.0)
                for x, y in directions]

    # Build the drone from the same component objects shown in the table. The
    # flight controller and propeller masses stay fixed for now.
    positions_now = positions(arm_length)
    frame = Frame(frame_mass, (arm_length * 2, arm_length * 2, 0.02), positions_now)
    motors = [Motor(motor_mass, p, 1e-6, 1e-7, 12.0, 10000,
                    1 if index % 2 == 0 else -1)
              for index, p in enumerate(positions_now)]
    
    battery = Battery(battery_mass, (0.0, 0.0, 0.0), 0.0, 12.0)
    flight_controller = FlightController(30.0, (0.0, 0.0, 0.0), [])
    propellers = [Propeller(20.0, p, 0.13, 0.05) for p in positions_now]
    drone = Drone(frame, motors, battery, flight_controller, propellers, [], [])

    # Keep the drawing, component table, and controls in separate areas so
    # changing a value does not require rebuilding the whole figure.
    fig = plt.figure(figsize=(14, 8), facecolor="#f3f6fb")
    ax = fig.add_axes([0.05, 0.41, 0.40, 0.45], facecolor="#fbfcff")
    table_ax = fig.add_axes([0.49, 0.41, 0.48, 0.45], facecolor="#fbfcff")

    fig.suptitle("Quadcopter mass and layout editor", y=0.98, fontsize=17,
                 weight="bold", color="#26334a")
    
    ax.set_title("Top view", loc="left", fontsize=12, color="#37445b", pad=10)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.grid(True, alpha=0.22, color="#9eabc0")

    ax.spines[["top", "right"]].set_visible(False)

    arm_lines = [ax.plot([], [], color="#72809a", linewidth=6,
                         solid_capstyle="round", zorder=1)[0] for _ in range(4)]
    motor_scatter = ax.scatter([], [], s=420, color="#3478c8", edgecolors="white",
                               linewidths=2, zorder=3, label="Motors")
    battery_shape = Rectangle((-0.09, -0.055), 0.18, 0.11,
                              facecolor="#f0a23b", edgecolor="white",
                              linewidth=2, zorder=2, label="Battery")
    
    ax.add_patch(battery_shape)
    ax.scatter([0], [0], s=55, marker="s", color="#46536b", edgecolors="white",
               linewidths=1, zorder=4, label="Frame center")
    ax.legend(loc="upper right", frameon=False)

    table_ax.axis("off")
    # The user can type a value and press Enter to update the model.
    fields = [
        ("Arm length (m)", arm_length, 0.10, 0.60),
        ("Motor mass (g)", motor_mass, 10, 300),
        ("Battery mass (g)", battery_mass, 50, 1000),
        ("Frame mass (g)", frame_mass, 50, 1000),
    ]

    # Give the live results most of the lower row and keep the input fields in
    # a smaller panel beside them.
    stats_ax = fig.add_axes([0.05, 0.07, 0.63, 0.27], facecolor="#eaf0f8")
    stats_ax.set_xticks([])
    stats_ax.set_yticks([])
    for spine in stats_ax.spines.values():
        spine.set_color("#dce3ed")
    stats_ax.set_title("Live mass properties", loc="left", fontsize=10,
                       color="#37445b", pad=7)
    stats_text = stats_ax.text(0.02, 0.83, "", va="top", ha="left",
                               fontsize=8, family="monospace", color="#26334a",
                               transform=stats_ax.transAxes)

    controls_ax = fig.add_axes([0.72, 0.07, 0.25, 0.27], facecolor="#eaf0f8")
    controls_ax.set_xticks([])
    controls_ax.set_yticks([])
    for spine in controls_ax.spines.values():
        spine.set_color("#dce3ed")
    controls_ax.set_title("Adjust values", loc="left", fontsize=10,
                          color="#37445b", pad=7)
    field_ys = (0.255, 0.195, 0.135, 0.075)
    entry_axes = [fig.add_axes([0.82, y, 0.13, 0.035]) for y in field_ys]
    label_centers = (0.765, 0.543, 0.320, 0.098)
    for (label, _value, _minimum, _maximum), y in zip(fields, label_centers):
        controls_ax.text(0.04, y, label, ha="left", va="center", fontsize=8,
                         color="#37445b", transform=controls_ax.transAxes)
    entries = [TextBox(axis, "", initial=f"{value:g}", color="#ffffff",
                       hovercolor="#f3f6fb", label_pad=0.04)
               for axis, (label, value, _minimum, _maximum)
               in zip(entry_axes, fields)]
    
    fig._editor_widgets = entries  # Keep the text boxes alive for Matplotlib.
    values = [field[1] for field in fields]

    table = None

    def update(_value):
        nonlocal table
        # Arm length sets the motor positions. Update the existing component
        # objects so the table and drone model always show the same values.
        arm, m_mass, b_mass, f_mass = values
        positions_now = positions(arm)

        frame.mass = f_mass
        frame.dimensions = (arm * 2, arm * 2, 0.02)
        frame.motor_positions = positions_now
        battery.mass = b_mass

        for index, (motor, position, propeller) in enumerate(zip(motors, positions_now, propellers)):
            motor.mass = m_mass
            motor.position = position
            motor.spin_direction = 1 if index % 2 == 0 else -1
            propeller.position = position

        for line, direction in zip(arm_lines, directions):
            line.set_data([0, direction[0] * arm], [0, direction[1] * arm])
        motor_scatter.set_offsets(np.array(positions_now)[:, :2])
        extent = arm * 1.25
        ax.set_xlim(-extent, extent)
        ax.set_ylim(-extent, extent)

        # These are the component centroid positions used in the mass model.
        rows = []
        for component, label, status in [
            (frame, "Frame", "Variable"),
            *[(motor, f"Motor {i + 1}", "Variable") for i, motor in enumerate(motors)],
            (battery, "Battery", "Variable"),
            (flight_controller, "Flight controller", "Fixed"),
            *[(propeller, f"Propeller {i + 1}", "Fixed mass")
              for i, propeller in enumerate(propellers)],
        ]:
            x, y, z = component.get_position()
            rows.append([label, f"{component.get_mass():.1f}", f"({x:.3f}, {y:.3f}, {z:.3f})", status])

        if table is None:
            # Create the table once. Later edits only replace cell text, which
            # avoids rebuilding the table on every change.
            table = table_ax.table(
                cellText=rows,
                colLabels=["Component", "Mass (g)", "Centroid (m)", "Mass setting"],
                cellLoc="center",
                colLoc="center",
                loc="center",
                colWidths=[0.28, 0.16, 0.34, 0.22],
            )

            table.auto_set_font_size(False)
            table.set_fontsize(8.5)
            table.scale(1.0, 1.15)

            for (row, col), cell in table.get_celld().items():
                cell.set_edgecolor("#dce3ed")
                if row == 0:
                    cell.set_facecolor("#e6edf7")
                    cell.get_text().set_weight("bold")
                    cell.get_text().set_color("#26334a")
                else:
                    cell.set_facecolor("#ffffff" if row % 2 else "#f3f6fb")
        else:
            for row_index, row in enumerate(rows, start=1):
                for col_index, value in enumerate(row):
                    table[(row_index, col_index)].get_text().set_text(value)

        table_ax.set_title("Component masses and centroid positions",
                           loc="left", fontsize=12, color="#37445b", pad=12)
        # Mass is stored in grams, while the inertia function converts it to
        # kilograms. The center of gravity stays in metres.
        mass = calculate_total_mass(drone)
        cg = calculate_center_of_mass(drone)
        inertia = calculate_inertia_tensor(drone)
        tensor_rows = "\n".join(
            "  [" + ", ".join(f"{value:.6f}" for value in row) + "]"
            for row in inertia
        )
        stats_text.set_text(
            f"Total mass: {mass:.1f} g ({mass / 1000:.3f} kg)    "
            f"Center of gravity (m): ({cg[0]:.4f}, {cg[1]:.4f}, {cg[2]:.4f})\n"
            f"Inertia tensor (kg*m^2):\n{tensor_rows}"
        )
        fig.canvas.draw_idle()

    def submit_entry(index, text):
        # Ignore invalid text and keep entered values in a sensible range.
        try:
            value = float(text)
            if not np.isfinite(value):
                raise ValueError
        except ValueError:
            entries[index].set_val(f"{values[index]:g}")
            return
        
        _label, _initial, minimum, maximum = fields[index]
        values[index] = min(max(value, minimum), maximum)
        entries[index].set_val(f"{values[index]:g}")
        update(None)

    # Connect the text boxes to the update function. The lambda captures the index so each box updates the correct value.
    for index, entry in enumerate(entries):
        entry.on_submit(lambda text, i=index: submit_entry(i, text))
    update(None)
    return fig, drone, frame, motors, battery


if __name__ == "__main__":
    editor = create_editor()
    plt.show()
    
