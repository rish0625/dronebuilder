# This was my initial attempt at a GUI for editing the drone mass model. It is not currently used in the main simulation, but it can be run as a standalone script to visualize and modify the drone's mass properties. 
# The GUI allows users to adjust component masses, positions, and motor performance.

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from matplotlib.widgets import TextBox

from drone_sim.drone import Battery, Drone, FlightController, Frame, Motor, Propeller, Component

from drone_sim.mass_properties import (
    calculate_total_mass,
    calculate_center_of_mass,
    calculate_inertia_tensor
)

def create_editor():
    # These are the starting values. The text fields below update them while
    # the window is open.
    values = {
        # Geometry
        "arm_length": 0.25,

        # Component masses (g)
        "motor_mass": 50.0,
        "battery_mass": 200.0,
        "frame_mass": 150.0,
        "fc_mass": 30.0,
        "propeller_mass": 20.0,
        "electronics_mass": 0.0,

        # Battery position (m)
        "battery_x": 0.0,
        "battery_y": 0.0,
        "battery_z": 0.0,

        # Additional electronics position (m)
        "electronics_x": 0.0,
        "electronics_y": 0.0,
        "electronics_z": 0.0,

        # Motor performance
        "k_t": 1e-6,
        "k_q": 1e-7,
        "max_rpm": 20000.0,

        # Viewed from above: +1 is CCW and -1 is CW.
        "motor_1_spin": 1,
        "motor_2_spin": -1,
        "motor_3_spin": 1,
        "motor_4_spin": -1,
    }

    # Each arm points toward a corner. Normalizing the directions keeps the
    # arm length equal to the center-to-motor distance.
    directions = np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]], dtype=float)
    directions /= np.linalg.norm(directions, axis=1)[:, None]

    def positions(distance):
        return [(float(x * distance), float(y * distance), 0.0)
                for x, y in directions]

    # Build the drone from the same component objects shown in the table.
    # These defaults are updated from the GUI text boxes below.
    arm_length = values["arm_length"]
    positions_now = positions(arm_length)

    frame = Frame(
        values["frame_mass"],
        (arm_length * 2, arm_length * 2, 0.02),
        positions_now
    )

    motors = [
        Motor(
            values["motor_mass"],
            p,
            values["k_t"],
            values["k_q"],
            12.0,
            values["max_rpm"],
            values[f"motor_{index + 1}_spin"]
        )
        for index, p in enumerate(positions_now)
    ]

    battery = Battery(
        values["battery_mass"],
        (
            values["battery_x"],
            values["battery_y"],
            values["battery_z"]
        ),
        0.0,
        12.0
    )

    flight_controller = FlightController(
        values["fc_mass"],
        (0.0, 0.0, 0.0),
        []
    )

    propellers = [
        Propeller(
            values["propeller_mass"],
            p,
            0.13,
            0.05
        )
        for p in positions_now
    ]

    electronics = Component(
        values["electronics_mass"],
        (
            values["electronics_x"],
            values["electronics_y"],
            values["electronics_z"]
        )
    )

    drone = Drone(
        frame,
        motors,
        battery,
        flight_controller,
        propellers,
        antennas=[],
        additional_components=[electronics]
    )

    # Keep the drawing, component table, and controls in separate areas so
    # changing a value does not require rebuilding the whole figure.
    fig = plt.figure(figsize=(16, 10), facecolor="#f3f6fb")
    ax = fig.add_axes([0.05, 0.53, 0.40, 0.37], facecolor="#fbfcff")
    table_ax = fig.add_axes([0.49, 0.53, 0.48, 0.37], facecolor="#fbfcff")

    fig.suptitle("Quadcopter mass and layout editor", y=0.98, fontsize=17, weight="bold", color="#26334a")
    
    ax.set_title("Top view", loc="left", fontsize=12, color="#37445b", pad=10)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.grid(True, alpha=0.22, color="#9eabc0")

    ax.spines[["top", "right"]].set_visible(False)

    arm_lines = [ax.plot([], [], color="#72809a", linewidth=6, solid_capstyle="round", zorder=1)[0] for _ in range(4)]
    motor_scatter = ax.scatter([], [], s=420, color="#3478c8", edgecolors="white", linewidths=2, zorder=3, label="Motors")
    battery_shape = Rectangle((-0.09, -0.055), 0.18, 0.11, facecolor="#f0a23b", edgecolor="white", linewidth=2, zorder=2, label="Battery")
    
    ax.add_patch(battery_shape)
    ax.scatter([0], [0], s=55, marker="s", color="#46536b", edgecolors="white", linewidths=1, zorder=4, label="Frame center")
    cg_marker = ax.scatter(
        [],
        [],
        s=100,
        marker="x",
        color="#dc2626",
        linewidths=2.5,
        zorder=6,
        label="Center of gravity"
    )

    electronics_marker = ax.scatter(
        [],
        [],
        s=80,
        marker="D",
        color="#16a34a",
        edgecolors="white",
        zorder=5,
        label="Electronics"
    )
    ax.legend(loc="upper right", frameon=False)

    table_ax.axis("off")

    # Editable fields:
    # (dictionary key, display label, minimum, maximum)

    field_groups = [
        (
            "Geometry and mass",
            [
                ("arm_length", "Arm length (m)", 0.05, 1.0),
                ("frame_mass", "Frame (g)", 1, 5000),
                ("motor_mass", "Motor (g)", 1, 1000),
                ("battery_mass", "Battery (g)", 1, 5000),
                ("fc_mass", "FC (g)", 1, 500),
                ("propeller_mass", "Propeller (g)", 1, 500),
            ]
        ),
        (
            "Component placement",
            [
                ("battery_x", "Battery X (m)", -1, 1),
                ("battery_y", "Battery Y (m)", -1, 1),
                ("battery_z", "Battery Z (m)", -1, 1),
                ("electronics_mass", "Electronics (g)", 0, 5000),
                ("electronics_x", "Electronics X (m)", -1, 1),
                ("electronics_y", "Electronics Y (m)", -1, 1),
                ("electronics_z", "Electronics Z (m)", -1, 1),
            ]
        ),
        (
            "Motor performance",
            [
                ("k_t", "Thrust coeff.", 1e-10, 1e-2),
                ("k_q", "Torque coeff.", 1e-10, 1e-2),
                ("max_rpm", "Maximum RPM", 100, 100000),
                ("motor_1_spin", "Motor 1 spin (+1/-1)", -1, 1),
                ("motor_2_spin", "Motor 2 spin (+1/-1)", -1, 1),
                ("motor_3_spin", "Motor 3 spin (+1/-1)", -1, 1),
                ("motor_4_spin", "Motor 4 spin (+1/-1)", -1, 1),
            ]
        )
    ]

    entries = {}
    field_limits = {}

    # Create three columns of input fields
    for col, (title, fields) in enumerate(field_groups):

        left = 0.05 + col * 0.315
        fig.text(
            left,
            0.475,
            title,
            fontsize=11,
            weight="bold",
            color="#37445b"
        )

        for row, (key, label, minimum, maximum) in enumerate(fields):

            y = 0.43 - row * 0.038
            fig.text(
                left,
                y + 0.012,
                label,
                fontsize=9,
                va="center",
                color="#37445b"
            )

            entry_ax = fig.add_axes([
                left + 0.14,
                y,
                0.13,
                0.026
            ])

            entries[key] = TextBox(
                entry_ax,
                "",
                initial=f"{values[key]:g}",
                color="#ffffff",
                hovercolor="#f3f6fb"
            )
            field_limits[key] = (minimum, maximum)

    # Live mass properties panel
    stats_ax = fig.add_axes([0.05, 0.035, 0.90, 0.135], facecolor="#eaf0f8")

    stats_ax.set_xticks([])
    stats_ax.set_yticks([])

    for spine in stats_ax.spines.values():
        spine.set_color("#dce3ed")

    stats_ax.set_title(
        "Live mass properties",
        loc="left",
        fontsize=10,
        color="#37445b",
        pad=7
    )

    stats_text = stats_ax.text(
        0.02,
        0.85,
        "",
        va="top",
        ha="left",
        fontsize=9,
        family="monospace",
        color="#26334a",
        transform=stats_ax.transAxes
    )

    # Keep widgets alive
    fig._editor_widgets = list(entries.values())

    table = None

    def update(_value):
        nonlocal table

        arm = values["arm_length"]
        positions_now = positions(arm)

        # Update frame
        frame.mass = values["frame_mass"]
        frame.dimensions = (arm * 2, arm * 2, 0.02)
        frame.motor_positions = positions_now

        # Update battery
        battery.mass = values["battery_mass"]
        battery.position = (
            values["battery_x"],
            values["battery_y"],
            values["battery_z"]
        )

        # Update flight controller
        flight_controller.mass = values["fc_mass"]

        # Update additional electronics
        electronics.mass = values["electronics_mass"]
        electronics.position = (
            values["electronics_x"],
            values["electronics_y"],
            values["electronics_z"]
        )

        # Update motors and propellers
        for index, (motor, position, propeller) in enumerate(zip(motors, positions_now, propellers)):
            motor.mass = values["motor_mass"]
            motor.position = position
            motor.k_t = values["k_t"]
            motor.k_q = values["k_q"]
            motor.max_rpm = values["max_rpm"]
            motor.spin_direction = values[f"motor_{index + 1}_spin"]

            propeller.mass = values["propeller_mass"]
            propeller.position = position


        # Battery and electronics positions are updated in the drawing, while the arm lines and motor positions are updated to reflect the new arm length. 
        # The component table is also updated to show the current mass and centroid positions of each component. 
        # Finally, the live mass properties panel is updated with the total mass, center of gravity, and inertia tensor of the drone.
        for line, direction in zip(arm_lines, directions):
            line.set_data([0, direction[0] * arm], [0, direction[1] * arm])
        motor_scatter.set_offsets(np.array(positions_now)[:, :2])
        battery_shape.set_xy((
            values["battery_x"] - battery_shape.get_width() / 2,
            values["battery_y"] - battery_shape.get_height() / 2
        ))

        extent = max(
            arm * 1.25,
            abs(values["battery_x"]) + 0.12,
            abs(values["battery_y"]) + 0.12,
            abs(values["electronics_x"]) + 0.05,
            abs(values["electronics_y"]) + 0.05
        )
        ax.set_xlim(-extent, extent)
        ax.set_ylim(-extent, extent)

        # These are the component centroid positions used in the mass model.
        rows = []
        for component, label, status in [
            (frame, "Frame", "Variable"),
            *[
                (motor, f"Motor {i + 1}", "Variable")
                for i, motor in enumerate(motors)
            ],
            (battery, "Battery", "Variable"),
            (flight_controller, "Flight controller", "Variable"),
            *[
                (propeller, f"Propeller {i + 1}", "Variable")
                for i, propeller in enumerate(propellers)
            ],

            (electronics, "Other electronics", "Variable"),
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

        # Update the markers for the center of gravity and electronics positions.
        cg_marker.set_offsets([[cg[0], cg[1]]])
        electronics_marker.set_offsets([[
            values["electronics_x"],
            values["electronics_y"]
        ]])
        electronics_marker.set_visible(values["electronics_mass"] > 0)

        # Update the live mass properties text box with the current mass, center of gravity, and inertia tensor.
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

    def submit_entry(key, text):
        previous_value = values[key]

        try:
            value = float(text)
            if not np.isfinite(value):
                raise ValueError("Value must be finite.")

            minimum, maximum = field_limits[key]
            if not minimum <= value <= maximum:
                raise ValueError(f"Value must be between {minimum} and {maximum}.")
            if key.endswith("_spin") and value not in (-1, 1):
                raise ValueError("Spin direction must be +1 or -1.")

            values[key] = value

        except ValueError as error:
            print(f"Invalid input for {key}: {error}")
            values[key] = previous_value

        # Update text without triggering another callback
        entry = entries[key]
        previous_event_state = entry.eventson
        try:
            entry.eventson = False
            entry.set_val(f"{values[key]:g}")
        finally:
            entry.eventson = previous_event_state

        update(None)


    # Connect each text box to its dictionary key
    for key, entry in entries.items():
        entry.on_submit(lambda text, k=key: submit_entry(k, text))
    update(None)
    return fig, drone, frame, motors, battery

if __name__ == "__main__":
    editor = create_editor()
    plt.show()
    
