import numpy as np
import matplotlib.pyplot as plt

from matplotlib.animation import FuncAnimation

from robot_config import L1, L2, R_MIN, R_MAX, ANIMATION_STEPS
from kinematics import forward_kinematics


# --------------------------------------------------
# Step 6: Animate the Pick and Place Sequence
# --------------------------------------------------

def animate_transfer(pick_angles, place_angles, pick_xy, place_xy):
    """
    Animate the SCARA robot through three positions:

    1. Home position
    2. Pick position
    3. Place position

    The complete transfer sequence uses
    ANIMATION_STEPS interpolation frames.
    """

    # Define the robot's starting joint angles
    home_angles = (0, 0)

    # Store all interpolated joint angles
    trajectory = []

    # Divide the animation into two movements
    # The Pick position is included only once
    first_leg_steps = ANIMATION_STEPS // 2
    second_leg_steps = ANIMATION_STEPS - first_leg_steps

    # ----------------------------------------------
    # Movement 1: Home to Pick
    # ----------------------------------------------

    for step in range(first_leg_steps + 1):

        # Calculate interpolation percentage
        t = step / first_leg_steps

        # Interpolate the first joint angle
        theta1 = (
            home_angles[0] +
            t * (pick_angles[0] - home_angles[0])
        )

        # Interpolate the second joint angle
        theta2 = (
            home_angles[1] +
            t * (pick_angles[1] - home_angles[1])
        )

        # Store the interpolated joint angles
        trajectory.append((theta1, theta2))

    # ----------------------------------------------
    # Movement 2: Pick to Place
    # ----------------------------------------------

    for step in range(1, second_leg_steps):

        # Calculate interpolation percentage
        t = step / (second_leg_steps - 1)

        # Interpolate the first joint angle
        theta1 = (
            pick_angles[0] +
            t * (place_angles[0] - pick_angles[0])
        )

        # Interpolate the second joint angle
        theta2 = (
            pick_angles[1] +
            t * (place_angles[1] - pick_angles[1])
        )

        # Store the interpolated joint angles
        trajectory.append((theta1, theta2))

    # ----------------------------------------------
    # Create the Robot Visualization
    # ----------------------------------------------

    fig, ax = plt.subplots(figsize=(9, 9))

    # Set the graph boundaries
    ax.set_xlim(-550, 550)
    ax.set_ylim(-550, 550)

    # Keep the same scale on both axes
    ax.set_aspect('equal')

    # Add graph labels and title
    ax.set_xlabel("X Position (mm)")
    ax.set_ylabel("Y Position (mm)")
    ax.set_title("SCARA Pick and Place Robot")

    # Display grid lines
    ax.grid(True)

    # ----------------------------------------------
    # Draw Workspace Boundary Circles
    # ----------------------------------------------

    # Create angles for drawing complete circles
    circle_angles = np.linspace(0, 2 * np.pi, 300)

    # Calculate outer workspace boundary coordinates
    outer_x = R_MAX * np.cos(circle_angles)
    outer_y = R_MAX * np.sin(circle_angles)

    # Draw the outer workspace boundary
    ax.plot(
        outer_x, outer_y,
        'k--',
        label="Outer Boundary (520 mm)"
    )

    # Calculate inner workspace boundary coordinates
    inner_x = R_MIN * np.cos(circle_angles)
    inner_y = R_MIN * np.sin(circle_angles)

    # Draw the inner workspace boundary
    ax.plot(
        inner_x, inner_y,
        'k--',
        label="Inner Boundary (80 mm)"
    )

    # ----------------------------------------------
    # Display Pick and Place Targets
    # ----------------------------------------------

    # Display the Pick target using a green marker
    ax.plot(
        pick_xy[0], pick_xy[1],
        'go',
        markersize=10,
        label="Pick Target"
    )

    # Display the Place target using a red marker
    ax.plot(
        place_xy[0], place_xy[1],
        'ro',
        markersize=10,
        label="Place Target"
    )

    # Display the robot base
    ax.plot(
        0, 0,
        'ks',
        markersize=10,
        label="Robot Base"
    )

    # ----------------------------------------------
    # Create Robot Links and Joints
    # ----------------------------------------------

    # Create a line representing both robot links
    robot_links, = ax.plot(
        [], [],
        'b-o',
        linewidth=5,
        markersize=9,
        label="Robot Arm"
    )

    # Create text to display the current joint angles
    angle_text = ax.text(
        0.02, 0.95,
        "",
        transform=ax.transAxes
    )

    # Display the graph legend
    ax.legend(loc="upper right")

    # ----------------------------------------------
    # Update Robot Position During Animation
    # ----------------------------------------------

    def update(frame):
        """
        Update the robot's position for each
        animation frame.
        """

        # Get the current interpolated joint angles
        theta1, theta2 = trajectory[frame]

        # Calculate elbow and wrist positions
        elbow, wrist = forward_kinematics(
            theta1, theta2
        )

        # Extract X coordinates of base, elbow and wrist
        x_values = [
            0,
            elbow[0],
            wrist[0]
        ]

        # Extract Y coordinates of base, elbow and wrist
        y_values = [
            0,
            elbow[1],
            wrist[1]
        ]

        # Update the robot arm drawing
        robot_links.set_data(x_values, y_values)

        # Update the displayed joint angles and frame number
        angle_text.set_text(
            f"Step: {frame + 1}/{ANIMATION_STEPS}\n"
            f"Theta 1: {theta1:.1f} degrees\n"
            f"Theta 2: {theta2:.1f} degrees"
        )

        return robot_links, angle_text

    # ----------------------------------------------
    # Start the Animation
    # ----------------------------------------------

    animation = FuncAnimation(
        fig,
        update,
        frames=len(trajectory),
        interval=30,
        blit=True,
        repeat=False
    )

    # Display the animation window
    plt.show()

    return animation
