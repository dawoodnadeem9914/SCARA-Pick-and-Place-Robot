import numpy as np
import math

from robot_config import (
    L1, L2,
    X_BASE, Y_BASE,
    THETA_BASE
)


# --------------------------------------------------
# Step 1: Create a 2D Homogeneous Transformation
# --------------------------------------------------

def transform_2d(theta, dx, dy):
    """
    Create a 3x3 homogeneous transformation matrix.

    theta : Rotation angle in degrees
    dx    : Translation along the X-axis
    dy    : Translation along the Y-axis

    Returns:
        A 3x3 transformation matrix.
    """

    # Convert the angle from degrees to radians
    theta = math.radians(theta)

    # Create the transformation matrix
    T = np.array([
        [math.cos(theta), -math.sin(theta), dx],
        [math.sin(theta),  math.cos(theta), dy],
        [0,                0,               1]
    ])

    return T


# --------------------------------------------------
# Step 2: Calculate Forward Kinematics
# --------------------------------------------------

def forward_kinematics(theta1, theta2):
    """
    Calculate the elbow and wrist positions
    using 3x3 homogeneous transformation matrices.

    theta1 : First joint angle in degrees
    theta2 : Second joint angle in degrees

    Returns:
        Elbow position (x, y)
        Wrist position (x, y)
    """

    # Transformation from the world frame to the robot base
    T_base = transform_2d(
        THETA_BASE,
        X_BASE,
        Y_BASE
    )

    # Calculate the elbow transformation matrix
    T_elbow = (
        T_base
        @ transform_2d(theta1, 0, 0)
        @ transform_2d(0, L1, 0)
    )

    # Calculate the wrist transformation matrix
    T_wrist = (
        T_base
        @ transform_2d(theta1, 0, 0)
        @ transform_2d(theta2, L1, 0)
        @ transform_2d(0, L2, 0)
    )

    # Extract elbow coordinates from the matrix
    elbow_x = T_elbow[0, 2]
    elbow_y = T_elbow[1, 2]

    # Extract wrist coordinates from the matrix
    wrist_x = T_wrist[0, 2]
    wrist_y = T_wrist[1, 2]

    # Store the coordinates as tuples
    elbow_position = (elbow_x, elbow_y)
    wrist_position = (wrist_x, wrist_y)

    return elbow_position, wrist_position
