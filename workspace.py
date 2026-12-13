import math

from robot_config import (
    L1, L2,
    X_BASE, Y_BASE,
    R_MAX, R_MIN
)


# --------------------------------------------------
# Step 3: Check Robot Workspace Boundaries
# --------------------------------------------------

def check_workspace(x_target, y_target):
    """
    Check whether a target coordinate is inside
    the reachable workspace of the SCARA robot.

    x_target : Target X coordinate in mm
    y_target : Target Y coordinate in mm

    Returns:
        True and a success message if the target
        is reachable.

        False and an error message if the target
        is outside the workspace.
    """

    # Calculate the radial distance from the robot base
    dx = x_target - X_BASE
    dy = y_target - Y_BASE

    radial_distance = math.sqrt(dx**2 + dy**2)

    # Check whether the target is beyond the outer boundary
    if radial_distance > R_MAX:
        return False, "Error: Target Too Far (Out of Reach)"

    # Check whether the target is inside the inner dead-zone
    if radial_distance < R_MIN:
        return False, "Error: Target Too Close (Inner Dead-Zone)"

    # The target is inside the reachable workspace
    return True, "Target is inside the reachable workspace."
