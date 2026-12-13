import math
import numpy as np

from kinematics import forward_kinematics


# --------------------------------------------------
# Helper Function: Calculate Wrist Position Error
# --------------------------------------------------

def calculate_error(x_wrist, y_wrist, x_target, y_target):
    """
    Calculate the Euclidean distance between the
    calculated wrist position and the target position.
    """

    error = math.sqrt(
        (x_wrist - x_target) ** 2 +
        (y_wrist - y_target) ** 2
    )

    return error


# --------------------------------------------------
# Helper Function: Find Best Candidate
# --------------------------------------------------

def find_best_candidate(x_target, y_target, theta1_values,
                        theta2_values, elbow_right):
    """
    Search joint angles and find the candidate with
    the lowest wrist position error for one posture.

    elbow_right:
        True  = Elbow-Right (theta2 >= 0)
        False = Elbow-Left (theta2 < 0)
    """

    best_candidate = None
    lowest_error = float('inf')

    # Check every combination of joint angles
    for theta1 in theta1_values:
        for theta2 in theta2_values:

            # Check the required elbow posture
            if elbow_right and theta2 < 0:
                continue

            if not elbow_right and theta2 >= 0:
                continue

            # Calculate elbow and wrist positions
            elbow, wrist = forward_kinematics(theta1, theta2)

            # Calculate distance error
            error = calculate_error(
                wrist[0], wrist[1],
                x_target, y_target
            )

            # Keep the candidate with the lowest error
            if error < lowest_error:
                lowest_error = error
                best_candidate = (theta1, theta2)

    return best_candidate, lowest_error


# --------------------------------------------------
# Helper Function: Fine Sweep
# --------------------------------------------------

def fine_sweep(x_target, y_target, candidate, elbow_right):
    """
    Refine a coarse candidate using 0.1 degree steps.

    Search within +/- 2 degrees of the candidate.
    """

    if candidate is None:
        return None, float('inf')

    theta1_center, theta2_center = candidate

    # Create fine search ranges around the candidate
    theta1_values = np.arange(
        max(-180, theta1_center - 2),
        min(180, theta1_center + 2) + 0.0001,
        0.1
    )

    theta2_values = np.arange(
        max(-180, theta2_center - 2),
        min(180, theta2_center + 2) + 0.0001,
        0.1
    )

    # Search for the most accurate refined solution
    return find_best_candidate(
        x_target,
        y_target,
        theta1_values,
        theta2_values,
        elbow_right
    )


# --------------------------------------------------
# Step 4: Two-Stage Forward Kinematics Sweep
# --------------------------------------------------

def solve_fk_sweep(x_target, y_target,
                   theta1_current, theta2_current):
    """
    Find joint angles that position the wrist within
    1.0 mm of the target.

    Stage 1: Coarse sweep using 2 degree steps.
    Stage 2: Fine sweep using 0.1 degree steps.

    Both elbow postures are checked separately.
    """

    # ----------------------------------------------
    # Stage 1: Coarse Sweep
    # ----------------------------------------------

    # Generate joint angles from -180 to +180 degrees
    coarse_angles = np.arange(-180, 180.1, 2)

    # Find the best Elbow-Right candidate
    right_candidate, right_coarse_error = find_best_candidate(
        x_target,
        y_target,
        coarse_angles,
        coarse_angles,
        True
    )

    # Find the best Elbow-Left candidate
    left_candidate, left_coarse_error = find_best_candidate(
        x_target,
        y_target,
        coarse_angles,
        coarse_angles,
        False
    )

    # ----------------------------------------------
    # Stage 2: Fine Sweep
    # ----------------------------------------------

    # Refine the Elbow-Right solution
    right_solution, right_error = fine_sweep(
        x_target,
        y_target,
        right_candidate,
        True
    )

    # Refine the Elbow-Left solution
    left_solution, left_error = fine_sweep(
        x_target,
        y_target,
        left_candidate,
        False
    )

    # ----------------------------------------------
    # Verify the Refined Solutions
    # ----------------------------------------------

    # Keep only solutions with error below 1.0 mm
    if right_error >= 1.0:
        right_solution = None

    if left_error >= 1.0:
        left_solution = None

    # Stop if neither posture reaches the target
    if right_solution is None and left_solution is None:
        raise ValueError(
            "Error: No solution found within 1.0 mm."
        )

    # ----------------------------------------------
    # Step 5: Select Smooth Elbow Posture
    # ----------------------------------------------

    # Calculate joint travel for Elbow-Right
    if right_solution is not None:
        right_travel = (
            abs(right_solution[0] - theta1_current) +
            abs(right_solution[1] - theta2_current)
        )
    else:
        right_travel = float('inf')

    # Calculate joint travel for Elbow-Left
    if left_solution is not None:
        left_travel = (
            abs(left_solution[0] - theta1_current) +
            abs(left_solution[1] - theta2_current)
        )
    else:
        left_travel = float('inf')

    # Select the posture with the smaller joint travel
    if right_travel <= left_travel:
        selected_solution = right_solution
        selected_posture = "Elbow-Right"
    else:
        selected_solution = left_solution
        selected_posture = "Elbow-Left"

    # Return selected and refined solutions
    return {
        "theta1": selected_solution[0],
        "theta2": selected_solution[1],
        "posture": selected_posture,
        "right_solution": right_solution,
        "right_error": right_error,
        "left_solution": left_solution,
        "left_error": left_error,
        "right_travel": right_travel,
        "left_travel": left_travel
    }
