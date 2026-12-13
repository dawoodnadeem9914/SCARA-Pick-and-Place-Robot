
# --------------------------------------------------
# SCARA PICK AND PLACE ROBOT
# Main Program
# --------------------------------------------------

from robot_config import THETA1_START, THETA2_START

from workspace import check_workspace
from kinematics import forward_kinematics
from solver import solve_fk_sweep
from animation import animate_transfer


# --------------------------------------------------
# Pick and Place Coordinates
# Change these values easily for testing
# --------------------------------------------------

pick_xy = (350, -150)
place_xy = (-200, 300)


# --------------------------------------------------
# Function: Run One Pick and Place Test Case
# --------------------------------------------------

def run_test_case(case_name, pick, place, show_animation=True):

    print("\n" + "=" * 55)
    print("TEST CASE:", case_name)
    print("=" * 55)

    # Start the robot from its home position
    theta1_current = THETA1_START
    theta2_current = THETA2_START

    # ----------------------------------------------
    # Check Pick Target Workspace
    # ----------------------------------------------

    print("\nChecking Pick Target:", pick)

    valid, message = check_workspace(pick[0], pick[1])

    print(message)

    # Stop if the Pick target is outside the workspace
    if not valid:
        print("Pick operation rejected.")
        return

    # ----------------------------------------------
    # Solve Joint Angles for Pick Target
    # ----------------------------------------------

    try:
        pick_solution = solve_fk_sweep(
            pick[0],
            pick[1],
            theta1_current,
            theta2_current
        )

    except ValueError as error:
        print(error)
        return

    # Store the selected Pick joint angles
    theta1_pick = pick_solution["theta1"]
    theta2_pick = pick_solution["theta2"]

    # Calculate the actual Pick wrist position
    elbow, wrist = forward_kinematics(
        theta1_pick,
        theta2_pick
    )

    print("\nPick Solution:")
    print("Theta 1:", round(theta1_pick, 2), "degrees")
    print("Theta 2:", round(theta2_pick, 2), "degrees")
    print("Elbow Posture:", pick_solution["posture"])
    print("Wrist Position:", wrist)

    # Calculate the Pick position error
    pick_error = (
        (wrist[0] - pick[0]) ** 2 +
        (wrist[1] - pick[1]) ** 2
    ) ** 0.5

    print("Pick Error:", round(pick_error, 4), "mm")

    # ----------------------------------------------
    # Check Place Target Workspace
    # ----------------------------------------------

    print("\nChecking Place Target:", place)

    valid, message = check_workspace(place[0], place[1])

    print(message)

    # Stop if the Place target is outside the workspace
    if not valid:
        print("Place operation rejected.")
        return

    # ----------------------------------------------
    # Solve Joint Angles for Place Target
    # Start from the Pick joint angles
    # ----------------------------------------------

    try:
        place_solution = solve_fk_sweep(
            place[0],
            place[1],
            theta1_pick,
            theta2_pick
        )

    except ValueError as error:
        print(error)
        return

    # Store the selected Place joint angles
    theta1_place = place_solution["theta1"]
    theta2_place = place_solution["theta2"]

    # Calculate the actual Place wrist position
    elbow, wrist = forward_kinematics(
        theta1_place,
        theta2_place
    )

    print("\nPlace Solution:")
    print("Theta 1:", round(theta1_place, 2), "degrees")
    print("Theta 2:", round(theta2_place, 2), "degrees")
    print("Elbow Posture:", place_solution["posture"])
    print("Wrist Position:", wrist)

    # Calculate the Place position error
    place_error = (
        (wrist[0] - place[0]) ** 2 +
        (wrist[1] - place[1]) ** 2
    ) ** 0.5

    print("Place Error:", round(place_error, 4), "mm")

    # ----------------------------------------------
    # Display Final Test Results
    # ----------------------------------------------

    print("\nFinal Result:")

    if pick_error < 1.0 and place_error < 1.0:
        print("SUCCESS: Both targets reached within 1.0 mm.")
    else:
        print("FAILED: Target accuracy requirement not met.")
        return

    # ----------------------------------------------
    # Animate Home -> Pick -> Place
    # ----------------------------------------------

    if show_animation:

        print("\nStarting Robot Animation...")

        animate_transfer(
            (theta1_pick, theta2_pick),
            (theta1_place, theta2_place),
            pick,
            place
        )


# --------------------------------------------------
# Run All Four Required Verification Test Cases
# --------------------------------------------------

if __name__ == "__main__":

    # Test Case 1: Nominal Transfer
    # Uses the Pick and Place coordinates defined above
    run_test_case(
        "Case 1 - Nominal",
        pick_xy,
        place_xy
    )

    # Test Case 2: Target Too Far
    run_test_case(
        "Case 2 - Too Far",
        (450, 400),
        (200, 200),
        show_animation=False
    )

    # Test Case 3: Inner Dead-Zone
    run_test_case(
        "Case 3 - Dead-Zone",
        (30, 40),
        (250, 100),
        show_animation=False
    )

    # Test Case 4: Elbow Continuity
    run_test_case(
        "Case 4 - Elbow Continuity",
        (250, 100),
        (220, 140)
    )
