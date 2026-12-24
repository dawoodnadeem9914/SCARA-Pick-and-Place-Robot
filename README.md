# SCARA-Pick-and-Place-Robot
2D SCARA robot pick-and-place project using Python

The program moves a two-link arm from a pick point to a place point. It finds the joint angles by testing them with forward kinematics (3x3 homogeneous matrices), checks the workspace limits and chooses the elbow posture with the smaller joint travel. All the code and test results are in `SCARA_Robot_Project.ipynb`.

**Demonstration video:** https://www.youtube.com/watch?v=ujXH6nTF12w

## Workspace
The arm can reach targets between 80 mm and 520 mm from the base.

![Workspace](Evidence/Figure1_Workspace.png)

## Test results

| Case | Pick (mm) | Place (mm) | Result |
|---|---|---|---|
| 1 Nominal | (350, -150) | (-200, 300) | Reached, errors 0.2296 mm and 0.1782 mm |
| 2 Too far | (450, 400) | (200, 200) | Rejected, 602.1 mm is more than 520 mm |
| 3 Dead-zone | (30, 40) | (250, 100) | Rejected, 50.0 mm is less than 80 mm |
| 4 Elbow continuity | (250, 100) | (220, 140) | Reached, errors 0.2132 mm and 0.2309 mm |

### Case 1: Nominal
![Case 1](Evidence/Case1_Positions.png)

![Case 1 joint angles](Evidence/Chart_Case1_JointAngles.png)

### Case 2: Too far
![Case 2](Evidence/Case2_TooFar.png)

### Case 3: Dead-zone
![Case 3](Evidence/Case3_DeadZone.png)

### Case 4: Elbow continuity
![Case 4](Evidence/Case4_Positions.png)

![Case 4 joint angles](Evidence/Chart_Case4_JointAngles.png)

## Result charts

### Angle search
The coarse search uses 2 degree steps and the fine search uses 0.1 degree steps. Lighter areas have a smaller wrist error.

![Angle search](Evidence/Chart_AngleSearch.png)

### Elbow choice
At the Case 4 place target, Elbow-Right needs 12.4 degrees of joint travel and Elbow-Left needs 343.5 degrees, so the program selects Elbow-Right.

![Elbow choice](Evidence/Chart_ElbowChoice.png)

### Target distances
Cases 2 and 3 are rejected because their pick targets are outside the reachable range.

![Target distances](Evidence/Chart_TargetDistances.png)

### Wrist errors
All reached targets have an error below the 1.0 mm limit.

![Wrist errors](Evidence/Chart_WristErrors.png)
