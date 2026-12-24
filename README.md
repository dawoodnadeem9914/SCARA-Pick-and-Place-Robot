# SCARA-Pick-and-Place-Robot
2D SCARA robot pick-and-place project using Python

The program moves a two-link arm from a pick point to a place point. It finds the joint angles by testing them with forward kinematics (3x3 homogeneous matrices), checks the workspace limits and chooses the elbow posture with the smaller joint travel. All the code and test results are in `SCARA_Robot_Project.ipynb`.

**Demonstration video:** https://www.youtube.com/watch?v=ujXH6nTF12w

## Test results

| Case | Pick (mm) | Place (mm) | Result |
|---|---|---|---|
| 1 Nominal | (350, -150) | (-200, 300) | Reached, errors 0.2296 mm and 0.1782 mm |
| 2 Too far | (450, 400) | (200, 200) | Rejected, 602.1 mm is more than 520 mm |
| 3 Dead-zone | (30, 40) | (250, 100) | Rejected, 50.0 mm is less than 80 mm |
| 4 Elbow continuity | (250, 100) | (220, 140) | Reached, errors 0.2132 mm and 0.2309 mm |

### Case 1: Nominal
![Case 1](Evidence/Case1_Positions.png)

### Case 2: Too far
![Case 2](Evidence/Case2_TooFar.png)

### Case 3: Dead-zone
![Case 3](Evidence/Case3_DeadZone.png)

### Case 4: Elbow continuity
![Case 4](Evidence/Case4_Positions.png)
