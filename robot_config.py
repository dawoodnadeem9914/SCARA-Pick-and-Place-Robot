# Robot dimensions
L1 = 300  # Upper arm length (mm)
L2 = 220  # Forearm length (mm)

# Robot base position
X_BASE = 0
Y_BASE = 0
THETA_BASE = 0

# Starting joint angles
THETA1_START = 0
THETA2_START = 0

# Workspace boundaries
R_MAX = L1 + L2
R_MIN = abs(L1 - L2)

# Animation settings
ANIMATION_STEPS = 100
