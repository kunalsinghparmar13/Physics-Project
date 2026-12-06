# config.py -- shared constants (owner: Member 4). Units: metres and radians.
# Copied verbatim from the team work plan (section A5) so vision.py can run and be
# tested. Member 4 owns this file: change values only after telling everyone.
import math

# Arm geometry (the CAD model must use the same lengths)
L1 = 0.30                       # link 1 length
L2 = 0.20                       # link 2 length

# Joint limits (radians)
T1_MIN, T1_MAX = math.radians(-90), math.radians(180)
T2_MIN, T2_MAX = math.radians(-150), math.radians(150)

# Arm workspace rectangle that the camera view is mapped onto
X_MIN, X_MAX = -0.45, 0.45
Y_MIN, Y_MAX = 0.05, 0.48

# Part of the camera image used for tracking (0..1 of width/height)
CAM_X_MIN, CAM_X_MAX = 0.10, 0.90
CAM_Y_MIN, CAM_Y_MAX = 0.10, 0.90

# Simulation
FPS = 30
MAX_OMEGA = 3.0                 # max joint speed in rad/s
PINCH_THRESHOLD = 0.05          # thumb-index distance (image units) = "closed"
