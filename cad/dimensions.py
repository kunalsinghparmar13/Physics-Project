# cad/dimensions.py -- owner: Member 4 (CAD and Integration Lead, "Glue")
"""Single source of truth for every CAD dimension, in millimetres.

The link lengths come straight from config.py (metres -> mm), so the Blender
model, the STEP file and the drawing always match the simulation. Everything
else here is part geometry that the code does not care about.

Frame: X along link 1 at theta1 = 0, Y to the left, Z up (vertical SCARA column).
Joint angles use the same convention as kinematics.fk: theta measured from +X,
counter-clockwise seen from above.
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import config  # noqa: E402

MM = 1000.0

# --- from config (do not hard-code these anywhere else) -----------------------
L1 = config.L1 * MM                 # 300 mm, joint 1 -> joint 2 centre to centre
L2 = config.L2 * MM                 # 200 mm, joint 2 -> tool axis centre to centre
T1_MIN, T1_MAX = config.T1_MIN, config.T1_MAX     # radians
T2_MIN, T2_MAX = config.T2_MIN, config.T2_MAX

# --- base and vertical column -------------------------------------------------
BASE_W = 220.0                      # square base plate
BASE_T = 15.0
BASE_BOLT_OFFSET = 85.0             # 4 x M8 bolt holes at (+-85, +-85)
BASE_BOLT_D = 9.0
COLUMN_D = 90.0
COLUMN_TOP = 255.0                  # top of column (z)
HUB_D = 70.0                        # bearing cap on top of the column
HUB_T = 10.0
J1_Z = COLUMN_TOP + HUB_T           # 265: underside of link 1 = joint 1 plane

# --- links (stadium shape: rectangle with round ends) -------------------------
PIN_D = 16.0                        # joint pins
LINK1_W, LINK1_T = 60.0, 20.0
LINK2_W, LINK2_T = 44.0, 16.0
LINK2_Z = J1_Z + LINK1_T            # 285: link 2 sits on top of link 1 at the elbow

PIN1_LEN = 60.0                     # through hub + link 1, head on top
PIN2_LEN = LINK1_T + LINK2_T + 16.0 # through link 1 and link 2, 8 mm proud each side
PIN_HEAD_D, PIN_HEAD_T = 26.0, 4.0

# --- end effector: vertical quill + two-jaw gripper ---------------------------
QUILL_D = 16.0
QUILL_ABOVE = 12.0                  # quill sticks out above link 2
QUILL_BELOW = 80.0                  # and hangs below it
GRIP_BODY = (24.0, 56.0, 20.0)      # x, y, z
JAW = (18.0, 8.0, 40.0)             # x, y, z of each jaw
JAW_GAP_OPEN = 30.0                 # inner gap between jaws
JAW_GAP_CLOSED = 4.0


def reach_at(t2):
    """Distance from joint 1 axis to the tool axis for elbow angle t2 (rad)."""
    return math.sqrt(L1 ** 2 + L2 ** 2 + 2 * L1 * L2 * math.cos(t2))


REACH_MAX = L1 + L2                                   # 500 mm, fully stretched
REACH_FOLDED = abs(L1 - L2)                           # 100 mm, fully folded (t2 = 180 deg)
REACH_MIN_LIMITED = reach_at(max(abs(T2_MIN), abs(T2_MAX)))  # inner reach at the t2 joint limit
