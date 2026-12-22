"""Shared configuration constants for the SCARA Robotic Arm Simulation.

Units:
- Distances are in metres (m).
- Angles are in radians (rad).
"""

from math import radians

# Link lengths (metres)
L1: float = 0.30
L2: float = 0.20

# Joint angle limits (radians)
T1_MIN: float = radians(-90)
T1_MAX: float = radians(180)
T2_MIN: float = radians(-150)
T2_MAX: float = radians(150)
