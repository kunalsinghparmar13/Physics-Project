# Member 2 --- Kinematics Engineering

This guide documents the Member 2 contribution to the team's 2D two-link
SCARA-style robotic arm simulation. The current model is planar; it does
not implement the Z-axis motion of a full industrial SCARA robot.

## 1. What this module does

`kinematics.py` converts between joint angles and end-effector
(tool-tip) position.

  ---------------------------------------------------------------------------------------------------------------
  Function                                          Input             Output                    Purpose
  ------------------------------------------------- ----------------- ------------------------- -----------------
  `fk(t1, t2)`                                      Two joint angles  `(x, y)`                  Forward
                                                                                                kinematics:
                                                                                                angles to
                                                                                                position

  `ik(x, y)`                                        Target position   `(t1, t2, was_clamped)`   Inverse
                                                                                                kinematics:
                                                                                                position to
                                                                                                angles

  `clamp_to_reach(x, y)`                            Target position   `(x, y, was_clamped)`     Projects a target
                                                                                                into the radial
                                                                                                reach annulus

  `ik_continuous(x, y, previous_t1, previous_t2)`   Target and        `(t1, t2, was_clamped)`   Prefers a
                                                    previous angles                             feasible solution
                                                                                                requiring less
                                                                                                physical joint
                                                                                                movement
  ---------------------------------------------------------------------------------------------------------------

The module imports link lengths and joint limits from the shared
`config.py`; it does not duplicate those values.

## 2. Shared configuration and conventions

Current values confirmed by the Member 2 handoff audit:

  Setting              Value
  ---------- ---------------
  `L1`         `0.30` metres
  `L2`         `0.20` metres
  `T1_MIN`            `-90°`
  `T1_MAX`            `180°`
  `T2_MIN`           `-150°`
  `T2_MAX`            `150°`

**Units and coordinate frame**

-   Positions and link lengths are in metres.
-   Joint angles are in radians. Do not pass degrees directly.
-   The shoulder is the world origin `(0.0, 0.0)`.
-   Positive X points right; positive Y points up.
-   Positive rotation is counter-clockwise.
-   `t2` is measured relative to Link 1.
-   Radial reach from link lengths is `0.10 m` to `0.50 m`.

Convert degrees with `math.radians()` if required.

## 3. Download or clone the GitHub repository

Use the repository URL supplied by the team.

### Recommended: clone with Git

``` bash
git clone <REPOSITORY_URL>
cd <REPOSITORY_FOLDER>
```

Replace the placeholders with the actual repository URL and folder name.
To get later changes:

``` bash
git pull
```

### Alternative: download ZIP

1.  Open the GitHub repository page.
2.  Select **Code → Download ZIP**.
3.  Extract the ZIP.
4.  Open the extracted folder in your editor.

With the ZIP method, download a fresh ZIP to get later updates;
`git pull` is available when using a Git clone.

## 4. Files relevant to this contribution

``` text
project/
├── config.py
├── kinematics.py
├── tests/
│   └── test_kinematics.py
├── verify_kinematics.py
├── verify_advanced_kinematics.py
└── verify_continuous_kinematics.py
```

The repository may also contain teammates' files such as `vision.py`,
`sim.py`, and `main.py`. Their exact contents and interfaces depend on
the team's integration work.

-   `kinematics.py`: Member 2 implementation.
-   `config.py`: shared configuration; coordinate changes with the
    integration owner.
-   `tests/test_kinematics.py`: automated kinematics tests.
-   `verify_*.py`: additional numerical and trajectory checks.

Do not replace another member's files with an older local copy.

## 5. Python setup

Run commands from the project root. Check Python:

``` bash
python3 --version
```

The standalone kinematics module uses Python's standard `math` module
and the shared `config.py`. No third-party package is required to import
and test the kinematics module by itself.

If the complete application needs webcam or rendering packages, use the
team's current `requirements.txt`. Do not guess package versions or
independently change shared dependencies.

## 6. Run tests and verification

Run the unit tests:

``` bash
python3 -B -m unittest discover -s tests -v
```

The Member 2 handoff audit reported **24 passed, 0 failed, 0 skipped**.

Run the three additional checks:

``` bash
python3 -B verify_kinematics.py
python3 -B verify_advanced_kinematics.py
python3 -B verify_continuous_kinematics.py
```

The handoff audit reported: - Basic verification: 4 cases passed. -
Advanced verification: 16 cases completed, 0 errors. - Continuous
trajectory verification: 12 steps; no clamping and FK reconstruction
error no greater than `1.00e-16 m`.

These are results from the audited handoff version. Run the commands on
your own checkout to verify the exact version you downloaded.

## 7. API usage

Import the functions:

``` python
from kinematics import fk, ik, clamp_to_reach, ik_continuous
```

### Forward kinematics (FK)

Use FK when joint angles are known and the tool-tip position is needed:

``` python
import math
from kinematics import fk

t1 = math.radians(0)
t2 = math.radians(90)
x, y = fk(t1, t2)  # x and y are metres
```

### Inverse kinematics (IK)

Use IK for a one-shot target:

``` python
from kinematics import ik

target_x = 0.30
target_y = 0.20
t1, t2, was_clamped = ik(target_x, target_y)
```

The returned angles are radians. `was_clamped` is a Boolean.

### Continuous IK (recommended for a moving target)

For a moving hand target, keep the previous valid joint angles and pass
them into the next call:

``` python
from kinematics import ik_continuous

# Valid initial state within config.py limits
t1 = 0.0
t2 = 0.0

# Repeat for each new valid target:
target_x = 0.30
target_y = 0.20

t1, t2, was_clamped = ik_continuous(
    target_x, target_y, t1, t2
)
# Retain returned t1 and t2 for the next frame.
```

Previous angles must be finite numeric values within the configured
physical joint limits. Invalid inputs raise an exception. Validate
tracking data before calling this function.

### Radial reach clamping

``` python
from kinematics import clamp_to_reach

safe_x, safe_y, was_clamped = clamp_to_reach(target_x, target_y)
```

This function checks only the radial annulus derived from link lengths.
It does **not** guarantee that a target is feasible under both joint
limits. Use IK/continuous IK and inspect `was_clamped`.

## 8. Guide for the simulation/rendering module

Draw the arm using the returned joint angles:

``` python
import math
from config import L1
from kinematics import fk

shoulder_x, shoulder_y = 0.0, 0.0
elbow_x = L1 * math.cos(t1)
elbow_y = L1 * math.sin(t1)
end_x, end_y = fk(t1, t2)
```

### World coordinates to Pygame screen coordinates

Kinematics uses positive Y upward. Pygame screen coordinates normally
use positive Y downward. Convert in the simulation layer:

``` python
pixel_x = screen_origin_x + world_x * pixels_per_metre
pixel_y = screen_origin_y - world_y * pixels_per_metre
```

Apply the same transform to shoulder, elbow, end-effector, and target
markers.

If `was_clamped` is `True`, draw the end-effector at `fk(t1, t2)`, not
at the original requested target.

## 9. Guide for the main control loop

A typical control loop should:

1.  Receive a hand target from the vision module.
2.  Check that the target exists and both coordinates are finite
    numbers.
3.  Convert camera/vision coordinates into world coordinates in metres,
    with positive X right and positive Y up.
4.  If tracking is lost or data is invalid, skip the IK call and hold
    the last valid arm state.
5.  Call `ik_continuous(x, y, previous_t1, previous_t2)` for moving
    targets.
6.  Pass returned angles to the simulation module.
7.  Retain returned angles for the next frame.
8.  If `was_clamped` is `True`, optionally show a visual clamp/limit
    indicator.

The vision module should own camera-to-world mapping. The simulation
module should own world-to-screen conversion. Keep both conversions
outside `kinematics.py`.

## 10. Limitations and known behaviours

-   `was_clamped=True` indicates radial target clamping and/or
    joint-angle clipping. It does not identify the specific limit
    responsible.
-   Radial reach is not the same as the full joint-limit-feasible
    workspace. Some points inside the radial annulus cannot be reached
    with the configured joint limits.
-   `ik_continuous()` prefers less physical joint movement when
    possible. A branch change can still be unavoidable if only the other
    elbow branch is feasible.
-   The current joint-change metric weights both joints equally.
-   The implementation does not enforce angular velocity or acceleration
    limits.
-   Functions validate inputs and may raise `TypeError` or `ValueError`.
-   Passing standalone kinematics tests does not prove webcam tracking,
    rendering, or complete-system integration.

## 11. Troubleshooting

  -----------------------------------------------------------------------
  Symptom                             What to check
  ----------------------------------- -----------------------------------
  `ModuleNotFoundError: config`       Run from project root and confirm
                                      `config.py` exists.

  `ModuleNotFoundError: kinematics`   Confirm `kinematics.py` is in
                                      project root.

  Arm moves vertically in the wrong   Check the world-to-screen Y
  direction                           inversion in the simulation layer.

  Arm jumps between elbow             Use `ik_continuous()` and retain
  configurations                      the previous returned angles.

  `ValueError` from `ik_continuous()` Check previous angles are finite
                                      and within configured joint limits.

  End-effector misses the hand target Check `was_clamped`, joint limits,
                                      camera mapping, and target
                                      feasibility.

  Tests are not discovered            Run from repository root and
                                      confirm `tests/test_kinematics.py`
                                      exists.
  -----------------------------------------------------------------------

## 12. Safe collaboration and change policy

1.  Pull the latest shared repository before making changes.
2.  Coordinate changes to shared `config.py` with the integration owner.
3.  Do not edit another member's module without agreement.
4.  If a kinematics change is needed, reproduce the issue and add/update
    a test.
5.  Run the full kinematics test suite after a change.
6.  Commit only files relevant to your change.
7.  Never overwrite the team's latest files with an older local project
    copy.

## Member 2 handoff summary

The Member 2 contribution provides FK, IK, radial reach clamping, and
continuous IK. The final read-only audit reported **24/24 unit tests
passing** and all three verification scripts completing successfully.

**Team integration remains pending.** Vision, simulation, and
main-control modules must be connected and tested together before the
complete project can be declared working.
