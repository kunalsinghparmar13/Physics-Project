# 3. Mechanical design (CAD) (Member 4, CAD and Integration Lead "Glue")

Files: `cad/` · Scripts: `build_blender.py`, `build_step.py`, `drawing.py` · Dimensions: `cad/dimensions.py`

## 3.1 Approach

The arm is modelled at **full scale in millimetres**. Every dimension is in
`cad/dimensions.py`, and the two link lengths are read from `config.py`
(`L1 = 0.30 m → 300 mm`, `L2 = 0.20 m → 200 mm`). Three scripts build from that
one file:

| Tool | Script | Output | Why this tool |
|---|---|---|---|
| Blender 5.3 | `build_blender.py` | `scara_arm.blend`, `.stl`, renders, reach check | Rigged model with revolute joints, good renders |
| cadquery (OpenCascade) | `build_step.py` | `scara_arm.step` | Blender is a mesh tool and cannot write STEP. STEP needs exact solids. |
| matplotlib | `drawing.py` | `scara_drawing.pdf/.png` | Dimensioned 2-D drawing, generated from the same numbers |

Because the CAD is generated from the code's own constants, a mismatch between
the model and the simulation (a "marked-down mismatch" in the plan) cannot
happen silently. If someone changes `config.py`, rerunning the scripts updates
the model, and `tests/test_cad.py` fails if the stored reach check no longer
agrees.

## 3.2 Parts

| Part | Size (mm) | Notes |
|---|---|---|
| Base plate | 220 × 220 × 15 | 4 × Ø9 holes (M8) on a 170 mm square, to bolt to a bench |
| Column | Ø90, top at z = 255 | The SCARA's vertical Z column. Planar in the sim, included here as the plan asks |
| Bearing hub | Ø70 × 10 | Joint 1 sits at z = 265 |
| Link 1 | 300 c-c, 60 wide, 20 thick | Stadium shape, Ø16 pin hole at each end |
| Link 2 | 200 c-c, 44 wide, 16 thick | Sits **on top** of link 1 at the elbow (z = 285), so the links can pass over each other |
| Joint pins | Ø16 | J1 pin through hub and link 1, J2 pin through both links, Ø26 heads |
| Tool quill | Ø16, 108 long | Vertical tool axis at the end of link 2 (where a real SCARA's Z / screw axis is) |
| Gripper | body 24 × 56 × 20, 2 jaws 18 × 8 × 40 | Jaw gap 30 mm open, 4 mm closed |

## 3.3 Assembly and joints

In Blender the parts hang off a chain of empties: `J1` (on the column) → `J2`
(at 300 mm on link 1) → `Tip` (at 200 mm on link 2). Each empty may rotate only
about Z (revolute joint: X/Y rotation and all location channels are locked). Each
has a *Limit Rotation* constraint set from `config.py`:

* θ1: −90° … +180°
* θ2: −150° … +150°

`Tip` has a custom property `grip` (0 = open, 1 = closed). Drivers slide the two
jaws, so the CAD can show the pinch gesture too (`renders/isometric_gripper_closed.png`).
The STEP file has the same structure: nested assemblies `J1 → J2 → Tool`.

Angle convention: the same as `kinematics.fk`. θ is measured from +X,
counter-clockwise seen from above, and θ2 is relative to link 1.

## 3.4 Reach check: CAD vs simulation

The script moves the joints in Blender and measures where the tool axis ends up
(`cad/reach_check.json`):

| Pose | Measured in Blender | Expected (config) | Simulation circle |
|---|---|---|---|
| Full stretch (θ2 = 0) | **500.0 mm** | L1 + L2 = 500 mm | outer circle 0.50 m |
| Fully folded (θ2 = 180°) | **100.0 mm** | \|L1 − L2\| = 100 mm | inner circle 0.10 m |
| Folded to the joint limit (θ2 = 150°) | **161.5 mm** | √(L1² + L2² + 2·L1·L2·cos150°) = 161.5 mm | n/a |

It also compares the rig with the forward-kinematics formula at **399 poses**
(θ1 every 15° from −90° to 180°, θ2 every 15° from −150° to 150°). The largest
difference is **0.00007 mm**, so the CAD and the maths agree.

**Finding for the report:** the simulation draws its inner workspace circle at
100 mm, but with the ±150° elbow limit the arm can only fold to **161.5 mm**.
Targets between 100 and 161.5 mm get clamped by the joint limit, not by the
reach. This is worth showing in the demo and mentioning in the limitations.

**Clearance:** at the θ2 limit, the tool quill is 62 mm clear of link 1 (perpendicular
distance L2·sin30° = 100 mm, minus half the link width and half the quill). So the
tool can never hit link 1 inside the joint limits. The links themselves are
stacked (link 2 above link 1), so they never collide either.

## 3.5 Renders and drawing

| File | View |
|---|---|
| `cad/renders/isometric.png` | Isometric, θ1 = 35°, θ2 = −70°, gripper open |
| `cad/renders/isometric_gripper_closed.png` | Same pose, gripper closed (pinch) |
| `cad/renders/front_full_stretch.png` | Front, orthographic, full stretch |
| `cad/renders/top_full_stretch.png` | Top, orthographic, full stretch |
| `cad/renders/workspace_top.png` | Top view with reach rings: red 500, yellow 161.5 (θ2 limit), dark 100 (folded). Arm at the θ2 limit, tool exactly on the yellow ring |
| `cad/scara_drawing.pdf` | A3 drawing: plan + front view, all main dimensions, bill of materials |

![isometric](../cad/renders/isometric.png)
![workspace](../cad/renders/workspace_top.png)

## 3.6 What a physical build would need

* **Actuators:** a motor with a gearbox at J1 and J2 (stepper or servo).
  Torque at J1 has to hold link 1 + link 2 + gripper at 0.5 m reach.
* **Encoders** on both joints, plus a homing switch, so that the measured angles
  match the simulated ones.
* **Bearings:** the Ø16 pins stand in for proper deep-groove or crossed-roller
  bearings at J1 and J2.
* **Z axis:** a ball screw or spline on the tool quill. That is the "vertical"
  motion of a real SCARA, which the planar simulation leaves out.
* **Safety:** speed limiting (already in the sim through `MAX_OMEGA`), soft
  joint limits (already in `config.py`), an emergency stop, and a guard around
  the 500 mm reach circle.
