# Upright five-axis robot arm with a motor-driven hand

`robot_arm.blend` is an original design for this project. A stock picture of an industrial arm with a hand gave the overall look; all sizes and the inside were chosen here.
**It is not a SCARA.** `config.py`, `sim.py` and the SCARA kinematics do not describe it.

## Use
Select `ARM_CTRL`, then Object Properties > Custom Properties.

| Slider | Range | Moves |
|---|---|---|
| `j1_deg` | -170 to 170 | base turns |
| `j2_deg` | -45 to 80 | shoulder, + leans forward |
| `j3_deg` | -60 to 45 | elbow, + lowers the forearm |
| `j4_deg` | -180 to 180 | forearm rolls |
| `j5_deg` | 0 to 110 | wrist, + lifts the hand forward |
| `grip` | 0 to 1 | open hand to thumb and index pinch |
| `straight`, `covers`, `explode` | 0 to 1 | straight fingers, covers on or off, parts apart |

Playing the timeline overwrites the sliders. Some slider combinations can reach the floor or the arm's own base, as on a real arm; there is no automatic stop.

## Sizes (mm)
Shoulder height 290, shoulder to elbow 300, elbow to wrist 360.
Wrist position, with a = j2 and b = j2 + j3: reach = 300 sin a + 360 cos b, height = 290 + 300 cos a - 360 sin b, x = reach cos j1, y = reach sin j1.

## Rebuild (from the project folder)
    Blender -b --factory-startup --python cad/build_robot_arm.py -- --save cad/robot_arm.blend --stl cad/stl_arm --dump DIR
    uv run --no-project --python 3.12 --with numpy --with scipy --with manifold3d python cad/robot_arm_checks.py DIR size    # also: static, grip, near, demo1, demo2
    python cad/robot_arm_lists.py
    Blender -b cad/robot_arm.blend --python cad/robot_arm_deliver.py -- stills full_arm,hand_open

## Limits
Motor torque and the strength of the main parts are estimated in [docs/torque_and_strength.md](../docs/torque_and_strength.md). The shoulder motor and its 8 mm shaft are too small for the arm at full stretch. No wires, screw threads, bearing balls or gear teeth. Cords follow preset shapes for each grip value.
