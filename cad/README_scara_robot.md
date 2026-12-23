# SCARA robot with two-jaw gripper

An industrial-style SCARA: white column, two links that turn flat, a hood over the motors and a 16 mm shaft that moves up and down. It is this project's own design. The general look follows industrial SCARA robots such as ABB's, and the idea of a small mechanical gripper came from a stock picture. It has no parts, logos or measurements from either.

**It is a display and teaching model.** Motor torque and the strength of the main parts are estimated in [docs/torque_and_strength.md](../docs/torque_and_strength.md); nothing was tested on a real arm. Wires, screw threads, bearing balls and the inside of motors and gearboxes are not modelled, and the lead screw does not turn.

## Sizes that match the simulation
| | |
|---|---|
| Shoulder to elbow | 300 mm |
| Elbow to tool axis | 200 mm |
| Shoulder angle | -90 to 180 degrees |
| Elbow angle | -150 to 150 degrees |
| Shaft travel | 40 mm |
| Gripper opening | about 64 mm |

## Use it
Open `scara_robot.blend`, click `SCARA_CTRL`, then Object Properties > Custom Properties: `theta1_deg`, `theta2_deg`, `z_mm`, `grip` (1 is closed), `covers` (0 shows the motors), `explode`. Space plays the 16-second demo, which overwrites the sliders.

In the browser it is the first tab of `sim_browser.py`, moved by the team's `main.py`, `sim.py` and `kinematics.py`.

## How the gripper works
A micro servo turns the left gear arm. That gear turns the right one the opposite way, so both jaws move together. A second link beside each arm makes a parallelogram, which keeps the jaws upright while they open and close.

## Files
- `scara_robot_parts.py`: every size, part and screw. `build_scara_robot.py` builds the model from it.
- `scara_robot_checks.py` and `.json`: the checks and their results
- `scara_robot_parts_list.csv`, `scara_robot_retention.csv`: parts, and what holds each pin, shaft and bearing
- `renders_robot/`: pictures and video. `stl_robot/`: the parts you would make, in mm

## Rebuild
```bash
BLENDER=/Applications/Blender.app/Contents/MacOS/Blender
$BLENDER -b --factory-startup --python cad/build_scara_robot.py -- --save cad/scara_robot.blend --dump /tmp/robot --stl cad/stl_robot
uv run --no-project --with numpy --with scipy --with manifold3d python cad/scara_robot_checks.py /tmp/robot
$BLENDER -b --factory-startup cad/scara_robot.blend --python cad/export_web_scara.py
python cad/scara_robot_deliver.py
```
