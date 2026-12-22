# SCARA arm with the five-servo hand

`scara_servo_hand.blend` is this project's SCARA arm (300 mm and 200 mm links) with a five-servo hand at the end point.

**Hand design:** "Animation Robotic hand with five servos SG90" by Luca Delbarba on GrabCAD, after the robotic hand concept by Nerman Turkic.
Check the GrabCAD usage terms before you publish or share the hand files. The arm, adapter and rig are this project's own.

## Use
Select `SCARA_CTRL`, then Object Properties > Custom Properties: `theta1_deg`, `theta2_deg`, `z_mm`, `grip`, `straight`, `cover`, `explode`.
Playing the timeline overwrites the sliders.

## Changes made to the hand
- Four 3.4 mm holes through the 20 mm wrist wall, for the M3 screws
- Small clearance grooves where the thumb knuckle, the thumb rocker, the little finger rod and the back cover overlapped other parts
- Added parts the file has holes for but does not include: five pins, ten servo screws, five horn screws, four cover screws

## Rebuild
Unpack the GrabCAD ZIP, then run in this order from the project folder:

    uv run --no-project --python 3.12 --with cadquery --with scipy python cad/extract_servo_hand.py "PROTO ASSEMBLY FINAL.stp"
    uv run --no-project --python 3.12 --with numpy --with scipy --with manifold3d python cad/fit_servo_hand.py
    Blender -b --factory-startup --python cad/build_scara_servo_hand.py -- --save cad/scara_servo_hand.blend --stl cad/stl_servo --dump DIR
    uv run --no-project --python 3.12 --with numpy --with scipy --with manifold3d python cad/servo_hand_checks.py DIR size    # also: static, grip, arm
    Blender -b cad/scara_servo_hand.blend --python cad/servo_deliver.py -- stills front,top

## Limits
Motor torque and strength were not calculated. Wires, servo gears and screw threads are not modelled.
It is a left hand. The simulation `sim.py` still draws the old gripper.
