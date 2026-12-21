# SCARA Robotic Arm Simulation, controlled by hand movement

*NST-SVYASA · B.Tech first year · End-semester project · Final report (assembled by Member 4)*

| Member | Role |
|---|---|
| 1 | Vision Engineer ("Eyes") |
| 2 | Kinematics Engineer ("Brain") |
| 3 | Simulation Engineer ("Body") |
| 4 | CAD and Integration Lead ("Glue") |

*(Replace the role numbers with names.)*

## 1. Introduction and objectives (Member 4)

A SCARA (Selective Compliance Articulated Robot Arm) moves in a horizontal plane
with two revolute joints, plus a vertical Z axis. It is the standard arm for fast
pick-and-place work. This project builds the horizontal two-link part as a
real-time **simulation** controlled by the user's hand through a laptop camera.
A full-scale CAD model shows the physical arm it represents.

Objectives:

1. Track the index fingertip with a webcam and convert it into a target point in metres.
2. Use closed-form inverse kinematics to turn the target into joint angles, clamping unreachable targets.
3. Animate the arm in real time with realistic joint speed limits and a gripper cue.
4. Model the arm in CAD with the same dimensions as the code and verify the reach.

What the demo shows: the arm following the hand, gliding at limited speed when
the hand moves fast, a pinch closing the gripper, a clamped warning for
unreachable targets, and the CAD model with matching dimensions.

## 2. Theory: kinematics (Member 2)

*See `docs/kinematics_report.md` (derivation, workspace, singularities, tests).*

## 3. Mechanical design (CAD) (Member 4)

See [cad_report.md](cad_report.md).

## 4. Vision input (Member 1)

See [vision_report.md](vision_report.md).

## 5. Simulation (Member 3)

*See `docs/sim_report.md` (drawing, coordinate conversion, speed limiting, screenshots).*

## 6. Integration and testing (Member 4 with all)

See [integration_testing.md](integration_testing.md).

## 7. Results and limitations (all)

* The CAD reach matches the configuration exactly: 500.0 mm stretched, 100.0 mm
  folded, and 0.00007 mm worst difference from fk over 399 poses.
* With the ±150° elbow limit, the inner reach is 161.5 mm, not 100 mm.
* Vision: one hand only, needs reasonable light, 2-D only (no depth).
* Simulation only: no mass, friction, motor dynamics or gravity.
* *Add screenshots, the accuracy measured in the system tests, and the lighting results.*

## 8. Future work (all)

Add the Z axis (the tool quill in the CAD), drive real servos with encoders,
more gestures (an open palm to stop, a fist to home), and a 3-D view (PyBullet
or the Blender model driven live).

## 9. References (Member 4)

1. K. M. Lynch and F. C. Park, *Modern Robotics: Mechanics, Planning, and Control*, Cambridge University Press, 2017. Chapter 4, Forward Kinematics.
2. Google, *MediaPipe Hands / Hand Landmarker*, https://ai.google.dev/edge/mediapipe/solutions/vision/hand_landmarker
3. OpenCV documentation, https://docs.opencv.org/
4. pygame documentation, https://www.pygame.org/docs/
5. Blender Python API, https://docs.blender.org/api/current/
6. CadQuery documentation, https://cadquery.readthedocs.io/
