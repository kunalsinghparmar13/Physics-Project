# SCARA Robotic Arm Simulation

Controlled by hand movement through a laptop camera. NST-SVYASA B.Tech first-year end-semester project.

The camera watches your hand. Your hand sets a target point, inverse kinematics turns
it into two joint angles, and a simulated two-link SCARA arm moves its tip there.
Pinching thumb and index finger closes the gripper. The arm exists only as a
simulation, with CAD models that show what a physical arm would look like.

**Try it online:** [SCARA](https://scara-robot-arm.onrender.com) and [new robot arm](https://scara-robot-arm.onrender.com/arm).
The site sleeps when nobody uses it, so the first visit can take about a minute.

| SCARA (team code) | New robot arm |
|---|---|
| ![White SCARA with a two-jaw gripper](cad/renders_robot/full_arm.png) | ![Upright five-axis arm with a hand](cad/renders_arm/full_arm.png) |
| Two links that turn flat, a shaft that moves up and down, and a two-jaw gripper. Moved by the team's `main.py`, `kinematics` and `sim.py`. | Five joints and a five-finger hand. Not a SCARA: it has its own maths in `web/robot_arm.html`. |

## Quick start: the 3D simulation

Open <https://scara-robot-arm.onrender.com> in Chrome. The second tab, <https://scara-robot-arm.onrender.com/arm>, is
the new robot arm.

To run it on your own computer, which makes the SCARA smoother, use [uv](https://docs.astral.sh/uv/).
There is nothing else to install. In the project folder:

```bash
uv run --no-project --python 3.12 --with pygame --with opencv-python --with "mediapipe<0.10.22" python sim_browser.py
```

The program prints the address to open in Chrome. If you used `pip` as below, run `python sim_browser.py` instead.

What you can do on both tabs:

* **Move the arm** with the mouse (SCARA), with the sliders (new robot arm) or with your camera.
* **Pick and drop.** Choose a load, then press *Pick and drop*, or *Pick up* and choose where to drop it. Some loads stand, some lie on their side, and the robot arm also has buckets that need all five fingers.
* **Change the motor torque** from 0.1 to 8 times the design. If the grip is too weak, the load drops. If the other motors are too weak, the arm slows down or sinks. The page says how much torque it needs.
* **See the torque** each motor needs and can give.
* **Record and replay.** Press *Record*, move the arm in any way, press *Stop recording*, then *Replay*. The arm repeats the job.
* **Sorting job.** The arm sorts several objects by itself: round ones to the blue rings, square ones to the green rings. It is given the list; it does not see them.
* **See parts**, the small button in the corner of the picture, opens the arm on its own. *Separate all parts* pulls every part out and names the important ones.
* Take the **covers** off to see the motors, run the **demo**, or let the **view** follow the arm.

### Camera control

Click *Use my camera*, allow it, and hold your open palm still for a second.

On the new robot arm, the hand follows your palm: left and right, forward and back, up and down.
On the SCARA, the gripper follows your palm the same way.

Your fingers move the robot's fingers, and a pinch or a fist closes the grip. To pick up a load,
go over it, lower your hand, close it, and raise it again. Lower and open it to put the load down.
The text under the camera picture gives the next step. Pictures are read on your own
computer and are not saved. Online, if your browser can't read them itself, the page says so and sends them to the server.


## Put it online (Render)

`render.yaml` and `Dockerfile` run the 3D simulation as a website. On [render.com](https://render.com), choose
**New > Blueprint**, pick this repository and press **Apply**. After that, every push to `main` goes online by itself.

- Everyone who opens the SCARA tab moves the same arm. Each visitor has their own new robot arm.
- The visitor's browser finds the hand (`web/hands.js`, the same maths as `gestures.py`), so camera pictures don't travel to the server.
- The SCARA still lags a little online, because the team's simulation runs on the server.

## Install with pip

Python **3.9 – 3.12** (MediaPipe has no wheels for newer Pythons yet).

```bash
pip install -r requirements.txt
python -c "import cv2, mediapipe, pygame; print('ok')"
```

MediaPipe 0.10.21 and older ship `mp.solutions.hands`, which `vision.py` uses directly.
Newer versions dropped it: `vision.py` then switches to the Tasks API, which needs
`hand_landmarker.task` next to `vision.py` (the error message gives the download link).

## Other ways to run

| Command | What it does |
|---|---|
| `python sim_browser.py` | The 3D simulation, on your own computer. Online: <https://scara-robot-arm.onrender.com>. |
| `python main.py mouse` | Flat 2D window. The arm follows the mouse. Hold the left button to close the gripper. No camera needed. |
| `python main.py camera` | Flat 2D window. The arm follows your index fingertip. Pinch to close the gripper. |
| `python main.py camera 1` | Same, with camera index 1 (try this if the window is black). |
| `python vision.py` | Hand tracker alone: prints `(x, y, pinch)` in metres. `--raw`, `--jitter` for tuning. |
| `python calibrate.py` | Sweep your hand for 15 s; prints `CAM_*` values for `config.py`. |

## Tests

No camera or window is needed. The kinematics tests run from their own folder:

```bash
python -m pytest tests
cd kinematics && python -m pytest tests
```

The first has 37 tests (vision, camera control, CAD) and the second has 24. The live test table in
[docs/integration_testing.md](docs/integration_testing.md) still has to be filled in with a real camera.

## How it fits together

```
camera ──► vision.py ──(x, y, pinch) m──► kinematics.ik ──(θ1, θ2, clamped)──► sim.py ──► window
             Member 1                        Member 2                            Member 3
                              main.py + config.py + cad/  (Member 4)
```

`sim_browser.py` runs the same `main.py`, `kinematics` and `sim.py`, and shows the angles on the 3D
model instead of the 2D window. In the browser, `gestures.py` reads the camera in place of `vision.py`.

| File | Owner | Role |
|---|---|---|
| `config.py` | Member 4 | Shared constants: link lengths, joint limits, camera/workspace mapping. Metres and radians. |
| `vision.py` | Member 1 | Camera + MediaPipe hand tracking, mapping to metres, smoothing, pinch. |
| `kinematics/kinematics.py` | Member 2 | `fk(t1, t2)` and `ik(x, y)` for the planar two-link arm. See [its README](kinematics/README.md). |
| `sim.py` | Member 3 | pygame drawing, speed-limited motion, workspace circles, gripper cue. |
| `main.py`, `calibrate.py` | Member 4 | Main loop (mouse / camera mode) and camera calibration. |
| `sim_browser.py`, `web/` | Member 4 | The 3D simulation: both arms, loads, torque, sorting, record and replay, the moving view, and the parts view (`web/parts.html`, see [its README](web/parts/README.md)). |
| `gestures.py` | Members 1 and 4 | Palm and finger control with the camera, for the browser. |
| `cad/` | Member 4 | Blender models, STEP file, renders, drawings, parts lists. |
| `docs/` | all | Report sections. Start at [docs/report.md](docs/report.md). |

Function contract (do not change without telling everyone):

| Function | Returns |
|---|---|
| `vision.HandTracker().get_target()` | `(x, y, pinch)` in metres, or `None` before the first hand is seen |
| `kinematics.fk(t1, t2)` | `(x, y)` in metres |
| `kinematics.ik(x, y)` | `(t1, t2, was_clamped)`; always returns angles |
| `sim.ArmSim().draw(t1, t2, target, pinch, clamped)` | draws one frame |

## CAD models

| Model | What it is |
|---|---|
| [`cad/scara_robot.blend`](cad/README_scara_robot.md) | White SCARA with a two-jaw gripper, shown in the first tab |
| [`cad/robot_arm.blend`](cad/README_robot_arm.md) | Upright five-axis arm with a hand, shown in the second tab |
| `cad/scara_arm.blend` | First, simple SCARA, used for the report drawing and the STEP file (below) |
| `cad/scara_hand.blend`, `cad/scara_human.blend`, [`cad/scara_real_hand.blend`](cad/README_real_hand.md) | Earlier design studies with a hand on the SCARA |

All the SCARA models use L1 = 300 mm and L2 = 200 mm. The arm reaches 500 mm at full stretch and
161.5 mm folded, because the elbow stops at ±150° (100 mm would need 180°).

### The first model

Full scale, in millimetres, built by scripts that read `config.py`. The other models have their
sizes in their own scripts, so change those too if you change `config.py`.

| File | What |
|---|---|
| `cad/scara_arm.blend` | Rigged Blender model. Rotate empties `J1`, `J2` about Z; set `Tip["grip"]` 0..1 to close the jaws. Joint limits from `config.py` are applied. |
| `cad/scara_arm.step` | STEP assembly (11 named solids) for Fusion 360 / FreeCAD / SolidWorks / Onshape |
| `cad/scara_arm.stl` | Mesh of the assembly (mm) |
| `cad/scara_drawing.pdf` | A3 drawing with dimensions (plan + front view) |
| `cad/renders/` | Front, top, isometric, gripper closed, workspace |
| `cad/reach_check.json` | Reach measured in Blender vs config |

Rebuild it after changing `config.py`:

```bash
/Applications/Blender.app/Contents/MacOS/Blender -b --factory-startup --python cad/build_blender.py   # macOS
blender -b --factory-startup --python cad/build_blender.py                                         # Windows/Linux
pip install cadquery matplotlib
python cad/build_step.py
python cad/drawing.py
```

## Torque and strength

[docs/torque_and_strength.md](docs/torque_and_strength.md) has the formulas, the motor ratings used
and the torque setting each load needs. With the motors in the design, the SCARA's gripper servo
is too weak for loads above about 100 g, and the new robot arm's shoulder motor is slightly too weak
at full stretch.

## Limits

* Simulation only: no real arm was built or measured. Torque and strength are estimates.
* Weak motors follow a simple model: how fast a joint slows or sinks is estimated, with an assumed gearbox friction.
* Loads do not tip over or bounce, and their weights are typical values.
* One camera estimates depth from the size of the hand, so forward and back is less exact than left and right. Good light helps.

## Credits

Hand and body tracking: [MediaPipe](https://github.com/google-ai-edge/mediapipe) by Google. The skin on
`scara_real_hand` is based on Blender's Human Base Meshes (CC BY 4.0).

## Git workflow

Each member works on their own branch (`vision`, `kinematics`, `sim`, `integration`),
commits small and often, and merges to `main` only when their tests pass. Never edit
someone else's file; ask them or open an issue.
