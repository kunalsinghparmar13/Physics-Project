# SCARA Robotic Arm Simulation

Controlled by hand movement through a laptop camera. NST-SVYASA B.Tech first-year end-semester project.

The camera watches your hand. The index fingertip becomes a target point, inverse
kinematics turns it into two joint angles, and a simulated two-link SCARA arm
moves its tip to follow your finger. Pinching thumb and index finger closes the
gripper. The arm exists only as a simulation; a full-scale CAD model (Blender +
STEP) shows what the physical arm would look like, with the same dimensions.

![SCARA arm CAD model](cad/renders/isometric.png)

## Install

Python **3.9 – 3.12** (MediaPipe has no wheels for newer Pythons yet).

```bash
pip install -r requirements.txt
python -c "import cv2, mediapipe, pygame; print('ok')"
```

MediaPipe 0.10.21 and older ship `mp.solutions.hands`, which `vision.py` uses directly.
Newer versions dropped it: `vision.py` then switches to the Tasks API, which needs
`hand_landmarker.task` next to `vision.py` (the error message gives the download link).

## Run

| Command | What it does |
|---|---|
| `python main.py mouse` | Arm follows the mouse. Hold the left button to close the gripper. No camera needed. |
| `python main.py camera` | Arm follows your index fingertip. Pinch to close the gripper. |
| `python main.py camera 1` | Same, with camera index 1 (try this if the window is black). |
| `python vision.py` | Hand tracker alone: prints `(x, y, pinch)` in metres. `--raw`, `--jitter` for tuning. |
| `python calibrate.py` | Sweep your hand for 15 s; prints `CAM_*` values for `config.py`. |
| `python -m pytest` | All unit tests (no camera or window needed). |

## How it fits together

```
camera ──► vision.py ──(x, y, pinch) m──► kinematics.ik ──(θ1, θ2, clamped)──► sim.py ──► window
             Member 1                        Member 2                            Member 3
                              main.py + config.py + cad/  (Member 4)
```

| File | Owner | Role |
|---|---|---|
| `config.py` | Member 4 | Shared constants: link lengths, joint limits, camera/workspace mapping. Metres and radians. |
| `vision.py` | Member 1 | Camera + MediaPipe hand tracking, mapping to metres, smoothing, pinch. |
| `kinematics.py` | Member 2 | `fk(t1, t2)` and `ik(x, y)` for the planar two-link arm. |
| `sim.py` | Member 3 | pygame drawing, speed-limited motion, workspace circles, gripper cue. |
| `main.py`, `calibrate.py` | Member 4 | Main loop (mouse / camera mode) and camera calibration. |
| `cad/` | Member 4 | Blender model, STEP file, renders, dimensioned drawing. |
| `docs/` | all | Report sections. Start at [docs/report.md](docs/report.md). |

Function contract (do not change without telling everyone):

| Function | Returns |
|---|---|
| `vision.HandTracker().get_target()` | `(x, y, pinch)` in metres, or `None` before the first hand is seen |
| `kinematics.fk(t1, t2)` | `(x, y)` in metres |
| `kinematics.ik(x, y)` | `(t1, t2, was_clamped)`; always returns angles |
| `sim.ArmSim().draw(t1, t2, target, pinch, clamped)` | draws one frame |

## CAD model

Full scale, millimetres, built by scripts from `config.py`, so the CAD can never disagree
with the code. L1 = 300 mm, L2 = 200 mm, reach 100–500 mm (161.5 mm inner reach at the ±150° elbow limit).

| File | What |
|---|---|
| `cad/scara_arm.blend` | Rigged Blender model. Rotate empties `J1`, `J2` about Z; set `Tip["grip"]` 0..1 to close the jaws. Joint limits from `config.py` are applied. |
| `cad/scara_arm.step` | STEP assembly (11 named solids) for Fusion 360 / FreeCAD / SolidWorks / Onshape |
| `cad/scara_arm.stl` | Mesh of the assembly (mm) |
| `cad/scara_drawing.pdf` | A3 drawing with dimensions (plan + front view) |
| `cad/renders/` | Front, top, isometric, gripper closed, workspace |
| `cad/reach_check.json` | Reach measured in Blender vs config |

Rebuild everything after changing `config.py`:

```bash
/Applications/Blender.app/Contents/MacOS/Blender -b --factory-startup --python cad/build_blender.py   # macOS
blender -b --factory-startup --python cad/build_blender.py                                         # Windows/Linux
pip install cadquery matplotlib
python cad/build_step.py
python cad/drawing.py
```

## Git workflow

Each member works on their own branch (`vision`, `kinematics`, `sim`, `integration`),
commits small and often, and merges to `main` only when their tests pass. Never edit
someone else's file; ask them or open an issue.
