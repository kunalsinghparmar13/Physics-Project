# 6. Integration and testing (Member 4 with all)

## 6.1 Architecture

```
            ┌──────────── config.py (shared constants, Member 4) ───────────┐
            ▼                        ▼                           ▼            ▼
camera ─► vision.py ──(x, y, pinch)──► kinematics.ik ──(θ1, θ2, clamped)──► sim.py ─► window
          Member 1     metres          Member 2       radians               Member 3
                                  ▲
           mouse ─► px_to_world ──┘   (mouse mode: no camera needed)
                    main.py: loop, mode switch, clean shutdown (Member 4)
```

* Units are metres and radians everywhere. Degrees only appear in on-screen text.
* `main.py` imports `vision` only in camera mode. That way mouse mode runs on a
  laptop without OpenCV or MediaPipe, and a camera problem never blocks the
  other three members.
* `vision.get_target()` returns `None` only before the first hand is seen. While
  that happens, `main.py` keeps the arm at its start target (0, 0.3 m).
* `ik` always returns angles and a `clamped` flag, so the arm never freezes. It
  stretches toward an unreachable target, and the sim shows a red warning.

## 6.2 Calibration

`python calibrate.py`: sit where you will demo and sweep the fingertip over
the area you can reach comfortably for 15 s. The script records the raw landmark
values, ignores the extreme 2 % at each end, shrinks the box by 0.02 and prints
the `CAM_X_MIN/MAX`, `CAM_Y_MIN/MAX` lines for `config.py`. A relaxed hand then
sweeps the whole workspace, from `X_MIN` to `X_MAX` and `Y_MIN` to `Y_MAX`.

| Date | Laptop / camera | Distance | Values found | Notes |
|---|---|---|---|---|
| | | | | |

## 6.3 Automated tests

Run `python -m pytest`. No camera or window is needed.

| Suite | Owner | Tests | Status |
|---|---|---|---|
| `tests/test_vision.py` | 1 | 17: mapping, axis directions, smoothing, jitter < 1 cm, pinch + hysteresis, lost hand | pass |
| `tests/test_kinematics.py` | 2 | fk known points, ik round trip, clamping | waiting for `kinematics.py` |
| `tests/test_cad.py` | 4 | 5: CAD lengths = config, reach = sim circles, Blender measured reach, clearance | pass |
| `main.py` smoke test | 4 | 60 frames of mouse mode, no display (SDL dummy driver), with a stand-in `ik` | pass, rerun with the real `kinematics.py` |

## 6.4 System test table

Run each test on the demo laptop once all modules are merged, and fill in the results.

| # | Test | Expected result | Owner of fix | Result | Notes |
|---|---|---|---|---|---|
| 1 | Mouse mode, move across the workspace | Arm tip follows the mouse smoothly | 3 or 2 | | |
| 2 | Mouse far outside reach | Arm stretches toward it, red clamped warning | 2, 3 | | |
| 3 | Mouse very close to the base (< 161 mm) | Arm folds to the θ2 limit, clamped warning | 2, 3 | | see CAD 3.4 |
| 4 | Camera, hand moves left to right | Arm tip moves left to right (not reversed) | 1 | | |
| 5 | Camera, hand held still | Arm stays still, no shaking | 1 | | `vision.py --jitter` |
| 6 | Camera, hand leaves the frame | Arm freezes at last position, no crash | 1 | | |
| 7 | Camera, fast hand motion | Arm glides at limited speed | 3 | | |
| 8 | Pinch | Gripper indicator changes colour | 1, 3 | | |
| 9 | Dim room or bright window behind | Note how tracking degrades, list in report | 1 | | |
| 10 | Run for 5 minutes | No slowdown, no memory growth | all | | |
| 11 | Close the window | Program exits cleanly, camera light turns off | 4 | | |

## 6.5 Bug log

| # | Found by | Description | Owner | Status |
|---|---|---|---|---|
| 1 | Member 1 (unit test) | `_map` returned 0.04999… instead of `Y_MIN = 0.05` at the clamped edge (floating-point rounding in `c + t·(d−c)`) | 1 | fixed: `(1−t)·c + t·d` |
| 2 | Member 1 | Newest MediaPipe (1.x) has no `mp.solutions.hands` | 1 | fixed: Tasks API fallback, `mediapipe<0.10.22` in requirements |
| 3 | Member 4 (CAD) | Sim's inner circle (100 mm) is not reachable with the ±150° θ2 limit, real inner reach is 161.5 mm | 3 (optional) | open: consider drawing the 161.5 mm circle too |
