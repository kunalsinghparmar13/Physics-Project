# 4. Vision input (Member 1, Vision Engineer "Eyes")

File: `vision.py` · Tests: `tests/test_vision.py`

## 4.1 What the module does

`vision.HandTracker().get_target()` reads one camera frame and returns the arm
target `(x, y, pinch)` in metres, already inside the arm workspace. Before the
first hand is ever seen it returns `None`; after that it never returns `None`
again. If the hand is lost, it keeps returning the last good value, so the arm
holds still instead of jumping or crashing.

```
camera frame ──► mirror flip ──► MediaPipe Hands ──► landmarks 4 and 8 (0..1)
     ──► map camera rectangle → workspace (metres, y flipped)
     ──► exponential smoothing ──► pinch test with hysteresis ──► (x, y, pinch)
```

## 4.2 How hand tracking works

MediaPipe Hands is a two-stage neural network. A palm detector finds the hand
in the frame, then a landmark model predicts 21 points on it. While the hand is
being tracked, the landmark model runs on the region found in the previous frame,
so the slower detector does not have to run on every frame. Each landmark has
`x` and `y` normalised to 0..1 of the image width and height, which makes the
code independent of the camera resolution.

| Landmark | Point | Used for |
|---|---|---|
| 8 | Index fingertip | Target position |
| 4 | Thumb tip | Pinch (distance to landmark 8) |

`max_num_hands=1`: if two hands appear, MediaPipe reports only one of them
(whichever it is most confident about), so the arm follows one hand only.

**API versions.** MediaPipe releases up to 0.10.21 provide `mp.solutions.hands`.
Newer releases (checked: 1.3.0) removed it. `vision.py` checks which one is
installed. If `mp.solutions` is missing, it uses the newer *Tasks* API
(`HandLandmarker`), which needs the model file `hand_landmarker.task` next to
`vision.py` (download link in the error message, or set `SCARA_HAND_MODEL`).
Tested: legacy backend with mediapipe 0.10.21 on Python 3.12.

## 4.3 Mirror view and coordinate flip

* The frame is flipped horizontally (`cv2.flip(frame, 1)`) **before** detection.
  Without this, moving your hand to the right would move the arm to the left,
  because the camera faces you.
* Image coordinates have their origin at the top-left and **y increases
  downward**. The arm's y increases upward, so the y range is mapped reversed:
  the top of the camera rectangle maps to `Y_MAX` and the bottom to `Y_MIN`.

## 4.4 Mapping to metres

Only the central part of the image is used (`CAM_X_MIN..CAM_X_MAX`,
`CAM_Y_MIN..CAM_Y_MAX` = 0.10..0.90). Near the image edges the hand is often
cut off and detection fails, and the user would have to stretch to reach them.
Each axis is a clamped linear map:

```
t = clamp((v − a) / (b − a), 0, 1)
out = (1 − t)·c + t·d
x = map(u, CAM_X_MIN, CAM_X_MAX, X_MIN, X_MAX)       # −0.45 … 0.45 m
y = map(v, CAM_Y_MIN, CAM_Y_MAX, Y_MAX, Y_MIN)       #  0.48 … 0.05 m (reversed)
```

The form `(1−t)·c + t·d` is used instead of `c + t·(d−c)` because it gives
exactly `c` and `d` at the ends. The second form returned 0.04999… instead of
`Y_MIN = 0.05`, which put the target slightly outside the workspace. The unit
tests caught this.

The camera rectangle (yellow box in the camera window) is shown so Member 4 can
calibrate it. `python vision.py --raw` prints the raw landmark values for that.

## 4.5 Smoothing

Landmarks wobble by a few pixels from frame to frame even when the hand is
still. This would make the arm shake. Exponential smoothing fixes it:

```
s_new = α · raw + (1 − α) · s_old          (first sighting: s = raw)
```

* **Small α** (e.g. 0.1): very steady, but it lags behind the hand.
* **Large α** (e.g. 0.8): responds quickly, but passes the jitter through.
* **Chosen α = 0.3** (the default). After *n* frames a step change has reached
  1 − 0.7ⁿ of its size: 66 % after 3 frames, 97 % after 10 frames (≈ 0.33 s at
  30 FPS). Uniform landmark noise of ±0.005 image units (≈ ±3 px on a 640 px
  image) moves the target by less than 1 cm (this is tested). The simulation
  limits joint speed anyway (`MAX_OMEGA`), so the extra lag is hardly noticeable.

## 4.6 Pinch detection

`pinch = distance(landmark 4, landmark 8)` in image units, compared with
`PINCH_THRESHOLD = 0.05`. A single threshold makes the gripper flicker when the
distance stays near 0.05. So the module uses **hysteresis**:

* it closes when the distance drops below `0.05`
* it opens only when the distance rises above `0.05 × 1.4 = 0.07`

Limitation: the distance is in image units, so the same physical pinch looks
larger when the hand is closer to the camera. In normal use (hand 40–80 cm from
the laptop) the gap between 0.05 and 0.07 is enough.

## 4.7 Failure handling

| Situation | Behaviour |
|---|---|
| Camera cannot be opened | Clear error: try camera index 1, check OS camera permission |
| Frame read fails | Return last good value |
| No hand in frame | Return last good value (arm freezes in place) |
| Hand never seen yet | Return `None` (main.py keeps its default target) |
| Target outside the camera rectangle | Clamped to the workspace edge |
| Newer mediapipe without `solutions` | Uses Tasks API, or a clear message about the model file |

Pressing `q` in the camera window hides it without stopping tracking.

## 4.8 Testing

Unit tests (`python tests/test_vision.py` or `python -m pytest`) use fake
landmarks, so they need no camera: **17 tests, all passing**. They check the mapping
end points and clamping, the direction of x and y, the smoothing formula and
how it converges, larger α responding faster, the wobble of a still hand
being < 1 cm, pinch true/false, hysteresis, a lost hand holding its value,
`None` before the first sighting, and the return types required by the contract.

Live checks with the camera: `python vision.py` (numbers), `python vision.py --jitter`
(how much a still hand wobbles over one second, in metres).

Done checklist (team plan, Member 1):

- [x] Moving the hand left/right changes x the correct way (mirror view). *(unit test, confirm live)*
- [x] Moving the hand up increases y. *(unit test, confirm live)*
- [x] Standing still, numbers change by < 0.01 m. *(simulated noise test, confirm live with `--jitter`)*
- [x] Pinching prints True, opening prints False.
- [x] Taking the hand out of view does not crash.
- [x] α is explained above.

## 4.9 Tuning results (fill in on the demo laptop)

Measure each row with `python vision.py --jitter`, with the hand held still.

| Lighting | Hand distance | α | Wobble dx / dy (m) | Detection OK? | Notes |
|---|---|---|---|---|---|
| Room light | 50 cm | 0.3 | | | |
| Room light | 80 cm | 0.3 | | | |
| Dim room | 50 cm | 0.3 | | | |
| Bright window behind | 50 cm | 0.3 | | | |
| Room light | 50 cm | 0.1 / 0.6 | | | compare lag vs jitter |

## 4.10 Limits

* Needs reasonable light. In a dim room, or with a bright window behind the hand
  (backlight), detection drops out or the landmarks jump.
* One hand only. A second hand can take over the tracking.
* 2-D only: moving the hand towards or away from the camera does nothing, but it
  changes the pinch distance in image units.
* Smoothing adds a small delay (about 0.1–0.3 s to settle).

## 4.11 Alternatives considered

* **Colour-marker tracking** (plain OpenCV HSV threshold): simpler and needs no
  model, but breaks whenever the lighting or the background colour changes.
* **Face tracking**: also robust, but controlling a target with your head is less
  direct than pointing with a fingertip.
* **Kalman filter** instead of exponential smoothing: it predicts motion, so it
  lags less, but it has more parameters to tune. Exponential smoothing is enough
  here because the simulation already limits joint speed.
* **Hand landmarks (chosen)**: they track reliably, need no marker, and also
  give the pinch gesture.

## 4.12 Viva answers (short)

* **Why smooth?** Raw landmarks wobble by a few pixels every frame. Without
  smoothing the arm would shake.
* **Larger α?** It follows the hand faster but lets more jitter through. At α = 1
  there is no smoothing at all.
* **Why is y flipped?** Image y points down and the arm's y points up.
* **Why mirror the image?** So that moving the hand right moves the arm right, like a mirror.
* **Two hands?** `max_num_hands=1`, so only one hand is tracked. The second is ignored.
* **Hand lost?** The last good value is returned, so the arm holds still.
