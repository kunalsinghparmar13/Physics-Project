# vision.py -- owner: Member 1 (Vision Engineer, "Eyes")
"""Camera + hand tracking for the SCARA arm simulation.

Contract (team work plan, A4):
    HandTracker().get_target() -> (x, y, pinch) in metres,
                                  or None before the first hand is ever seen.

Pipeline per frame:
    camera frame -> mirror flip -> MediaPipe Hands (21 landmarks, 0..1 units)
    -> index tip (landmark 8) mapped from the camera rectangle to the arm
       workspace rectangle in metres (image y points down, arm y points up)
    -> exponential smoothing  new = alpha*raw + (1-alpha)*old
    -> pinch = distance(thumb tip 4, index tip 8) < PINCH_THRESHOLD (with hysteresis)
If no hand is found, the last good value is returned so the arm stays still.

The maths lives in TargetFilter, which needs no camera or extra libraries, so it
can be unit tested (tests/test_vision.py). cv2 and mediapipe are imported only
when a HandTracker is created.

Run alone:
    python vision.py              # print (x, y, pinch) while you move your hand
    python vision.py --raw        # also print raw landmark values (for calibration)
    python vision.py --jitter     # hold your hand still: reports wobble in metres
    python vision.py --alpha 0.4 --camera 1
"""
import math
import os
import time

from config import (X_MIN, X_MAX, Y_MIN, Y_MAX, CAM_X_MIN, CAM_X_MAX,
                    CAM_Y_MIN, CAM_Y_MAX, PINCH_THRESHOLD)

INDEX_TIP = 8               # MediaPipe landmark numbers
THUMB_TIP = 4
DEFAULT_ALPHA = 0.3         # smoothing: small = steady but laggy, large = fast but jittery
PINCH_RELEASE_FACTOR = 1.4  # pinch opens only when distance > threshold * this (hysteresis)


def _map(v, a, b, c, d):
    """Linearly map v from [a, b] to [c, d] and clamp to the range."""
    t = (v - a) / (b - a)
    t = min(max(t, 0.0), 1.0)
    # (1-t)*c + t*d hits c and d exactly at t = 0 and 1; c + t*(d-c) can land a
    # rounding error outside the range (e.g. 0.04999999 instead of Y_MIN = 0.05).
    return (1.0 - t) * c + t * d


def image_to_workspace(u, v):
    """Convert a landmark position (u, v) in 0..1 image units (already mirrored)
    into arm workspace metres. Image v points down, arm y points up, so the
    y range is reversed."""
    x = _map(u, CAM_X_MIN, CAM_X_MAX, X_MIN, X_MAX)
    y = _map(v, CAM_Y_MIN, CAM_Y_MAX, Y_MAX, Y_MIN)
    return x, y


class TargetFilter:
    """Turns raw fingertip/thumb landmarks into a steady (x, y, pinch) target.

    Pure Python: no camera needed, so it is what the tests exercise."""

    def __init__(self, alpha=DEFAULT_ALPHA, pinch_threshold=PINCH_THRESHOLD,
                 release_factor=PINCH_RELEASE_FACTOR):
        if not 0.0 < alpha <= 1.0:
            raise ValueError("alpha must be in (0, 1]")
        self.alpha = alpha
        self.close_at = pinch_threshold
        self.open_at = pinch_threshold * release_factor
        self.sx = self.sy = None    # smoothed position in metres
        self.pinch = False
        self.last = None            # last good (x, y, pinch)

    def update(self, tip, thumb):
        """tip, thumb: (u, v) landmark positions in 0..1 image units.
        Returns the new smoothed (x, y, pinch)."""
        x, y = image_to_workspace(tip[0], tip[1])
        if self.sx is None:                     # first sighting: no history to smooth with
            self.sx, self.sy = x, y
        else:
            self.sx = self.alpha * x + (1 - self.alpha) * self.sx
            self.sy = self.alpha * y + (1 - self.alpha) * self.sy

        # Pinch with hysteresis: close below close_at, open only above open_at,
        # so a distance hovering near the threshold does not flicker the gripper.
        d = math.hypot(tip[0] - thumb[0], tip[1] - thumb[1])
        if self.pinch:
            self.pinch = d < self.open_at
        else:
            self.pinch = d < self.close_at

        self.last = (self.sx, self.sy, self.pinch)
        return self.last

    def lost(self):
        """No hand this frame: keep the last good value (None if never seen)."""
        return self.last

    def reset(self):
        self.sx = self.sy = None
        self.pinch = False
        self.last = None


class _LegacyHands:
    """MediaPipe 'solutions' API (mp.solutions.hands), used by most releases."""

    def __init__(self, mp):
        self.hands = mp.solutions.hands.Hands(
            max_num_hands=1, min_detection_confidence=0.6, min_tracking_confidence=0.6)

    def landmarks(self, rgb):
        result = self.hands.process(rgb)
        if result.multi_hand_landmarks:
            return result.multi_hand_landmarks[0].landmark
        return None

    def close(self):
        self.hands.close()


class _TasksHands:
    """MediaPipe 'tasks' API, for newer releases that dropped mp.solutions.
    Needs the model file hand_landmarker.task (see docs/vision_report.md, 4.2)."""

    def __init__(self, mp, model_path):
        if not os.path.exists(model_path):
            raise RuntimeError(
                "This mediapipe version has no mp.solutions.hands and the model file "
                f"'{model_path}' was not found. Download hand_landmarker.task from "
                "https://storage.googleapis.com/mediapipe-models/hand_landmarker/"
                "hand_landmarker/float16/latest/hand_landmarker.task and put it next to "
                "vision.py (or set SCARA_HAND_MODEL to its path).")
        from mediapipe.tasks import python as mp_python
        from mediapipe.tasks.python import vision as mp_vision
        options = mp_vision.HandLandmarkerOptions(
            base_options=mp_python.BaseOptions(model_asset_path=model_path),
            running_mode=mp_vision.RunningMode.VIDEO,
            num_hands=1,
            min_hand_detection_confidence=0.6,
            min_tracking_confidence=0.6)
        self.mp = mp
        self.detector = mp_vision.HandLandmarker.create_from_options(options)
        self.t0 = time.monotonic()
        self.last_ts = -1

    def landmarks(self, rgb):
        ts = int((time.monotonic() - self.t0) * 1000)
        ts = max(ts, self.last_ts + 1)          # timestamps must strictly increase
        self.last_ts = ts
        image = self.mp.Image(image_format=self.mp.ImageFormat.SRGB, data=rgb)
        result = self.detector.detect_for_video(image, ts)
        if result.hand_landmarks:
            return result.hand_landmarks[0]
        return None

    def close(self):
        self.detector.close()


def _make_detector(model_path=None):
    import mediapipe as mp
    if hasattr(mp, "solutions") and hasattr(mp.solutions, "hands"):
        return _LegacyHands(mp)
    if model_path is None:
        model_path = os.environ.get(
            "SCARA_HAND_MODEL",
            os.path.join(os.path.dirname(os.path.abspath(__file__)), "hand_landmarker.task"))
    return _TasksHands(mp, model_path)


class HandTracker:
    WINDOW = "camera (press q in this window to hide)"

    def __init__(self, camera_index=0, alpha=DEFAULT_ALPHA, show=True, model_path=None):
        import cv2                               # imported here so tests need no camera libs
        self.cv2 = cv2
        self.cap = cv2.VideoCapture(camera_index)
        if not self.cap.isOpened():
            raise RuntimeError(
                f"Could not open camera {camera_index}. Try camera_index=1, and check "
                "the OS camera permission for your terminal / IDE.")
        self.detector = _make_detector(model_path)
        self.filter = TargetFilter(alpha=alpha)
        self.show = show
        self.raw = None                          # last raw landmarks (tip, thumb), for debugging

    @property
    def alpha(self):
        return self.filter.alpha

    @property
    def last(self):
        return self.filter.last

    def get_target(self):
        """Return (x, y, pinch) in metres, or the last good value if no hand is seen.
        Returns None only before the first hand has ever been detected."""
        cv2 = self.cv2
        ok, frame = self.cap.read()
        if not ok:
            return self.filter.lost()
        frame = cv2.flip(frame, 1)               # mirror view: hand right -> arm right
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

        lm = self.detector.landmarks(rgb)
        if lm is not None:
            tip, thumb = lm[INDEX_TIP], lm[THUMB_TIP]
            self.raw = ((tip.x, tip.y), (thumb.x, thumb.y))
            target = self.filter.update((tip.x, tip.y), (thumb.x, thumb.y))
        else:
            target = self.filter.lost()          # arm holds still, no crash, no jump

        if self.show:
            self._draw(frame, lm, target)
            cv2.imshow(self.WINDOW, frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                self.show = False
                cv2.destroyWindow(self.WINDOW)
        return target

    def _draw(self, frame, lm, target):
        cv2 = self.cv2
        h, w = frame.shape[:2]
        # camera rectangle that maps onto the workspace
        cv2.rectangle(frame, (int(CAM_X_MIN * w), int(CAM_Y_MIN * h)),
                      (int(CAM_X_MAX * w), int(CAM_Y_MAX * h)), (255, 200, 0), 1)
        if lm is not None:
            tip, thumb = lm[INDEX_TIP], lm[THUMB_TIP]
            pinch = target[2]
            colour = (0, 0, 255) if pinch else (0, 255, 0)
            cv2.circle(frame, (int(tip.x * w), int(tip.y * h)), 10, colour, -1)
            cv2.circle(frame, (int(thumb.x * w), int(thumb.y * h)), 6, (255, 0, 255), -1)
            cv2.line(frame, (int(tip.x * w), int(tip.y * h)),
                     (int(thumb.x * w), int(thumb.y * h)), colour, 2)
        if target is None:
            text = "no hand yet"
        else:
            text = f"x={target[0]:+.3f} m  y={target[1]:.3f} m  pinch={target[2]}"
            if lm is None:
                text += "  (hand lost: holding)"
        cv2.putText(frame, text, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3)
        cv2.putText(frame, text, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)

    def close(self):
        self.cap.release()
        try:
            self.detector.close()
        except Exception:
            pass
        self.cv2.destroyAllWindows()


def _main():
    import argparse
    p = argparse.ArgumentParser(description="Test the hand tracker alone.")
    p.add_argument("--camera", type=int, default=0, help="camera index (try 1 if black)")
    p.add_argument("--alpha", type=float, default=DEFAULT_ALPHA, help="smoothing factor 0..1")
    p.add_argument("--raw", action="store_true", help="also print raw landmark values")
    p.add_argument("--jitter", action="store_true",
                   help="hold your hand still; prints the wobble over the last second")
    p.add_argument("--no-window", action="store_true", help="do not show the camera window")
    args = p.parse_args()

    tracker = HandTracker(camera_index=args.camera, alpha=args.alpha, show=not args.no_window)
    history = []
    try:
        while True:
            t = tracker.get_target()
            line = "None (show your hand)" if t is None else \
                f"x={t[0]:+.3f}  y={t[1]:.3f}  pinch={t[2]}"
            if args.raw and tracker.raw is not None:
                (tu, tv), (hu, hv) = tracker.raw
                line += f"   raw tip=({tu:.3f}, {tv:.3f}) thumb=({hu:.3f}, {hv:.3f})"
            if args.jitter and t is not None:
                history = (history + [(t[0], t[1])])[-30:]
                xs, ys = [p[0] for p in history], [p[1] for p in history]
                line += f"   wobble(1s): dx={max(xs) - min(xs):.4f} m dy={max(ys) - min(ys):.4f} m"
            print(line)
    except KeyboardInterrupt:
        pass
    finally:
        tracker.close()


if __name__ == "__main__":    # quick test: move your hand, watch the numbers
    _main()
