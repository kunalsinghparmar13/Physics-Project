# tests/test_vision.py -- run with: python -m pytest (or just python tests/test_vision.py)
# Tests the vision maths with fake landmarks, so no camera, cv2 or mediapipe is needed.
import math, os, random, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from config import (X_MIN, X_MAX, Y_MIN, Y_MAX, CAM_X_MIN, CAM_X_MAX,
                    CAM_Y_MIN, CAM_Y_MAX, PINCH_THRESHOLD)
from vision import _map, image_to_workspace, TargetFilter

OPEN = 0.20     # thumb far from the index tip (image units)


def thumb_at(tip, d):
    """Thumb placed d image units to the right of the tip."""
    return (tip[0] + d, tip[1])


def test_map_endpoints_and_clamp():
    assert _map(0.0, 0.0, 1.0, 10.0, 20.0) == 10.0
    assert _map(1.0, 0.0, 1.0, 10.0, 20.0) == 20.0
    assert abs(_map(0.25, 0.0, 1.0, 10.0, 20.0) - 12.5) < 1e-12
    assert _map(-5.0, 0.0, 1.0, 10.0, 20.0) == 10.0     # clamped low
    assert _map(5.0, 0.0, 1.0, 10.0, 20.0) == 20.0      # clamped high
    assert _map(0.25, 0.0, 1.0, 20.0, 10.0) == 17.5     # reversed output range


def test_corners_map_to_workspace_corners():
    x, y = image_to_workspace(CAM_X_MIN, CAM_Y_MIN)      # top-left of camera rectangle
    assert abs(x - X_MIN) < 1e-12 and abs(y - Y_MAX) < 1e-12
    x, y = image_to_workspace(CAM_X_MAX, CAM_Y_MAX)      # bottom-right
    assert abs(x - X_MAX) < 1e-12 and abs(y - Y_MIN) < 1e-12
    x, y = image_to_workspace(0.5, 0.5)                  # centre
    assert abs(x - (X_MIN + X_MAX) / 2) < 1e-12
    assert abs(y - (Y_MIN + Y_MAX) / 2) < 1e-12


def test_moving_right_increases_x():
    xs = [image_to_workspace(u, 0.5)[0] for u in (0.2, 0.4, 0.6, 0.8)]
    assert xs == sorted(xs) and xs[0] < xs[-1]


def test_moving_up_increases_y():
    # Moving the hand up means smaller image v (image y points down).
    ys = [image_to_workspace(0.5, v)[1] for v in (0.8, 0.6, 0.4, 0.2)]
    assert ys == sorted(ys) and ys[0] < ys[-1]


def test_outside_camera_rectangle_is_clamped():
    for u, v in [(0.0, 0.0), (1.0, 1.0), (-0.3, 0.5), (0.5, 1.4)]:
        x, y = image_to_workspace(u, v)
        assert X_MIN <= x <= X_MAX and Y_MIN <= y <= Y_MAX


def test_none_before_first_hand():
    f = TargetFilter()
    assert f.lost() is None


def test_first_sighting_is_not_smoothed():
    f = TargetFilter(alpha=0.3)
    tip = (0.7, 0.3)
    x, y, _ = f.update(tip, thumb_at(tip, OPEN))
    ex, ey = image_to_workspace(*tip)
    assert abs(x - ex) < 1e-12 and abs(y - ey) < 1e-12


def test_smoothing_formula():
    alpha = 0.3
    f = TargetFilter(alpha=alpha)
    a, b = (0.3, 0.5), (0.7, 0.5)
    x0, _, _ = f.update(a, thumb_at(a, OPEN))
    x1, _, _ = f.update(b, thumb_at(b, OPEN))
    raw = image_to_workspace(*b)[0]
    assert abs(x1 - (alpha * raw + (1 - alpha) * x0)) < 1e-12


def test_smoothing_converges_to_a_still_hand():
    f = TargetFilter(alpha=0.3)
    tip = (0.6, 0.4)
    f.update((0.2, 0.8), thumb_at((0.2, 0.8), OPEN))
    for _ in range(60):                                   # 2 s at 30 FPS
        x, y, _ = f.update(tip, thumb_at(tip, OPEN))
    ex, ey = image_to_workspace(*tip)
    assert abs(x - ex) < 1e-6 and abs(y - ey) < 1e-6


def test_larger_alpha_responds_faster():
    slow, fast = TargetFilter(alpha=0.1), TargetFilter(alpha=0.8)
    start, goal = (0.2, 0.5), (0.8, 0.5)
    for f in (slow, fast):
        f.update(start, thumb_at(start, OPEN))
    xs = slow.update(goal, thumb_at(goal, OPEN))[0]
    xf = fast.update(goal, thumb_at(goal, OPEN))[0]
    target = image_to_workspace(*goal)[0]
    assert abs(target - xf) < abs(target - xs)


def test_still_hand_with_noise_wobbles_less_than_1cm():
    # Done-checklist item: standing still, numbers change by less than about 0.01 m.
    # Simulate MediaPipe landmark noise of +/-0.005 image units (~3 px on 640 px).
    rng = random.Random(1)
    f = TargetFilter(alpha=0.3)
    tip = (0.5, 0.5)
    xs, ys = [], []
    for i in range(300):
        noisy = (tip[0] + rng.uniform(-0.005, 0.005), tip[1] + rng.uniform(-0.005, 0.005))
        x, y, _ = f.update(noisy, thumb_at(noisy, OPEN))
        if i >= 30:                                        # after the filter has settled
            xs.append(x); ys.append(y)
    assert max(xs) - min(xs) < 0.01
    assert max(ys) - min(ys) < 0.01


def test_pinch_true_when_close_false_when_open():
    f = TargetFilter()
    tip = (0.5, 0.5)
    assert f.update(tip, thumb_at(tip, OPEN))[2] is False
    assert f.update(tip, thumb_at(tip, PINCH_THRESHOLD * 0.5))[2] is True
    assert f.update(tip, thumb_at(tip, OPEN))[2] is False


def test_pinch_uses_diagonal_distance():
    f = TargetFilter()
    tip = (0.5, 0.5)
    d = PINCH_THRESHOLD * 0.9 / math.sqrt(2)               # diagonal distance 0.9 * threshold
    assert f.update(tip, (tip[0] + d, tip[1] + d))[2] is True


def test_pinch_hysteresis_prevents_flicker():
    f = TargetFilter()
    tip = (0.5, 0.5)
    f.update(tip, thumb_at(tip, PINCH_THRESHOLD * 0.5))    # closed
    # Hovering just above the close threshold must not reopen the gripper...
    for d in (1.05, 0.98, 1.1, 1.02, 1.2):
        assert f.update(tip, thumb_at(tip, PINCH_THRESHOLD * d))[2] is True
    # ...only a clearly open hand does.
    assert f.update(tip, thumb_at(tip, PINCH_THRESHOLD * 1.6))[2] is False
    # And from open, hovering just above the threshold must not close it.
    assert f.update(tip, thumb_at(tip, PINCH_THRESHOLD * 1.05))[2] is False


def test_lost_hand_holds_last_value():
    f = TargetFilter()
    tip = (0.4, 0.6)
    good = f.update(tip, thumb_at(tip, OPEN))
    for _ in range(10):                                    # hand out of view for 10 frames
        assert f.lost() == good


def test_return_type_matches_contract():
    f = TargetFilter()
    tip = (0.5, 0.5)
    out = f.update(tip, thumb_at(tip, OPEN))
    assert isinstance(out, tuple) and len(out) == 3
    assert isinstance(out[0], float) and isinstance(out[1], float)
    assert isinstance(out[2], bool)


def test_bad_alpha_rejected():
    for bad in (0.0, -0.1, 1.5):
        try:
            TargetFilter(alpha=bad)
        except ValueError:
            continue
        raise AssertionError(f"alpha={bad} should be rejected")


if __name__ == "__main__":
    tests = [v for k, v in list(globals().items()) if k.startswith("test_") and callable(v)]
    for t in tests:
        t()
    print(f"all {len(tests)} vision tests passed")
