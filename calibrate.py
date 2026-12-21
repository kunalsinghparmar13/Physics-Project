# calibrate.py -- owner: Member 4 (CAD and Integration Lead, "Glue")
"""Camera calibration helper (work plan, Part 2 step 4).

Sit where you will demo, run this, and for about 15 seconds sweep your index
fingertip slowly over the area that feels comfortable: far left, far right, as
high and as low as you can reach without stretching. It records the raw landmark
values (0..1 of the image) and prints the CAM_* lines to paste into config.py.

    python calibrate.py            # 15 s, camera 0
    python calibrate.py 20 1       # 20 s, camera 1
"""
import sys
import time

from vision import HandTracker

MARGIN = 0.02     # shrink the box a little so the edges are reachable when relaxed


def percentile(values, q):
    v = sorted(values)
    return v[min(len(v) - 1, max(0, int(round(q * (len(v) - 1)))))]


def main(seconds=15.0, camera_index=0):
    tracker = HandTracker(camera_index=camera_index, show=True)
    us, vs = [], []
    print(f"Sweep your fingertip over your comfortable area for {seconds:.0f} s ...")
    t_end = time.time() + seconds
    try:
        while time.time() < t_end:
            tracker.get_target()
            if tracker.raw is not None:
                (u, v), _ = tracker.raw
                us.append(u)
                vs.append(v)
    finally:
        tracker.close()

    if len(us) < 30:
        raise SystemExit("Not enough hand samples. Check lighting and that your hand is in view.")

    # 2nd / 98th percentile ignores the odd bad detection at the edges
    u0, u1 = percentile(us, 0.02) + MARGIN, percentile(us, 0.98) - MARGIN
    v0, v1 = percentile(vs, 0.02) + MARGIN, percentile(vs, 0.98) - MARGIN
    if u1 - u0 < 0.2 or v1 - v0 < 0.2:
        print("Warning: the sweep was small (< 20 % of the image). Move further, or sit closer.")
    print(f"\n{len(us)} samples. Paste into config.py:\n")
    print(f"CAM_X_MIN, CAM_X_MAX = {u0:.2f}, {u1:.2f}")
    print(f"CAM_Y_MIN, CAM_Y_MAX = {v0:.2f}, {v1:.2f}")


if __name__ == "__main__":
    main(float(sys.argv[1]) if len(sys.argv) > 1 else 15.0,
         int(sys.argv[2]) if len(sys.argv) > 2 else 0)
