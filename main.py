# main.py -- owner: Member 4 (CAD and Integration Lead, "Glue")
"""Joins vision -> kinematics -> simulation.

Run with the mouse as fake input:   python main.py mouse     (hold left button = pinch)
Run with the webcam:                python main.py camera
Optional camera index:              python main.py camera 1

Mouse mode needs only kinematics.py (Member 2) and sim.py (Member 3), so the arm
can be tested even when the camera or lighting is not working.
"""
import sys

import pygame

from kinematics.kinematics import ik   # Member 2's module lives in the kinematics folder
from sim import ArmSim, px_to_world

MODES = ("mouse", "camera")
START_TARGET = (0.0, 0.3, False)          # straight up, gripper open


def main(mode="mouse", camera_index=0):
    if mode not in MODES:
        raise SystemExit(f"unknown mode '{mode}'. Use: python main.py mouse | camera [index]")

    tracker = None
    if mode == "camera":
        from vision import HandTracker    # imported here so mouse mode needs no camera libs
        tracker = HandTracker(camera_index=camera_index)

    sim = ArmSim()
    pygame.display.set_caption(f"SCARA arm simulation - {mode} mode")
    last = START_TARGET
    try:
        while sim.running():
            if mode == "camera":
                got = tracker.get_target()
                if got is not None:       # None only until the first hand is seen
                    last = got
            else:
                x, y = px_to_world(*pygame.mouse.get_pos())
                last = (x, y, pygame.mouse.get_pressed()[0])

            x, y, pinch = last
            t1, t2, clamped = ik(x, y)
            sim.draw(t1, t2, target=(x, y), pinch=pinch, clamped=clamped)
    finally:
        if tracker:
            tracker.close()
        pygame.quit()


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "mouse",
         int(sys.argv[2]) if len(sys.argv) > 2 else 0)
